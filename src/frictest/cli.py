"""Command-line entry point: wires hardware, acquisition, analysis, storage, report."""
import argparse
import platform
import socket
import time
from datetime import datetime
from importlib.metadata import version
import threading
from dataclasses import replace

from . import analysis, calibration, report, selftest
from .acquisition import record_brake_window, record_spindown, record_static, record_trial
from .calibration import BrakeCalPoint, TorqueCalPoint
from .config import Config
from .hardware import HarpTreadmill, SimulatedWheel
from .storage import CsvStore, load_calibration

_SUBCOMMANDS = ("run", "calibrate-torque", "calibrate-brake")


def _session_meta(sensor) -> dict:
    return {
        "computer": socket.gethostname(),
        "os": platform.platform(),
        "started": datetime.now().isoformat(timespec="seconds"),
        "frictest_version": version("frictest"),
        "board": sensor.info(),
    }


def run(cfg, sensor, store, show_plot=True, on_ready=None):
    store.save_config(cfg)
    store.save_session(_session_meta(sensor))
    trials, results = [], []
    for i in range(1, cfg.n_trials + 1):
        print(f"\nTrial {i}/{cfg.n_trials}: push the wheel once (after the beep) and let it coast to a stop.")
        report.beep()
        if on_ready:
            on_ready()
        trial = record_trial(sensor, cfg, i)
        store.save_trial(trial)
        res = analysis.analyze(trial, cfg)
        report.print_result(res)
        trials.append(trial)
        results.append(res)
    summary = analysis.summarize(results)
    store.save_results(results, summary)
    report.print_summary(summary)
    report.plot_trials(trials, results, cfg, save_to=store.dir / "decay.png", show=show_plot)
    print(f"\nData saved to {store.dir}")
    return results, summary


# ------------------------------------------------------------------ torque sensor calibration


def run_torque_calibration(cfg, sensor, store, prompt, show_plot=True):
    """Static dead-weight calibration: tau = m*g*R against the raw reading.

    The RTS-10 is a reaction sensor in the brake's ground path, so a hanging mass only
    reaches it while the brake holds the wheel. See docs/calibration.md sections 1 and 3.
    """
    store.save_config(cfg)
    store.save_session(_session_meta(sensor))

    limit = calibration.max_safe_mass_kg(cfg)
    print(f"\nSensor full scale {cfg.torque_full_scale_nm:.4g} N*m at R = {cfg.load_radius_m * 1000:.1f} mm")
    print(f"Maximum safe mass: {limit * 1000:.0f} g ({cfg.torque_safety_fraction_fs:.0%} of full "
          f"scale). The sensor is destroyed above "
          f"{cfg.torque_full_scale_nm * cfg.torque_safe_overload_fs / (cfg.gravity_m_s2 * cfg.load_radius_m) * 1000:.0f} g "
          "-- keep heavier weights away from the rig.")
    too_heavy = [m for m in cfg.cal_masses_kg if m > limit]
    if too_heavy:
        raise SystemExit(f"Masses {[f'{m * 1000:.0f} g' for m in too_heavy]} exceed the safe limit "
                         f"of {limit * 1000:.0f} g. Adjust cal_masses_kg or torque_full_scale_nm.")

    sensor.set_brake(cfg.cal_hold_setpoint_raw)
    print(f"Brake energised at setpoint {cfg.cal_hold_setpoint_raw} to hold the wheel.")
    time.sleep(cfg.brake_settle_s)

    points, t0 = [], time.perf_counter()

    def point(mass_kg: float, ascending: bool) -> None:
        prompt(mass_kg)
        r = record_static(sensor, cfg)
        tau = calibration.torque_from_mass(mass_kg, cfg)
        points.append(TorqueCalPoint(mass_kg=mass_kg, torque_nm=tau, raw_mean=r.torque_mean_raw,
                                     raw_std=r.torque_std_raw, ascending=ascending,
                                     t_s=time.perf_counter() - t0, slipped=r.slipped))
        flag = "  SLIPPED (discarded)" if r.slipped else ""
        print(f"  {mass_kg * 1000:6.1f} g -> {tau:9.5f} N*m   raw {r.torque_mean_raw:8.1f} "
              f"+/- {r.torque_std_raw:.1f}{flag}")

    try:
        masses = sorted(cfg.cal_masses_kg)
        point(0.0, True)                                   # zero before
        for m in masses:
            point(m, True)                                 # ascending leg
        point(0.0, True)                                   # zero at the turnaround
        for m in reversed(masses):
            point(m, False)                                # descending leg
        point(0.0, False)                                  # zero after
    finally:
        sensor.set_brake(0)

    cal = calibration.fit_torque_calibration(points, cfg)
    report.print_torque_calibration(cal)
    store.save_calibration(cal, "torque")
    good = [p for p in points if not p.slipped]
    report.plot_calibration(cal, [p.raw_mean for p in good], [p.torque_nm for p in good],
                            "raw reading (counts)", "applied torque (N*m)",
                            "Torque sensor calibration",
                            save_to=store.dir / "torque_calibration.png", show=show_plot)
    print(f"\nData saved to {store.dir}")
    return cal


# ------------------------------------------------------------------ brake calibration


def run_brake_calibration(cfg, sensor, store, torque_cal, on_ready=None, show_plot=True,
                          zero_raw=None):
    """Sweep BrakeCurrentSetPoint up and down, measuring brake torque while the wheel slips.

    A held brake reports breakaway torque, not the running characteristic, so every point is
    taken during a coast-down (docs/calibration.md section 4).
    """
    store.save_config(cfg)
    store.save_session(_session_meta(sensor))

    k, r0 = torque_cal["k_nm_per_count"], torque_cal["offset_count"]
    offset_nm = calibration.zero_offset_to_nm(cfg, zero_raw, k)
    max_raw = _brake_safety_limit(cfg, torque_cal, zero_raw)
    print(f"\nUsing torque calibration k = {k:.6g} N*m/count, r0 = {r0:.1f} counts")
    print(f"Aborting if the reading passes {max_raw:.0f} counts "
          f"({calibration.safe_torque_limit_nm(cfg, offset_nm) * 1e3:.2f} mN*m: "
          f"{cfg.brake_safety_fraction_fs:.0%} of full scale, less {offset_nm * 1e3:.2f} mN*m "
          f"of assembly pre-stress).")

    points, t0 = [], time.perf_counter()

    def point(setpoint: int, ascending: bool) -> None:
        sensor.set_brake(0)                 # zero-current dwell: demagnetise between points
        time.sleep(cfg.brake_cooldown_s)
        sensor.set_brake(setpoint)
        time.sleep(cfg.brake_settle_s)
        print(f"\nSetpoint {setpoint}: push the wheel once (after the beep).")
        report.beep()
        if on_ready:
            on_ready()
        r = record_brake_window(sensor, cfg, max_raw=max_raw)
        tau = k * (r.torque_mean_raw - r0)
        points.append(BrakeCalPoint(setpoint_raw=setpoint, current_mean_raw=r.current_mean_raw,
                                    torque_nm=tau, torque_raw_mean=r.torque_mean_raw,
                                    speed_mean_rev_s=r.speed_mean_rev_s, ascending=ascending,
                                    t_s=time.perf_counter() - t0,
                                    torque_speed_slope_nm_per_rev_s=k * r.torque_speed_slope_raw_per_rev_s,
                                    speed_span_rev_s=r.speed_span_rev_s))
        print(f"  current {r.current_mean_raw:8.1f}   torque {tau:9.5f} N*m   "
              f"speed {r.speed_mean_rev_s:.2f} rev/s   ({r.n_samples} samples)")

    try:
        setpoints = sorted(set(cfg.brake_setpoints_raw))
        for u in setpoints:
            point(u, True)
        for u in reversed(setpoints[:-1]):
            point(u, False)
    finally:
        sensor.set_brake(0)

    cal = calibration.fit_brake_calibration(points, cfg, offset_nm)
    report.print_brake_calibration(cal)
    store.save_calibration(cal, "brake")
    report.plot_calibration(cal, [p.current_mean_raw for p in points],
                            [p.torque_nm for p in points],
                            "coil current (counts)", "brake torque (N*m)",
                            "Brake calibration", save_to=store.dir / "brake_calibration.png",
                            show=show_plot)
    return cal


def record_spindowns(cfg, sensor, on_ready=None, max_raw=None):
    """Coast-down sweep: every setpoint, up and down, repeated. Encoder only.

    Returns raw `SpindownPoint`s, which carry no inertia and so no absolute scale -- the caller
    decides what J to convert them with (or measures it against the static method).
    """
    spins, t0 = [], time.perf_counter()

    def point(setpoint: int, ascending: bool) -> None:
        sensor.set_brake(0)                 # zero-current dwell: demagnetise between points
        time.sleep(cfg.brake_cooldown_s)
        sensor.set_brake(setpoint)
        time.sleep(cfg.brake_settle_s)
        for rep in range(cfg.spindown_repeats):
            print(f"\nSetpoint {setpoint} (run {rep + 1}/{cfg.spindown_repeats}): "
                  "push the wheel once (after the beep).")
            report.beep()
            if on_ready:
                on_ready()
            r = record_spindown(sensor, cfg, max_raw=max_raw)
            spins.append(calibration.SpindownPoint(
                setpoint_raw=setpoint, current_mean_raw=r.current_mean_raw,
                slope_rev_s2=r.slope_rev_s2, r2=r.r2,
                slope_fast_rev_s2=r.slope_fast_rev_s2, slope_slow_rev_s2=r.slope_slow_rev_s2,
                speed_mean_rev_s=r.speed_mean_rev_s, speed_span_rev_s=r.speed_span_rev_s,
                ascending=ascending, t_s=time.perf_counter() - t0,
                torque_raw_mean=r.torque_mean_raw))
            flag = "" if r.r2 >= cfg.spindown_min_r2 else "   <- not a straight decay"
            print(f"  slope {r.slope_rev_s2:+.4f} rev/s^2   R2 {r.r2:.4f}   "
                  f"current {r.current_mean_raw:.1f}{flag}")

    try:
        setpoints = sorted(set(cfg.brake_setpoints_raw))
        for u in setpoints:
            point(u, True)
        for u in reversed(setpoints[:-1]):
            point(u, False)
    finally:
        sensor.set_brake(0)
    return spins


def run_spindown_calibration(cfg, sensor, store, inertia_kg_m2, spins=None, zero_offset_nm=0.0,
                             on_ready=None, show_plot=True, max_raw=None, name="brake_spindown"):
    """Brake calibration from coast-down slopes alone: no masses, no torque sensor."""
    if spins is None:
        store.save_config(cfg)
        store.save_session(_session_meta(sensor))
        spins = record_spindowns(cfg, sensor, on_ready=on_ready, max_raw=max_raw)

    bad = [s for s in spins if not (s.r2 >= cfg.spindown_min_r2)]
    if bad:
        print(f"\nWarning: {len(bad)} of {len(spins)} coast-downs were not straight "
              f"(R2 < {cfg.spindown_min_r2}); the brake may be grabbing or the push was too soft.")

    points = calibration.spindown_to_brake_points(spins, inertia_kg_m2)
    cal = calibration.fit_brake_calibration(points, cfg, zero_offset_nm)
    report.print_brake_calibration(cal, inertia_kg_m2=inertia_kg_m2)
    store.save_calibration(cal, name)
    report.plot_calibration(cal, [p.current_mean_raw for p in points],
                            [p.torque_nm for p in points],
                            "coil current (counts)", "brake torque (N*m)",
                            "Brake calibration (spin-down)",
                            save_to=store.dir / f"{name}_calibration.png", show=show_plot)
    return cal


# ------------------------------------------------------------------ argument parsing


def _add_common(p, d):
    p.add_argument("--port", default=d.port, help="serial port, or \"auto\" (default) to detect")
    p.add_argument("--out", default=d.output_dir)
    p.add_argument("--simulate", action="store_true", help="use a simulated wheel (no hardware)")
    p.add_argument("--no-plot", action="store_true")


def build_parser(d: Config) -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Measure wheel friction from velocity decay.")
    sub = p.add_subparsers(dest="command")

    run_p = sub.add_parser("run", help="measure friction from coast-down trials (default)")
    _add_common(run_p, d)
    run_p.add_argument("--trials", type=int, default=d.n_trials)
    run_p.add_argument("--period-ms", type=float, default=d.sample_period_s * 1000,
                       help="sampling period (ms)")
    run_p.add_argument("--torque", choices=["auto", "on", "off"], default="auto",
                       help="torque sensor: auto-detect (default), or force on/off")

    tq = sub.add_parser("calibrate-torque",
                        help="calibrate the torque sensor with hanging masses (needs --allow-brake)")
    _add_common(tq, d)
    tq.add_argument("--allow-brake", action="store_true",
                    help="required: the brake must hold the wheel for a static load to reach the sensor")
    tq.add_argument("--radius-mm", type=float, default=d.load_radius_m * 1000,
                    help="radius where the string leaves the wheel; measure as circumference/2pi")
    tq.add_argument("--masses-g", type=float, nargs="+",
                    default=[m * 1000 for m in d.cal_masses_kg], help="calibration masses in grams")
    tq.add_argument("--full-scale-nm", type=float, default=d.torque_full_scale_nm,
                    help="sensor full scale; check the calibration certificate")

    ck = sub.add_parser("check",
                        help="hardware self-test; needs no calibration masses")
    _add_common(ck, d)
    ck.add_argument("--allow-brake", action="store_true",
                    help="also test the brake drive, clamp and release (gentle setpoints only)")

    br = sub.add_parser("calibrate-brake",
                        help="calibrate brake setpoint -> current -> torque (needs --allow-brake)")
    _add_common(br, d)
    br.add_argument("--allow-brake", action="store_true", help="required: this drives the brake")
    br.add_argument("--setpoints", type=int, nargs="+", default=list(d.brake_setpoints_raw))
    br.add_argument("--method", choices=["static", "spindown", "both"], default="static",
                    help="static: brake torque read from the torque sensor (needs a torque "
                         "calibration). spindown: from the change in coast-down deceleration "
                         "(no masses, no torque sensor; needs the wheel inertia for absolute "
                         "units). both: run each and cross-check them, which also measures the "
                         "wheel inertia.")
    br.add_argument("--inertia", type=float, default=d.wheel_inertia_kg_m2,
                    help="wheel inertia J [kg*m^2] for the spin-down method "
                         "(default: the CAD value in config)")
    br.add_argument("--repeats", type=int, default=d.spindown_repeats,
                    help="coast-downs averaged per setpoint in the spin-down method")
    return p


def _parse(argv, d):
    """Parse argv, defaulting to the `run` subcommand so the bare form keeps working."""
    parser = build_parser(d)
    args = list(argv)
    if not args or (args[0].startswith("-") and args[0] not in ("-h", "--help")):
        args = ["run"] + args
    return parser.parse_args(args)


def _open_sensor(a, cfg, *, allow_brake=False, **sim_kwargs):
    if a.simulate:
        return SimulatedWheel(cfg.ticks_per_rev, allow_brake=allow_brake, **sim_kwargs)
    forced = {"auto": None, "on": True, "off": False}[getattr(a, "torque", "auto")]
    return HarpTreadmill(cfg, torque=forced, allow_brake=allow_brake)


def main(argv=None):
    import sys

    d = Config()
    a = _parse(sys.argv[1:] if argv is None else argv, d)
    cfg = replace(d, port=a.port, output_dir=a.out)
    show_plot = not a.no_plot

    if a.command == "run":
        cfg = replace(cfg, n_trials=a.trials, sample_period_s=a.period_ms / 1000)
        store = CsvStore(cfg.output_dir)
        if a.simulate:
            sensor = SimulatedWheel(cfg.ticks_per_rev, noise_ticks=0.2,
                                    has_torque=a.torque != "off")

            def auto_push():
                threading.Timer(0.5, sensor.push).start()

            with sensor:
                run(cfg, sensor, store, show_plot=show_plot, on_ready=auto_push)
        else:
            with _open_sensor(a, cfg) as sensor:
                print(f"Board on {sensor.port}")
                found = "detected" if sensor.has_torque else "not present (torque not recorded)"
                print(f"Torque sensor: {found}")
                run(cfg, sensor, store, show_plot=show_plot)
        return

    if a.command == "check":
        sensor = _open_sensor(a, cfg, allow_brake=a.allow_brake, **_sim_calibration_kwargs())
        with sensor:
            if not a.simulate:
                print(f"Board on {sensor.port}")
            def sim_spin(_msg):
                # Stand in for the operator's hand: spin forwards, then backwards.
                threading.Timer(0.2, sensor.push, args=(2.0,)).start()
                threading.Timer(cfg.check_spin_s / 2, sensor.push, args=(-2.0,)).start()

            prompt = sim_spin if a.simulate else input
            ok = selftest.print_checks(
                selftest.run_checks(sensor, cfg, allow_brake=a.allow_brake, prompt=prompt))
        raise SystemExit(0 if ok else 1)

    if not a.allow_brake:
        raise SystemExit(
            "Calibration drives the brake, which can overload the torque sensor "
            "(see docs/calibration.md section 7). Pass --allow-brake to confirm.")

    if a.command == "calibrate-torque":
        cfg = replace(cfg, load_radius_m=a.radius_mm / 1000,
                      cal_masses_kg=tuple(m / 1000 for m in a.masses_g),
                      torque_full_scale_nm=a.full_scale_nm)
        store = CsvStore(cfg.output_dir)
        sensor = _open_sensor(a, cfg, allow_brake=True, **_sim_calibration_kwargs())
        with sensor:
            _gate_assembly_zero(sensor, cfg)
            prompt = (_sim_prompt(sensor, cfg) if a.simulate else _operator_prompt)
            run_torque_calibration(cfg, sensor, store, prompt, show_plot=show_plot)
        return

    if a.command == "calibrate-brake":
        cfg = replace(cfg, brake_setpoints_raw=tuple(a.setpoints),
                      spindown_repeats=a.repeats)
        needs_sensor = a.method in ("static", "both")
        torque_cal = load_calibration(cfg.output_dir, "torque")
        if needs_sensor and torque_cal is None:
            raise SystemExit(
                f"No torque calibration found in {cfg.output_dir}. The '{a.method}' method reads "
                "brake torque through the torque sensor, so run `frictest calibrate-torque` "
                "first -- or use `--method spindown`, which needs no masses and no sensor.")
        inertia = _resolve_inertia(a, cfg)
        if a.method == "spindown" and inertia is None:
            raise SystemExit(
                "The spin-down method measures brake torque as J * 2pi * (change in "
                "deceleration), so it needs the wheel inertia J for absolute units. Pass "
                "--inertia <kg*m^2>. (With `--method both`, J is measured from the data "
                "instead and no estimate is needed.)")

        store = CsvStore(cfg.output_dir)
        sensor = _open_sensor(a, cfg, allow_brake=True, **_sim_calibration_kwargs())
        with sensor:
            zero_raw = _gate_assembly_zero(sensor, cfg, torque_cal)
            on_ready = (lambda: threading.Timer(0.3, sensor.push).start()) if a.simulate else None
            if a.method == "static":
                run_brake_calibration(cfg, sensor, store, torque_cal, on_ready=on_ready,
                                      show_plot=show_plot, zero_raw=zero_raw)
            elif a.method == "spindown":
                run_spindown_calibration(
                    cfg, sensor, store, inertia, on_ready=on_ready, show_plot=show_plot,
                    max_raw=_brake_safety_limit(cfg, torque_cal, zero_raw),
                    # 0 when there is no torque calibration: without a fitted k the pre-stress
                    # cannot be expressed in N*m, so the ceiling stays underated and the run is
                    # unguarded. That is reported at the top of the run, not silently ignored.
                    zero_offset_nm=calibration.zero_offset_to_nm(
                        cfg, zero_raw, torque_cal["k_nm_per_count"]) if torque_cal else 0.0)
            else:
                _run_both_methods(cfg, sensor, store, torque_cal, inertia,
                                  on_ready=on_ready, show_plot=show_plot, zero_raw=zero_raw)
        print(f"\nData saved to {store.dir}")
        return


def _resolve_inertia(a, cfg) -> float | None:
    """Wheel inertia: --inertia if given, else the CAD value in the config."""
    return a.inertia if a.inertia is not None else cfg.wheel_inertia_kg_m2


def _run_both_methods(cfg, sensor, store, torque_cal, inertia, on_ready=None, show_plot=True,
                      zero_raw=None):
    """Run both routes over the same sweep and cross-check them.

    The comparison needs no inertia estimate: regressing the sensor's torque against the
    measured deceleration *gives* J. If the operator supplied one anyway, it is reported as a
    ratio against the measured value rather than being trusted.
    """
    store.save_config(cfg)
    store.save_session(_session_meta(sensor))
    max_raw = _brake_safety_limit(cfg, torque_cal)

    print("\n--- Method 1 of 2: static (torque sensor) ---")
    static_cal = run_brake_calibration(cfg, sensor, store, torque_cal, zero_raw=zero_raw,
                                       on_ready=on_ready, show_plot=show_plot)
    print("\n--- Method 2 of 2: spin-down (encoder only) ---")
    spins = record_spindowns(cfg, sensor, on_ready=on_ready, max_raw=max_raw)

    cmp_ = calibration.compare_brake_methods(list(static_cal.points), spins,
                                             inertia if inertia else float("nan"), cfg)
    j = inertia if inertia else cmp_.inertia_implied_kg_m2
    if not inertia:
        print(f"\nNo wheel inertia given, so using the measured J = {j:.5g} kg*m^2 "
              "from the comparison to scale the spin-down torques.")
    spin_cal = run_spindown_calibration(
        cfg, sensor, store, j, spins=spins, show_plot=show_plot,
        zero_offset_nm=calibration.zero_offset_to_nm(cfg, zero_raw, torque_cal["k_nm_per_count"]))
    report.print_brake_comparison(cmp_, static_cal, spin_cal)
    store.save_calibration(cmp_, "brake_comparison")
    return static_cal, spin_cal, cmp_


def _gate_assembly_zero(sensor, cfg, torque_cal=None) -> float | None:
    """Check the unloaded sensor before loading it, and report the headroom that leaves.

    Returns the measured zero, or None when no torque sensor is connected. Exits with the
    reassembly instructions if the mount is pre-stressed past the configured limit.
    """
    try:
        zero = selftest.gate_torque_zero(sensor, cfg)
    except selftest.AssemblyError as e:
        raise SystemExit(str(e))
    if zero is None:
        print("\nNo torque sensor detected: the assembly zero cannot be checked and no "
              "overload guard is armed. The brake outranges the sensor, so keep setpoints low.")
        return None
    dev = zero - cfg.torque_zero_count
    print(f"\nTorque sensor zero {zero:.0f} counts ({dev:+.0f} from midscale, limit "
          f"+/-{cfg.torque_zero_max_deviation_raw:.0f}).")
    if not torque_cal:
        print("  No torque calibration, so this offset cannot be converted to N*m and the "
              "overload guard stays disarmed. Run `frictest calibrate-torque` first.")
        return zero
    offset = calibration.zero_offset_to_nm(cfg, zero, torque_cal["k_nm_per_count"])
    limit = calibration.safe_torque_limit_nm(cfg, offset)
    print(f"  Assembly pre-stress is {offset * 1e3:.2f} mN*m, so the brake ceiling derates from "
          f"{cfg.torque_full_scale_nm * cfg.brake_safety_fraction_fs * 1e3:.2f} to "
          f"{limit * 1e3:.2f} mN*m.")
    return zero


def _brake_safety_limit(cfg, torque_cal, zero_raw=None) -> float | None:
    """Raw-count abort threshold, when a torque calibration makes one meaningful.

    `zero_raw` is the unloaded reading measured at the start of this run: the budget is spent
    on the assembly's pre-stress first, and only the remainder is available to the brake.
    """
    if not torque_cal:
        return None
    k, r0 = torque_cal["k_nm_per_count"], torque_cal["offset_count"]
    offset = calibration.zero_offset_to_nm(cfg, zero_raw, k)
    return r0 + calibration.safe_torque_limit_nm(cfg, offset) / abs(k)


def _sim_calibration_kwargs() -> dict:
    """Ground-truth constants for the simulated rig, roughly matching the real hardware."""
    return dict(coulomb=0.3, viscous=0.0, push_speed=3.0, noise_ticks=0.2,
                torque_noise_counts=1.5, brake_k_b_nm_per_count=7.6e-6, brake_drag_nm=0.002)


def _operator_prompt(mass_kg: float) -> None:
    what = "Remove all masses" if mass_kg == 0 else f"Hang {mass_kg * 1000:.0f} g"
    input(f"{what} from the wheel, let it settle, then press Enter...")


def _sim_prompt(sensor, cfg):
    def prompt(mass_kg: float) -> None:
        sensor.apply_static_load(calibration.torque_from_mass(mass_kg, cfg))
    return prompt


if __name__ == "__main__":
    main()
