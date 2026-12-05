"""Command-line entry point: wires hardware, acquisition, analysis, storage, report."""
import argparse
import dataclasses
import numpy as np
import platform
import socket
import time
from datetime import datetime
from importlib.metadata import version
import threading
from dataclasses import replace
from pathlib import Path

from . import analysis, calibration, report, selftest
from .acquisition import (AcquisitionError, SampleLog, check_guard, record_brake_window,
                          record_coast, record_spindown, record_static, record_trial,
                          stopped_tail)
from .models import tick_delta
from .calibration import BrakeCalPoint, TorqueCalPoint
from .config import Config
from .hardware import HarpTreadmill, SimulatedWheel
from .live import LiveDisplay, ask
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
        print(f"\nTrial {i}/{cfg.n_trials}: after the beep, give the wheel one push and let go.")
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


# ------------------------------------------------------------------ routine characterization


def characterize_order(n_off: int, setpoints, repeats: int) -> list[int]:
    """The push sequence: brake-off pushes first, then each setpoint, brake-off ones spread after.

    One brake-off push follows each of the last setpoints, as far as `n_off` allows, so the
    brake-off friction is sampled across the whole sequence and its drift can be subtracted from
    every braked push at that push's own time (F7). The rest open the sequence. For 4 brake-off
    pushes and (6000, 12000) x 3: 0 0 6000 6000 6000 0 12000 12000 12000 0.
    """
    sps = [u for u in dict.fromkeys(setpoints) if u > 0]
    trailing = min(len(sps), max(n_off - 1, 0))
    seq = [0] * (n_off - trailing)
    for i, u in enumerate(sps):
        seq += [u] * repeats
        if i >= len(sps) - trailing:
            seq.append(0)
    return seq


def _moved_ticks(rows) -> int:
    """How far the wheel went over logged rows: peak-to-peak encoder position, in ticks.

    Peak-to-peak, not summed |steps|: an encoder resting on an edge dithers +-1 tick, and
    summed over a 0.5 s reading that alone would look like movement.
    """
    if len(rows) < 2:
        return 0
    enc = np.array([r[4] for r in rows], dtype=np.uint32)
    pos = np.r_[0, np.cumsum(tick_delta(enc[:-1], enc[1:]))]
    return int(pos.max() - pos.min())


def _wait_still(log: SampleLog, cfg, timeout_s: float = 30.0) -> None:
    """Read until the wheel has not moved for stop_hold_s (or the timeout passes)."""
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout_s:
        n0 = len(log.rows)
        log.dwell(cfg.stop_hold_s, cfg.sample_period_s)
        if _moved_ticks(log.rows[n0:]) <= cfg.characterize_rest_max_move_ticks:
            return


def take_rest(log: SampleLog, cfg) -> tuple[float, float, int, int]:
    """The still-wheel zero before a push: (mean, SD, encoder ticks moved, tries).

    Retaken, after waiting for the wheel to settle, if the wheel turned during it: with the
    brake on, a wheel pushed or held before the beep loads the sensor and drags the zero
    towards the coast level. The last try is kept whatever it shows; the stopped tail after
    the push still overrides it if the two disagree (analysis._zero).
    """
    if not log.has_torque:
        return float("nan"), float("nan"), 0, 1
    tries = cfg.characterize_rest_retakes + 1
    for attempt in range(1, tries + 1):
        log.phase = "rest"
        n0 = len(log.rows)
        tq = selftest._sample_torque(log, cfg, cfg.characterize_rest_s)
        moved = _moved_ticks(log.rows[n0:])
        if moved <= cfg.characterize_rest_max_move_ticks or attempt == tries:
            return float(tq.mean()), float(tq.std()), moved, attempt
        print(f"  The wheel moved {moved} ticks during the rest reading: keep hands off the "
              "wheel until the beep. Retaking.")
        log.phase = "wait"
        _wait_still(log, cfg)
    raise AssertionError("unreachable")


def record_characterization(cfg, log: SampleLog, seq, on_ready=None, guard=None,
                            records=None) -> list:
    """Record every push of `seq` through `log`, which keeps every sample, start to end.

    Each push gets two sensor zeros: the rest reading, taken with the wheel still in the
    push's own brake state BEFORE the beep (no hand on the wheel), and the stopped tail at
    the end of its own trace. Waits read the board too, so the log has no gaps. Appends to
    `records` as it goes, so an abort keeps what was taken.
    """
    records = [] if records is None else records
    t0, current = time.perf_counter(), 0
    uses_brake = any(seq)            # a brake-off-only run never touches the brake
    dt = cfg.sample_period_s
    try:
        for n, u in enumerate(seq, 1):
            log.push = n
            if uses_brake and u != current:
                log.phase = "zero"
                log.set_brake(0)
                log.dwell(cfg.brake_cooldown_s, dt)        # zero-current dwell between levels
                if u:
                    log.phase = "ramp"
                    log.set_brake(u, on_step=_ramp_step(log, guard))
                    log.phase = "settle"
                    log.dwell(cfg.brake_settle_s, dt)
                    _check_brake_drawing(log, cfg, u)
                current = u
            rest, rest_sd, moved, tries = take_rest(log, cfg)
            what = "brake off" if u == 0 else f"setpoint {u}"
            print(f"\nPush {n}/{len(seq)} ({what}): after the beep, give the wheel one push "
                  "and let go.")
            log.phase = "push"
            report.beep()
            if on_ready:
                on_ready()
            r = record_spindown(log, cfg, guard=guard)
            log.relabel(r.fit_t_start, r.fit_t_end, "coast")   # the samples behind the fit
            _check_interlock(log)
            tail, tail_sd = (stopped_tail(r.trace, cfg.characterize_tail_skip_s)
                             if r.trace is not None else (float("nan"), float("nan")))
            rec = analysis.PushRecord(
                setpoint_raw=u, t_s=time.perf_counter() - t0, slope_rev_s2=r.slope_rev_s2,
                r2=r.r2, speed_mean_rev_s=r.speed_mean_rev_s, current_mean_raw=r.current_mean_raw,
                direction=r.direction, torque_rest_raw=rest, torque_coast_raw=r.torque_mean_raw,
                torque_rest_sd_raw=rest_sd, rest_moved_ticks=moved, rest_tries=tries,
                torque_tail_raw=tail, torque_tail_sd_raw=tail_sd)
            records.append(rec)
            flag = "" if r.r2 >= cfg.characterize_min_r2 else "   <- not a straight decay"
            dq = ""
            if log.has_torque:
                zero, src = analysis._zero(rec, cfg)
                dq = f"   torque {r.torque_mean_raw - zero:+.1f} counts"
                if src == "tail":
                    dq += f" (TAIL zero: rest was off by {rest - tail:+.0f})"
                elif np.isfinite(tail):
                    dq += f" (rest zero; tail agrees {rest - tail:+.1f})"
            print(f"  slope {r.slope_rev_s2:+.4f} rev/s^2   R2 {r.r2:.4f}{dq}{flag}")
    finally:
        log.phase = "end"
        if uses_brake:
            log.set_brake(0)
    return records


def run_characterization(cfg, sensor, store, a, show_plot=True, on_ready=None) -> bool:
    """The routine per-wheel check: health, a series of pushes brake-off and braked, one verdict.

    Every push is turned into torque twice, needing no masses and no torque calibration: from
    the encoder with the wheel's CAD J, and from the sensor with the datasheet's nominal k. The
    method is validated separately, once per rig design (docs/calibration.md); this answers
    "is this wheel working as expected, and what torques does it see?".
    """
    import json

    def save(record: dict) -> None:
        (store.dir / "characterization.json").write_text(json.dumps(record, indent=2, default=str))

    print("\n=== Health ===")
    mon = selftest.TorqueMonitor(sensor, cfg)
    checks = [selftest.check_identity(sensor), selftest.check_brake_off(mon, cfg)]
    if sensor.has_torque:
        checks += selftest.check_torque_zero(mon, cfg)
    for c in checks:
        print(c)
    health = [{"name": c.name, "status": c.status, "detail": c.detail} for c in checks]
    failed = [c for c in checks if c.status == selftest.FAIL]
    if failed:
        print("\nVerdict:               FAIL (health check)")
        save({"label": a.label, "valid": False, "health": health,
              "failures": [f"health: {c.name}: {c.detail}" for c in failed]})
        return False

    store.save_config(cfg)
    store.save_session({**_session_meta(sensor), "label": a.label})
    setpoints = tuple(u for u in a.setpoints if u > 0)
    seq = characterize_order(a.brake_off_pushes, setpoints, a.repeats)
    guard = cfg.torque_safe_interval if sensor.has_torque else None
    k = cfg.torque_k_nominal_nm_per_count
    print(f"\n=== Pushes: {len(seq)} ({a.brake_off_pushes} brake-off"
          + (f"; {a.repeats} at each of {', '.join(map(str, setpoints))}" if setpoints else "")
          + ") ===")
    # Every sample of the run, conditioning included, goes into one log (push 0 = conditioning).
    log = SampleLog(sensor)
    if a.condition and setpoints:
        log.phase = "condition"
        condition_brake(replace(cfg, brake_conditioning=True, brake_setpoints_raw=setpoints),
                        log, on_ready=on_ready, guard=guard)

    records = []
    trace_csv = store.dir / "characterization_trace.csv"
    try:
        record_characterization(cfg, log, seq, on_ready=on_ready, guard=guard, records=records)
    except AcquisitionError as e:
        # Keep what was taken: the pushes so far, raw, with why the run stopped.
        save({"label": a.label, "valid": False, "health": health, "aborted": str(e),
              "records": [dataclasses.asdict(r) for r in records]})
        log.frame().to_csv(trace_csv, index=False)
        report.plot_characterization_trace(log.frame(), cfg, None,
                                           save_to=store.dir / "characterization_trace.png",
                                           show=False)
        raise
    trace = log.frame()
    trace.to_csv(trace_csv, index=False)

    expect = tuple(x / 1000 for x in a.expect_mnm) if a.expect_mnm else None
    ch = analysis.characterize(records, a.inertia, k, cfg, label=a.label,
                               expected_range_nm=expect)
    mass = _load_torque_cal(cfg.output_dir)
    mass_k = abs(mass["k_nm_per_count"]) if mass else None
    ok = report.print_characterization(ch, mass_k)
    save({**dataclasses.asdict(ch), "health": health, "mass_calibration_k": mass_k})
    import pandas as pd
    pd.DataFrame([dataclasses.asdict(p) for p in ch.pushes]).to_csv(
        store.dir / "characterization_pushes.csv", index=False)
    # Left open when shown, so the trace plot's show() brings up both windows at once.
    report.plot_characterization(ch, save_to=store.dir / "characterization.png", show=False,
                                 keep_open=show_plot)
    report.plot_characterization_trace(trace, cfg, ch,
                                       save_to=store.dir / "characterization_trace.png",
                                       show=show_plot)
    print(f"\nData saved to {store.dir}")
    return ok


# ------------------------------------------------------------------ torque sensor calibration


def run_torque_calibration(cfg, sensor, store, prompt, show_plot=True, zero_raw=None):
    """Static dead-weight calibration: tau = m*g*R against the raw reading.

    The RTS-10 is a reaction sensor in the brake's ground path, so a hanging mass only
    reaches it while the brake holds the wheel. See docs/calibration.md sections 1 and 3.
    """
    store.save_config(cfg)
    store.save_session(_session_meta(sensor))

    lo, hi = cfg.torque_safe_interval
    print(f"\nSensor full scale {cfg.torque_full_scale_nm:.4g} N*m at R = {cfg.load_radius_m * 1000:.1f} mm")
    print(f"The brake is released and the run stops if the reading leaves {lo:.0f}-{hi:.0f} "
          f"counts. The sensor is destroyed above about "
          f"{cfg.torque_full_scale_nm * cfg.torque_safe_overload_fs / (cfg.gravity_m_s2 * cfg.load_radius_m) * 1000:.0f} g "
          "-- keep heavier weights away from the rig.")

    points, t0 = [], time.perf_counter()

    def implausible(mass_kg: float, raw: float) -> str | None:
        """Why a loaded reading cannot be the load, judged against the points so far.

        The encoder only sees slip while it happens. A mass that slips while settling and comes
        to rest on the floor leaves a still wheel and an unloaded sensor, which only this catches.
        """
        good = [p for p in points if not p.excluded]
        if mass_kg <= 0 or len({p.mass_kg for p in good}) < 2:
            return None
        gain, zero = np.polyfit([p.torque_nm for p in good], [p.raw_mean for p in good], 1)
        expected = gain * calibration.torque_from_mass(mass_kg, cfg)
        got = raw - zero
        if abs(got - expected) <= cfg.cal_max_point_deviation_frac * abs(expected):
            return None
        return (f"deflection {got:+.0f} counts where the points so far predict {expected:+.0f}: "
                "the load is not reaching the sensor. Is the mass resting on something, or did "
                "it slip and land?")

    def point(mass_kg: float, ascending: bool) -> bool:
        """Take one point, offering a retake if it is discarded. True if the brake slipped."""
        tau = calibration.torque_from_mass(mass_kg, cfg)
        for attempt in range(cfg.cal_retakes + 1):
            prompt(mass_kg)
            r = record_static(sensor, cfg, guard=cfg.torque_safe_interval)
            reason = (f"the wheel moved {r.moved_ticks} ticks: the brake did not hold the load"
                      if r.slipped else implausible(mass_kg, r.torque_mean_raw))
            print(f"  {mass_kg * 1000:6.1f} g -> {tau:9.5f} N*m   raw {r.torque_mean_raw:8.1f} "
                  f"+/- {r.torque_std_raw:.1f}" + (f"  DISCARDED: {reason}" if reason else ""))
            # A slip will recur at the same hold current, so only a misplaced load is retaken.
            if reason is None or r.slipped or attempt == cfg.cal_retakes:
                break
            print("  Retaking this point: re-hang the mass so it hangs freely.")
        points.append(TorqueCalPoint(mass_kg=mass_kg, torque_nm=tau, raw_mean=r.torque_mean_raw,
                                     raw_std=r.torque_std_raw, ascending=ascending,
                                     t_s=time.perf_counter() - t0, slipped=r.slipped,
                                     discarded=reason is not None and not r.slipped))
        return r.slipped

    try:
        print(f"Energising the brake to setpoint {cfg.cal_hold_setpoint_raw} over "
              f"{cfg.brake_ramp_s:g} s to hold the wheel.")
        sensor.set_brake(cfg.cal_hold_setpoint_raw,
                         on_step=_ramp_guard(sensor, cfg.torque_safe_interval))
        time.sleep(cfg.brake_settle_s)
        masses = sorted(cfg.cal_masses_kg)
        point(0.0, True)                                   # zero before
        for i, m in enumerate(masses):
            if point(m, True):                             # ascending leg
                # The brake's holding torque is below this load, so every heavier one slips too.
                skipped = masses[i + 1:]
                masses = masses[:i]
                print(f"\n  The brake cannot hold {m * 1000:.0f} g at setpoint "
                      f"{cfg.cal_hold_setpoint_raw}; it and everything heavier "
                      f"({[f'{x * 1000:.0f} g' for x in skipped]}) are left out of both legs. "
                      "Drop them from cal_masses_kg (docs/calibration.md finding F4).")
                break
        point(0.0, True)                                   # zero at the turnaround
        for m in reversed(masses):
            point(m, False)                                # descending leg
        point(0.0, False)                                  # zero after
    except AcquisitionError as e:
        # The live guard tripped with a mass on: release first (finally), keep the record, stop.
        overload = e
    else:
        overload = None
    finally:
        sensor.set_brake(0)

    def save_points() -> None:
        # Keep the raw points so a failed run is on record.
        import pandas as pd
        pd.DataFrame([dataclasses.asdict(p) for p in points]).to_csv(
            store.dir / "torque_calibration_points.csv", index=False)

    if overload is not None:
        save_points()
        raise SystemExit(f"\nTorque calibration stopped: {overload}\nThe brake has been "
                         "released. Take the mass off, and drop it and anything heavier from "
                         f"cal_masses_kg. Points saved to {store.dir}")
    try:
        cal = calibration.fit_torque_calibration(points, cfg)
    except ValueError as e:
        save_points()
        raise SystemExit(f"\nNo torque calibration: {e}\nPoints saved to {store.dir}")
    report.print_torque_calibration(cal)
    store.save_calibration(cal, "torque")
    good = [p for p in points if not p.excluded]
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

    k = torque_cal["k_nm_per_count"]
    guard = cfg.torque_safe_interval
    # Torque is referenced to THIS session's unloaded reading, not to the r0 of a calibration
    # fitted earlier: the zero wanders between sessions by a sizeable fraction of the friction.
    r0 = zero_raw if zero_raw is not None else torque_cal["offset_count"]
    print(f"\nUsing torque calibration k = {k:.6g} N*m/count, zero {r0:.1f} counts "
          f"({'measured now' if zero_raw is not None else 'from the calibration fit'})")
    print(f"Aborting if the reading leaves {guard[0]:.0f}-{guard[1]:.0f} counts "
          "(torque_safe_interval).")

    condition_brake(cfg, sensor, on_ready=on_ready, guard=guard)
    points, t0 = [], time.perf_counter()

    def point(setpoint: int, ascending: bool) -> None:
        sensor.set_brake(0)                 # zero-current dwell: demagnetise between points
        time.sleep(cfg.brake_cooldown_s)
        sensor.set_brake(setpoint, on_step=_ramp_guard(sensor, guard))
        time.sleep(cfg.brake_settle_s)
        _check_brake_drawing(sensor, cfg, setpoint)
        print(f"\nSetpoint {setpoint}: after the beep, give the wheel one push and let go.")
        report.beep()
        if on_ready:
            on_ready()
        r = record_brake_window(sensor, cfg, guard=guard)
        _check_interlock(sensor)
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

    cal = calibration.fit_brake_calibration(points, cfg)
    report.print_brake_calibration(cal)
    store.save_calibration(cal, "brake")
    report.plot_calibration(cal, [p.current_mean_raw for p in points],
                            [p.torque_nm for p in points],
                            "coil current (counts)", "brake torque (N*m)",
                            "Brake calibration", save_to=store.dir / "brake_calibration.png",
                            show=show_plot)
    return cal


def _ramp_step(sensor, guard):
    """on_step that always reads (so a logged ramp has samples), and guards if asked."""
    def step():
        s = sensor.read_sample()
        if guard is not None and sensor.has_torque:
            check_guard(s.torque_raw, guard)
    return step


def _ramp_guard(sensor, guard):
    """on_step for a brake ramp: a reading outside `guard` aborts the ramp, which releases."""
    if guard is None or not sensor.has_torque:
        return None
    return lambda: check_guard(sensor.read_sample().torque_raw, guard)


def _check_interlock(sensor) -> None:
    """Stop the sweep if the firmware torque interlock fired during the last point.

    When it fires the board clears the setpoint and refuses further setpoint writes, so every
    later point would be recorded as braked while the brake was off. Reset the latch (so the
    brake can be released and used again) and abort.
    """
    tripped = getattr(sensor, "torque_limit_tripped", None)
    if tripped is None or not tripped():
        return
    sensor.clear_torque_limit()
    raise AcquisitionError(
        "The firmware torque interlock fired: the sensor reached its limit and the board cut the "
        "brake. The interlock has been reset. Lower the setpoints before retrying "
        "(docs/calibration.md section 7).")


def record_spindowns(cfg, sensor, on_ready=None, guard=None, store=None, tag="spindown",
                     block=0):
    """Coast-down sweep: every setpoint, up and down, repeated. Encoder only.

    Returns raw `SpindownPoint`s, which carry no inertia and so no absolute scale -- the caller
    decides what J to convert them with (or measures it against the static method). With a
    `store`, every raw coast-down is saved as `<tag>_<n>_u<setpoint>.csv`. `block` tags the
    points so each block is later referenced to its own brake-off baseline.
    """
    spins, t0 = [], time.perf_counter()

    def point(setpoint: int, ascending: bool) -> None:
        sensor.set_brake(0)                 # zero-current dwell: demagnetise between points
        time.sleep(cfg.brake_cooldown_s)
        sensor.set_brake(setpoint, on_step=_ramp_guard(sensor, guard))
        time.sleep(cfg.brake_settle_s)
        _check_brake_drawing(sensor, cfg, setpoint)
        for rep in range(cfg.spindown_repeats):
            print(f"\nSetpoint {setpoint} (run {rep + 1}/{cfg.spindown_repeats}): "
                  "after the beep, give the wheel one push and let go.")
            report.beep()
            if on_ready:
                on_ready()
            r = record_spindown(sensor, cfg, guard=guard)
            _check_interlock(sensor)
            if store is not None and r.trace is not None:
                store.save_trial(r.trace, f"{tag}_{len(spins) + 1:02d}_u{setpoint}")
            spins.append(calibration.SpindownPoint(
                setpoint_raw=setpoint, current_mean_raw=r.current_mean_raw,
                slope_rev_s2=r.slope_rev_s2, r2=r.r2,
                slope_fast_rev_s2=r.slope_fast_rev_s2, slope_slow_rev_s2=r.slope_slow_rev_s2,
                speed_mean_rev_s=r.speed_mean_rev_s, speed_span_rev_s=r.speed_span_rev_s,
                ascending=ascending, t_s=time.perf_counter() - t0,
                torque_raw_mean=r.torque_mean_raw, direction=r.direction, block=block))
            flag = "" if r.r2 >= cfg.spindown_min_r2 else "   <- not a straight decay"
            print(f"  slope {r.slope_rev_s2:+.4f} rev/s^2   R2 {r.r2:.4f}   "
                  f"current {r.current_mean_raw:.1f}   push {r.release_t_s * 1000:.0f} ms "
                  f"(not fitted){flag}")

    try:
        for u, ascending in _spindown_order(cfg):
            point(u, ascending)
    finally:
        sensor.set_brake(0)
    return spins


def _report_baseline_drift(cfg, spins) -> None:
    """Say how far the brake-off baseline wandered, and whether it was fitted out or not."""
    ref = [s for s in spins if s.setpoint_raw == 0]
    _, drift = calibration.baseline_drift(ref)
    span = max((s.t_s for s in spins), default=0.0) - min((s.t_s for s in spins), default=0.0)
    if len(ref) < 2 or span <= 0:
        print("\nOnly one brake-off run: baseline drift cannot be measured, let alone "
              "subtracted. Raise spindown_baseline_every coverage before trusting the scale.")
        return
    total = abs(drift) * span
    a0 = abs(sum(s.slope_rev_s2 for s in ref) / len(ref))
    frac = total / a0 if a0 else 0.0
    print(f"\nBrake-off baseline: {len(ref)} runs over {span:.0f} s, drift "
          f"{drift:+.3e} rev/s^2 per s ({total:.4f} rev/s^2 total, {frac:.1%} of the brake-off "
          "decay). Fitted and subtracted per point.")
    if frac > cfg.spindown_max_baseline_drift_frac:
        print(f"  WARNING: that is above spindown_max_baseline_drift_frac "
              f"({cfg.spindown_max_baseline_drift_frac:.0%}). Something other than the brake is "
              "changing during the sweep -- bearing warming, or something rubbing. The linear "
              "correction is a patch, not a fix; re-run after the rig has settled.")


def _report_direction(cfg, spins) -> None:
    """Which way the wheel was pushed. Mixed directions average two rigs into one curve."""
    if not cfg.warn_on_mixed_direction:
        return
    fwd = sum(1 for s in spins if s.direction > 0)
    rev = sum(1 for s in spins if s.direction < 0)
    if fwd and rev:
        print(f"\nWARNING: mixed rotation directions ({fwd} forward, {rev} reverse). Bearing "
              "drag, brake drag and the reaction sensor's sign can all differ by direction, so "
              "this sweep averages two rigs into one curve (assumption A5). Push the same way "
              "every time, or split the analysis by direction.")
    elif fwd or rev:
        print(f"Rotation: all {fwd or rev} coast-downs {'forward' if fwd else 'reverse'}. "
              "Calibrate and measure in this same direction.")


def _report_speed_balance(cfg, spins) -> None:
    """Up-versus-down mean speed. A gap here confounds hysteresis with speed dependence."""
    ok = [s for s in spins if s.speed_mean_rev_s == s.speed_mean_rev_s]   # drop NaN
    up = [s.speed_mean_rev_s for s in ok if s.ascending]
    dn = [s.speed_mean_rev_s for s in ok if not s.ascending]
    if not up or not dn:
        return
    gap = abs(sum(up) / len(up) - sum(dn) / len(dn))
    print(f"Speed balance: ascending {sum(up) / len(up):.2f} rev/s, descending "
          f"{sum(dn) / len(dn):.2f} rev/s (gap {gap:.2f}).")
    if gap > cfg.spindown_max_speed_mismatch_rev_s:
        print(f"  WARNING: gap exceeds spindown_max_speed_mismatch_rev_s "
              f"({cfg.spindown_max_speed_mismatch_rev_s}). Direction and speed are confounded, "
              "so the reported hysteresis and speed sensitivity cannot be separated.")


def _spindown_order(cfg) -> list[tuple[int, bool]]:
    """Sweep order with brake-off runs interleaved through it, not only at the ends.

    A baseline at each end can tell you only that the rig drifted, never by how much at any
    point in between -- so the drift cannot be subtracted, and finding F7 either passes or
    kills the sweep. Sampling it every `spindown_baseline_every` setpoints turns it into a
    correction that `spindown_to_brake_points` fits out.
    """
    setpoints = sorted(set(cfg.brake_setpoints_raw))
    nonzero = [u for u in setpoints if u != 0]
    if not nonzero:
        return [(0, True)]
    sweep = [(u, True) for u in nonzero] + [(u, False) for u in reversed(nonzero[:-1])]
    every = max(1, cfg.spindown_baseline_every)

    order, since = [(0, True)], 0
    for u, ascending in sweep:
        order.append((u, ascending))
        since += 1
        if since >= every:
            order.append((0, ascending))
            since = 0
    if order[-1][0] != 0:
        order.append((0, False))
    return order


def run_spindown_calibration(cfg, sensor, store, inertia_kg_m2, spins=None,
                             on_ready=None, show_plot=True, guard=None, name="brake_spindown"):
    """Brake calibration from coast-down slopes alone: no masses, no torque sensor."""
    if spins is None:
        store.save_config(cfg)
        store.save_session(_session_meta(sensor))
        condition_brake(cfg, sensor, on_ready=on_ready, guard=guard)
        spins = record_spindowns(cfg, sensor, on_ready=on_ready, guard=guard, store=store)

    bad = [s for s in spins if not (s.r2 >= cfg.spindown_min_r2)]
    if bad:
        print(f"\nWarning: {len(bad)} of {len(spins)} coast-downs were not straight "
              f"(R2 < {cfg.spindown_min_r2}); the brake may be grabbing or the push was too soft.")
    _report_baseline_drift(cfg, spins)
    _report_speed_balance(cfg, spins)
    _report_direction(cfg, spins)

    points = calibration.spindown_to_brake_points(spins, inertia_kg_m2)
    cal = calibration.fit_brake_calibration(points, cfg)
    report.print_brake_calibration(cal, inertia_kg_m2=inertia_kg_m2)
    store.save_calibration(cal, name)
    report.plot_calibration(cal, [p.current_mean_raw for p in points],
                            [p.torque_nm for p in points],
                            "coil current (counts)", "brake torque (N*m)",
                            "Brake calibration (spin-down)",
                            save_to=store.dir / f"{name}_calibration.png", show=show_plot)
    return cal


# ------------------------------------------------------------------ argument parsing


def _output_dir(a) -> str:
    """Where this run writes. A simulated run is ALWAYS nested under `sim/`.

    `calibrate-torque` and `calibrate-brake` write their fitted calibration to the TOP of the
    output directory, where `load_calibration` later reads it. So a simulated dry run against
    the default `--out` silently overwrites the real rig's calibration with fiction -- and
    fiction that is `valid: true`, because the simulator is perfect. Nesting makes that
    impossible without anyone having to remember a flag.
    """
    out = a.out
    if getattr(a, "simulate", False):
        out = str(Path(out) / "sim")
    return out


def _add_common(p, d):
    p.add_argument("--port", default=d.port, help="serial port, or \"auto\" (default) to detect")
    p.add_argument("--out", default=d.output_dir,
                   help="output directory (default: %(default)s). With --simulate, output is "
                        "nested under <out>/sim so simulated runs can never overwrite real "
                        "calibrations.")
    p.add_argument("--simulate", action="store_true", help="use a simulated wheel (no hardware)")
    p.add_argument("--no-plot", action="store_true")


def _setpoint_or_none(s: str) -> int:
    """A brake setpoint, or `none` (read as 0, which characterize drops: brake-off only)."""
    return 0 if s.lower() == "none" else int(s)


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

    ch = sub.add_parser("characterize",
                        help="ROUTINE: is this wheel OK? Pushes brake-off and braked, each turned "
                             "into torque by the encoder and the sensor, with a PASS/FAIL verdict. "
                             "No masses, no calibration")
    _add_common(ch, d)
    ch.add_argument("--brake-off-pushes", "--trials", type=int, dest="brake_off_pushes",
                    default=d.characterize_brake_off_pushes,
                    help="pushes with the brake off (default: %(default)s), spread through the "
                         "sequence")
    ch.add_argument("--setpoints", nargs="+", default=list(d.characterize_setpoints_raw),
                    type=_setpoint_or_none, metavar="SETPOINT",
                    help="brake setpoints (default: %(default)s); `none` for brake-off only")
    ch.add_argument("--repeats", type=int, default=d.characterize_repeats,
                    help="pushes per braked setpoint (default: %(default)s)")
    ch.add_argument("--condition", action="store_true",
                    help="first take the brake once through the setpoints, up and back, with one "
                         "unrecorded push each (finding F9). Off by default")
    ch.add_argument("--inertia", type=float, default=d.wheel_inertia_kg_m2,
                    help="this wheel's CAD inertia J [kg*m^2] (default: the config wheel)")
    ch.add_argument("--label", default="", help="name of this wheel/rig, recorded in the result")
    ch.add_argument("--expect-mnm", type=float, nargs=2, metavar=("LO", "HI"),
                    default=d.characterize_friction_range_mnm,
                    help="friction band expected for this wheel type [mN*m]; outside it FAILs")

    tq = sub.add_parser("calibrate-torque",
                        help="calibrate the torque sensor with hanging masses (the brake holds "
                             "the wheel)")
    _add_common(tq, d)
    tq.add_argument("--radius-mm", type=float, default=d.load_radius_m * 1000,
                    help="radius where the string leaves the wheel; measure as circumference/2pi")
    tq.add_argument("--masses-g", type=float, nargs="+",
                    default=[m * 1000 for m in d.cal_masses_kg], help="calibration masses in grams")
    tq.add_argument("--full-scale-nm", type=float, default=d.torque_full_scale_nm,
                    help="sensor full scale; check the calibration certificate")

    ck = sub.add_parser("check",
                        help="hardware self-test, brake included (gentle setpoints only); "
                             "needs no calibration masses")
    _add_common(ck, d)

    br = sub.add_parser("calibrate-brake",
                        help="calibrate brake setpoint -> current -> torque")
    _add_common(br, d)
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

    cw = sub.add_parser("compare-wheels", help="validate the CAD inertias of two wheels against "
                                               "the rig's own dynamics (no masses, no sensor)")
    cw.add_argument("--inertia-a", type=float, default=d.wheel_inertia_kg_m2,
                    help="CAD inertia of the wheel currently fitted [kg*m^2]")
    cw.add_argument("--inertia-b", type=float, default=d.wheel_b_inertia_kg_m2,
                    help="CAD inertia of the second wheel [kg*m^2] (default: config "
                         "wheel_b_inertia_kg_m2). This cannot be derived from a mass -- J "
                         "depends on how the mass is distributed, not how much there is "
                         "(docs/calibration.md section 3).")
    cw.add_argument("--mass-b-g", type=float, default=None,
                    help="mass of the second wheel [g]. Optional and unused by the maths; it is "
                         "recorded for provenance and sanity-checks the inertia via J/(m R^2).")
    cw.add_argument("--radius-b-mm", type=float, default=None,
                    help="radius of the second wheel [mm] if it differs from wheel A; only used "
                         "for that sanity check (default: the configured load radius)")
    cw.add_argument("--label-a", default="", help="name for wheel A, recorded in the result")
    cw.add_argument("--label-b", default="", help="name for wheel B, recorded in the result")
    cw.add_argument("--setpoints", type=int, nargs="+", default=list(d.wheel_compare_setpoints_raw),
                    help="brake setpoints; 0 is always included as the baseline")
    cw.add_argument("--blocks", type=int, default=2,
                    help="A/B block pairs. More blocks means more wheel swaps but less chance "
                         "that brake drift is mistaken for an inertia difference.")
    cw.add_argument("--repeats", type=int, default=d.spindown_repeats, dest="cw_repeats",
                    help="coast-downs per setpoint within a block")
    _add_common(cw, d)
    return p


def _parse(argv, d):
    """Parse argv, defaulting to the `run` subcommand so the bare form keeps working."""
    parser = build_parser(d)
    args = list(argv)
    if not args or (args[0].startswith("-") and args[0] not in ("-h", "--help")):
        args = ["run"] + args
    return parser.parse_args(args)


def _open_sensor(a, cfg, *, allow_brake=False, **sim_kwargs):
    """Open the board (or the simulator), with the live torque/speed line on every reading."""
    if a.simulate:
        sim_kwargs.setdefault("brake_ramp_s", cfg.brake_ramp_s)    # ramp like the real board
        return LiveDisplay(SimulatedWheel(cfg.ticks_per_rev, allow_brake=allow_brake,
                                          **sim_kwargs), cfg)
    forced = {"auto": None, "on": True, "off": False}[getattr(a, "torque", "auto")]
    return LiveDisplay(HarpTreadmill(cfg, torque=forced, allow_brake=allow_brake), cfg)


def main(argv=None):
    """Entry point. A run stopped by a safety or rig check ends with its reason, not a traceback.

    The brake has already been released by then: every backend zeroes it on exit.
    """
    try:
        _main(argv)
    except AcquisitionError as e:
        raise SystemExit(f"\nStopped: {e}")


def _main(argv=None):
    import sys

    d = Config()
    a = _parse(sys.argv[1:] if argv is None else argv, d)
    cfg = replace(d, port=a.port, output_dir=_output_dir(a))
    show_plot = not a.no_plot
    if getattr(a, "simulate", False):
        print(f"SIMULATED run -- writing to {cfg.output_dir}, not {a.out}. "
              "Nothing here is a measurement of the real rig.")

    if a.command == "run":
        cfg = replace(cfg, n_trials=a.trials, sample_period_s=a.period_ms / 1000)
        store = CsvStore(cfg.output_dir)
        if a.simulate:
            sensor = LiveDisplay(SimulatedWheel(cfg.ticks_per_rev, noise_ticks=0.2,
                                                has_torque=a.torque != "off"), cfg)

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
        sensor = _open_sensor(a, cfg, allow_brake=True, **_sim_calibration_kwargs())
        with sensor:
            if not a.simulate:
                print(f"Board on {sensor.port}")
            def sim_spin():
                # Stand in for the operator's hand: spin forwards, then backwards.
                threading.Timer(0.2, sensor.push, args=(2.0,)).start()
                threading.Timer(cfg.check_spin_s / 2, sensor.push, args=(-2.0,)).start()

            ok = selftest.print_checks(selftest.run_checks(
                sensor, cfg, on_start=sim_spin if a.simulate else None,
                confirm=((lambda _q: False) if a.simulate
                         else (lambda q: selftest.ask_yes_no(q, sensor)))))
        raise SystemExit(0 if ok else 1)

    if a.command == "characterize":
        # sim: the wheel asked for, with a sensor at the nominal k
        kw = dict(_sim_calibration_kwargs(), inertia_kg_m2=a.inertia,
                  torque_k_nm_per_count=cfg.torque_k_nominal_nm_per_count)
        braked = any(u > 0 for u in a.setpoints)
        with _open_sensor(a, cfg, allow_brake=braked, **kw) as sensor:
            if not a.simulate:
                print(f"Board on {sensor.port}")
            on_ready = (lambda: threading.Timer(0.3, sensor.push).start()) if a.simulate else None
            ok = run_characterization(cfg, sensor, CsvStore(cfg.output_dir, tag=a.label), a,
                                      show_plot=show_plot, on_ready=on_ready)
        raise SystemExit(0 if ok else 1)

    if a.command == "calibrate-torque":
        cfg = replace(cfg, load_radius_m=a.radius_mm / 1000,
                      cal_masses_kg=tuple(m / 1000 for m in a.masses_g),
                      torque_full_scale_nm=a.full_scale_nm)
        store = CsvStore(cfg.output_dir)
        sensor = _open_sensor(a, cfg, allow_brake=True, **_sim_calibration_kwargs())
        with sensor:
            zero_raw = _gate_assembly_zero(sensor, cfg)
            prompt = (_sim_prompt(sensor, cfg) if a.simulate
                      else _operator_prompt(sensor, cfg.torque_safe_interval))
            run_torque_calibration(cfg, sensor, store, prompt, show_plot=show_plot,
                                   zero_raw=zero_raw)
        return

    if a.command == "compare-wheels":
        if a.inertia_b is None:
            raise SystemExit("compare-wheels needs the second wheel's CAD inertia: pass --inertia-b "
                             "[kg*m^2] or set wheel_b_inertia_kg_m2 in config.py.")
        cfg = replace(cfg, brake_setpoints_raw=tuple(sorted(set(a.setpoints) | {0})),
                      spindown_repeats=a.cw_repeats)
        store = CsvStore(cfg.output_dir)
        sensor = _open_sensor(a, cfg, allow_brake=True, **_sim_calibration_kwargs())
        with sensor:
            _gate_assembly_zero(sensor, cfg)
            on_ready = (lambda: threading.Timer(0.3, sensor.push).start()) if a.simulate else None
            # Unguarded on purpose: the rim is changed with the wheel unplugged, so the sensor
            # reads ~0 counts here, and the brake is off. _swap_wheel checks it is back after.
            prompt = (lambda _m: None) if a.simulate else (lambda m: ask(sensor, f"{m} "))
            run_wheel_comparison(cfg, sensor, store, a, prompt, on_ready=on_ready,
                                 guard=cfg.torque_safe_interval)
        return

    if a.command == "calibrate-brake":
        cfg = replace(cfg, brake_setpoints_raw=tuple(a.setpoints),
                      spindown_repeats=a.repeats)
        needs_sensor = a.method in ("static", "both")
        # The spin-down converts nothing with the torque calibration, so only these need it.
        torque_cal = _load_torque_cal(cfg.output_dir) if needs_sensor else None
        if needs_sensor and torque_cal is None:
            raise SystemExit(
                f"No valid torque calibration in {cfg.output_dir}. The '{a.method}' method reads "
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
            zero_raw = _gate_assembly_zero(sensor, cfg)
            on_ready = (lambda: threading.Timer(0.3, sensor.push).start()) if a.simulate else None
            if a.method == "static":
                run_brake_calibration(cfg, sensor, store, torque_cal, on_ready=on_ready,
                                      show_plot=show_plot, zero_raw=zero_raw)
            elif a.method == "spindown":
                run_spindown_calibration(
                    cfg, sensor, store, inertia, on_ready=on_ready, show_plot=show_plot,
                    guard=cfg.torque_safe_interval)
            else:
                _run_both_methods(cfg, sensor, store, torque_cal, inertia,
                                  on_ready=on_ready, show_plot=show_plot, zero_raw=zero_raw)
        print(f"\nData saved to {store.dir}")
        return


def _resolve_inertia(a, cfg) -> float | None:
    """Wheel inertia: --inertia if given, else the CAD value in the config."""
    return a.inertia if a.inertia is not None else cfg.wheel_inertia_kg_m2


def run_wheel_comparison(cfg, sensor, store, a, prompt, on_ready=None, guard=None):
    """Alternate between two wheels, measuring J_b/J_a against the same brake torques.

    Blocks are INTERLEAVED (A, B, A, B...) on purpose. The brake on this rig failed its own
    repeatability check, so running all of A and then all of B would let brake drift pose as an
    inertia difference -- the one thing this command exists to measure.
    """
    store.save_config(cfg)
    store.save_session(_session_meta(sensor))
    spins = {"A": [], "B": []}
    for block in range(a.blocks):
        for wheel, j in (("A", a.inertia_a), ("B", a.inertia_b)):
            _swap_wheel(sensor, cfg, prompt,
                        f"\nBlock {block + 1}/{a.blocks}, wheel {wheel} (J = {j:.5g} kg*m^2): "
                        "mount this wheel. You may unplug the wheel from the board to change "
                        "the rim. Plug it back in, then press Enter...")
            if a.simulate:
                sensor.inertia_kg_m2 = j      # the "swap", for a dry run
            if block == 0 and wheel == "A":
                condition_brake(cfg, sensor, on_ready=on_ready, guard=guard)
            spins[wheel] += record_spindowns(cfg, sensor, on_ready=on_ready, guard=guard,
                                             store=store, tag=f"wheel{wheel}_b{block + 1}",
                                             block=block)

    for w in ("A", "B"):
        _report_direction(cfg, spins[w])
    cmp_ = calibration.compare_wheels(
        spins["A"], spins["B"], a.inertia_a, a.inertia_b, cfg,
        mass_a_kg=cfg.wheel_mass_kg or float("nan"),
        mass_b_kg=(a.mass_b_g / 1000) if a.mass_b_g else float("nan"),
        radius_a_m=cfg.load_radius_m,
        radius_b_m=(a.radius_b_mm / 1000) if a.radius_b_mm else cfg.load_radius_m,
        label_a=a.label_a or "wheel A (config)", label_b=a.label_b or "wheel B")
    report.print_wheel_comparison(cmp_)
    store.save_calibration(cmp_, "wheel_comparison")
    print(f"\nData saved to {store.dir}")
    return cmp_


def condition_brake(cfg, sensor, on_ready=None, guard=None) -> None:
    """Take the brake through the sweep's setpoints once, up and back, before measuring.

    A magnetic particle brake remembers its history (remanence): after a rest it is weaker on
    the first rising leg than it ever is again, and some drag lingers after a high current. One
    unrecorded pass leaves the brake in the state every later sweep starts from, so the first
    measured leg is like all the others. Same dwell, ramp, current check and guard as a real
    point, with one push per setpoint.
    """
    if not cfg.brake_conditioning:
        return
    up = sorted({u for u in cfg.brake_setpoints_raw if u > 0})
    seq = up + up[-2::-1]
    if not seq:
        return
    print(f"\nConditioning the brake: one push at each of {', '.join(map(str, seq))} "
          "(not recorded), so the measured sweep starts from a settled brake.")
    try:
        for u in seq:
            sensor.set_brake(0)
            time.sleep(cfg.brake_cooldown_s)
            sensor.set_brake(u, on_step=_ramp_guard(sensor, guard))
            time.sleep(cfg.brake_settle_s)
            _check_brake_drawing(sensor, cfg, u)
            print(f"\nConditioning, setpoint {u}: after the beep, give the wheel one push and "
                  "let go.")
            report.beep()
            if on_ready:
                on_ready()
            record_coast(sensor, cfg, guard=guard)
            _check_interlock(sensor)
    finally:
        sensor.set_brake(0)
    print("\nConditioning done; measuring now.")


def _swap_wheel(sensor, cfg, prompt, message: str) -> None:
    """Let the operator change the wheel, unplugged if need be, and check the rig is back.

    The brake is off for the swap, and the prompt is not torque-guarded: an unplugged sensor
    reads ~0 counts, which is not an overload. Unplugging trips the firmware interlock the same
    way, so the latch is cleared once the sensor reads sanely again. The zero is re-checked
    because a remount can pre-stress the sensor; until it passes, the operator is asked again.
    """
    sensor.set_brake(0)
    prompt(message)
    while sensor.has_torque:
        try:
            zero = selftest.gate_torque_zero(sensor, cfg)
        except selftest.AssemblyError:
            r = selftest._sample_torque(sensor, cfg, 0.5).mean()
            prompt(f"\n  The torque sensor reads {r:.0f} counts, outside "
                   f"{cfg.torque_zero_count - cfg.torque_zero_max_deviation_raw:.0f}-"
                   f"{cfg.torque_zero_count + cfg.torque_zero_max_deviation_raw:.0f}. Is the "
                   "wheel plugged back in? If it is, the mount is pre-stressed: re-seat it. "
                   "Then press Enter...")
            continue
        print(f"  Torque sensor back: zero {zero:.0f} counts "
              f"({zero - cfg.torque_zero_count:+.0f} from midscale).")
        break
    tripped = getattr(sensor, "torque_limit_tripped", None)
    if tripped is not None and tripped():
        sensor.clear_torque_limit()
        print("  The board's torque interlock tripped during the swap (unplugged sensor); "
              "cleared.")


def _check_brake_drawing(sensor, cfg, setpoint: int) -> None:
    """Stop if the coil draws no current: a sweep with a dead brake records only friction.

    Without this, an unpowered or unplugged brake gives braked points identical to the
    brake-off ones, and the fit silently turns that into a meaningless curve.
    """
    if setpoint <= 0:
        return
    current = float(np.mean([sensor.read_sample().brake_current_raw for _ in range(20)]))
    expected = cfg.brake_min_current_per_setpoint * setpoint
    if current < expected:
        raise AcquisitionError(
            f"Setpoint {setpoint} but the coil draws only {current:.1f} counts (at least "
            f"{expected:.0f} expected): the brake is not being driven. Check the brake's 12 V "
            "supply and its connector, then run `frictest check`.")


def _run_both_methods(cfg, sensor, store, torque_cal, inertia, on_ready=None, show_plot=True,
                      zero_raw=None):
    """Run both routes over the same sweep and cross-check them.

    The comparison needs no inertia estimate: regressing the sensor's torque against the
    measured deceleration *gives* J. If the operator supplied one anyway, it is reported as a
    ratio against the measured value rather than being trusted.
    """
    store.save_config(cfg)
    store.save_session(_session_meta(sensor))
    guard = cfg.torque_safe_interval

    print("\n--- Method 1 of 2: static (torque sensor) ---")
    static_cal = run_brake_calibration(cfg, sensor, store, torque_cal, zero_raw=zero_raw,
                                       on_ready=on_ready, show_plot=show_plot)
    print("\n--- Method 2 of 2: spin-down (encoder only) ---")
    spins = record_spindowns(cfg, sensor, on_ready=on_ready, guard=guard, store=store)

    cmp_ = calibration.compare_brake_methods(list(static_cal.points), spins,
                                             inertia if inertia else float("nan"), cfg)
    j = inertia if inertia else cmp_.inertia_implied_kg_m2
    if not inertia:
        print(f"\nNo wheel inertia given, so using the measured J = {j:.5g} kg*m^2 "
              "from the comparison to scale the spin-down torques.")
    spin_cal = run_spindown_calibration(cfg, sensor, store, j, spins=spins, show_plot=show_plot)
    report.print_brake_comparison(cmp_, static_cal, spin_cal)
    store.save_calibration(cmp_, "brake_comparison")
    return static_cal, spin_cal, cmp_


def _gate_assembly_zero(sensor, cfg) -> float | None:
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
    lo, hi = cfg.torque_safe_interval
    print(f"\nTorque sensor zero {zero:.0f} counts ({dev:+.0f} from midscale, limit "
          f"+/-{cfg.torque_zero_max_deviation_raw:.0f}). The reading can move {zero - lo:.0f} "
          f"counts down and {hi - zero:.0f} up before the guard ({lo:.0f}-{hi:.0f}) trips.")
    return zero


def _load_torque_cal(out) -> dict | None:
    """The saved torque calibration, or None if there is none -- or it failed its own checks.

    An invalid calibration's k and r0 are not a rough answer for measuring: a bad r0 turns
    straight into fake drag.
    """
    cal = load_calibration(out, "torque")
    if cal is None or cal.get("valid", False):
        return cal
    why = "; ".join(cal.get("failures", [])) or "no reason recorded"
    print(f"\nIgnoring the torque calibration in {out}: it failed its own checks ({why}). "
          "Re-run `frictest calibrate-torque`.")
    return None


def _sim_calibration_kwargs() -> dict:
    """Ground-truth constants for the simulated rig, roughly matching the real hardware."""
    return dict(coulomb=0.3, viscous=0.0, push_speed=3.0, noise_ticks=0.2,
                torque_noise_counts=1.5, brake_k_b_nm_per_count=7.6e-6, brake_drag_nm=0.002)


def _operator_prompt(sensor, guard):
    """Ask for the next mass, with the torque live and guarded while it is being hung.

    The brake is holding the wheel meanwhile, so a mass that is too heavy loads the sensor right
    here; a reading outside `guard` raises AcquisitionError, and the run releases the brake.
    """
    def on_sample(s):
        check_guard(s.torque_raw, guard)

    def prompt(mass_kg: float) -> None:
        what = ("Take all masses off" if mass_kg == 0
                else f"Hang {mass_kg * 1000:.0f} g on the string")
        ask(sensor, f"\n  {what}, let it stop swinging, then press Enter...", on_sample)
    return prompt


def _sim_prompt(sensor, cfg):
    def prompt(mass_kg: float) -> None:
        sensor.apply_static_load(calibration.torque_from_mass(mass_kg, cfg))
    return prompt


if __name__ == "__main__":
    main()
