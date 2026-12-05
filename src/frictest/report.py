"""Presentation: console summary and plots."""
import math
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator

from .analysis import velocity
from .config import Config
from .models import Trial, TrialResult


def beep() -> None:
    """Audible 'ready for the next push' cue."""
    try:
        import winsound
        winsound.Beep(1000, 300)
    except (ImportError, RuntimeError):
        print("\a", end="", flush=True)


def print_result(r: TrialResult) -> None:
    print(f"Trial {r.index}: slope {r.slope_rev_s2:+.4f} rev/s^2  "
          f"(R2 {r.r2_linear:.3f}, "
          f"peak {r.peak_velocity_rev_s:.2f} rev/s, {r.duration_s:.1f} s)")
    if not math.isnan(r.torque_spin_mean_raw):
        print(f"  torque spin {r.torque_spin_mean_raw:.1f} +/- {r.torque_spin_std_raw:.1f}   "
              f"rest {r.torque_rest_mean_raw:.1f} +/- {r.torque_rest_std_raw:.1f} (raw)")


def print_summary(s: dict) -> None:
    print("\n=== Summary ===")
    print(f"Trials:                {s['n_trials']}")
    print(f"Slope mean +/- SD:     {s['slope_mean_rev_s2']:+.4f} +/- {s['slope_std_rev_s2']:.4f} rev/s^2 "
          f"(CV {s['slope_cv_pct']:.1f}%)")
    print(f"Slope trend / trial:   {s['slope_trend_per_trial']:+.5f} rev/s^2")
    if math.isnan(s["torque_spin_mean_raw"]):
        print("Torque:                n/a (no torque sensor)")
    else:
        print(f"Torque spin (raw):     {s['torque_spin_mean_raw']:.1f} +/- {s['torque_spin_std_raw']:.1f}")
        print(f"Torque rest (raw):     {s['torque_rest_mean_raw']:.1f} +/- {s['torque_rest_std_raw']:.1f}  "
              f"(drift {s['torque_rest_drift_per_trial']:+.2f}/trial)")
    print(f"Brake current (raw):   {s['brake_current_mean_raw']:.1f} +/- {s['brake_current_std_raw']:.1f}")


def _print_verdict(cal) -> None:
    for n in getattr(cal, "notes", ()):
        print(f"Note:                  {n}")
    if cal.valid:
        print("Verdict:               PASS")
    else:
        print("Verdict:               FAIL")
        for f in cal.failures:
            print(f"  - {f}")


def print_torque_calibration(cal) -> None:
    print("\n=== Torque sensor calibration ===")
    print(f"Sensitivity k:         {cal.k_nm_per_count:.6g} N*m/count")
    print(f"Zero offset r0:        {cal.offset_count:.1f} counts")
    print(f"Full scale:            {cal.full_scale_nm:.4g} N*m "
          f"({cal.full_scale_nm / abs(cal.k_nm_per_count):.0f} counts)")
    print(f"Points / R2:           {cal.n_points} / {cal.r2:.5f}")
    print(f"Residual RMS:          {cal.residual_rms_count:.2f} counts")
    print(f"Nonlinearity:          {cal.nonlinearity_pct_fs:.2f} % FS")
    print(f"Hysteresis (up/down):  {cal.hysteresis_pct_fs:.2f} % FS")
    print(f"Zero return:           {cal.zero_return_count:.2f} counts")
    _print_verdict(cal)


def print_brake_calibration(cal, inertia_kg_m2: float | None = None) -> None:
    if inertia_kg_m2 is None:
        print("\n=== Brake calibration (static: torque sensor) ===")
    else:
        print("\n=== Brake calibration (spin-down: encoder only) ===")
        print(f"Wheel inertia J:       {inertia_kg_m2:.5g} kg*m^2 "
              "(sets the absolute scale; the shape below does not depend on it)")
    print(f"Driver i = a*u + b:    a {cal.current_per_setpoint:.5g}, "
          f"b {cal.current_offset_raw:.2f} (R2 {cal.driver_r2:.5f})")
    print(f"Curve:                 degree {cal.curve_degree}, RMS {cal.curve_rms_nm:.4g} N*m "
          "(this is the model torque_at() uses)")
    print(f"Local gain k_b:        {cal.k_b_nm_per_count:.6g} N*m per current count")
    # The static intercept is the brake-off drag that reaches the sensor -- not the wheel's
    # friction, which only the encoder measures reliably (docs/calibration.md assumption A1).
    drag_note = ("brake-off drag reaching the sensor; not the wheel's friction"
                 if inertia_kg_m2 is None
                 else "zero by construction: the brake-off run was subtracted")
    print(f"Zero-current drag:     {cal.drag_nm:.5g} N*m ({drag_note})")
    print(f"Points / R2:           {cal.n_points} / {cal.torque_r2:.5f}")
    print(f"Residual RMS:          {cal.residual_rms_nm:.5g} N*m")
    print(f"Hysteresis (remanence):{cal.hysteresis_pct_fs:.2f} % FS")
    print(f"Speed sensitivity:     {cal.speed_sensitivity:.4f} (0 = speed-independent)")
    print(f"Linear over setpoints: {cal.linear_from_setpoint_raw}-{cal.linear_to_setpoint_raw} "
          "(the B1 curve bends at both ends; the gain is only valid here)")
    sat = cal.saturation_setpoint_raw
    print(f"Saturation knee:       {'none detected' if sat is None else f'setpoint {sat}'}")
    print(f"Peak slip power:       {cal.max_heat_w:.2f} W (brake rating 3.5 W continuous)")
    _print_verdict(cal)


def print_brake_comparison(cmp_, static_cal, spin_cal) -> None:
    """Side-by-side verdict on the two independent routes to the same curve."""
    print("\n=== Static vs spin-down ===")
    print(f"Shared setpoints:      {cmp_.n_shared}")
    print(f"Shape agreement R2:    {cmp_.shape_r2:.5f} "
          "(scale-free: do both methods see the same curve?)")
    print(f"Implied wheel J:       {cmp_.inertia_implied_kg_m2:.5g} kg*m^2 "
          "(from the two methods together; carries the sensor's k)")
    if not math.isnan(cmp_.inertia_ratio):
        print(f"  vs the CAD J:        {cmp_.inertia_used_kg_m2:.5g} kg*m^2 "
              f"(ratio {cmp_.inertia_ratio:.2f})")
    print(f"Sensor-only torque:    {cmp_.offset_nm:+.5g} N*m at brake-off")
    print(f"Local gain k_b:        static {static_cal.k_b_nm_per_count:.6g}, "
          f"spin-down {spin_cal.k_b_nm_per_count:.6g} N*m per current count")
    print(f"Curve degree:          static {static_cal.curve_degree}, "
          f"spin-down {spin_cal.curve_degree}")
    _print_verdict(cmp_)
    print("\nThe two routes fail differently: the static one inherits the torque sensor's zero,")
    print("gain and mounting; the spin-down one inherits only the encoder and the inertia. Where")
    print("they agree on shape, neither is making a scale error that the other would catch.")


def plot_calibration(cal, x, y, xlabel: str, ylabel: str, title: str,
                     save_to: Path | None = None, show: bool = True) -> None:
    """Two panels: the fit over the points, and the residuals that test its linearity."""
    import numpy as np

    x, y = np.asarray(x, float), np.asarray(y, float)
    slope, intercept = np.polyfit(x, y, 1)
    fit = slope * x + intercept
    order = np.argsort(x)
    fig, (ax_fit, ax_res) = plt.subplots(1, 2, figsize=(11, 4))
    ax_fit.plot(x[order], fit[order], "-", color="tab:gray", label="linear fit")
    ax_fit.plot(x, y, "o", label="points")
    ax_fit.set(xlabel=xlabel, ylabel=ylabel, title=title)
    ax_fit.legend()
    ax_res.axhline(0, color="tab:gray", lw=1)
    ax_res.plot(x, y - fit, "o")
    # Systematic sign patterns here mean curvature; scatter means noise.
    ax_res.set(xlabel=xlabel, ylabel=f"residual ({ylabel})", title="Residuals")
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=120)
    if show:
        plt.show()
    plt.close(fig)


def plot_trials(trials: list[Trial], results: list[TrialResult], cfg: Config,
                save_to: Path | None = None, show: bool = True) -> None:
    fig, (ax_v, ax_s) = plt.subplots(1, 2, figsize=(11, 4))
    for tr in trials:
        t, v = velocity(tr, cfg)
        ax_v.plot(t, v, label=f"trial {tr.index}")
    ax_v.set(xlabel="time (s)", ylabel="speed (rev/s)", title="Velocity decay")
    ax_v.legend()
    decel = [abs(r.slope_rev_s2) for r in results]
    ax_s.plot([r.index for r in results], decel, "o-")
    ax_s.set(xlabel="trial", ylabel="|slope| (rev/s^2)", title="Deceleration per trial")
    ax_s.xaxis.set_major_locator(MaxNLocator(integer=True))
    ax_s.set_ylim(0, max(decel) * 1.1)   # from 0, so trial-to-trial changes are shown in proportion
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=120)
    if show:
        plt.show()
    plt.close(fig)


def _mnm(x: float) -> str:
    return "      -" if not math.isfinite(x) else f"{x * 1e3:7.3f}"


def print_characterization(ch, mass_k: float | None = None) -> bool:
    """The routine result: torques per setpoint by both routes, and a single verdict."""
    print(f"\n=== Wheel characterization{f': {ch.label}' if ch.label else ''} ===")
    print(f"Friction torque:       {ch.friction_mean_nm * 1e3:.3f} +/- {ch.friction_sd_nm * 1e3:.3f} "
          f"mN*m  (encoder, CV {ch.friction_cv_pct:.1f}%, {len(ch.friction_nm)} brake-off pushes)")
    print(f"  per push (mN*m):     {', '.join(f'{x * 1e3:.3f}' for x in ch.friction_nm)}")
    print(f"Wheel inertia J:       {ch.inertia_kg_m2:.5g} kg*m^2 (sets the encoder scale)")
    print(f"Sensor scale k:        {ch.k_nm_per_count:.4g} N*m/count (nominal: RTS-10 certificate average)")
    if mass_k is not None:
        print(f"  mass calibration:    {mass_k:.4g} N*m/count on this rig (not used; "
              f"nominal / mass = {ch.k_nm_per_count / mass_k:.3f})")
    print("\nSetpoint  current   n   encoder   sensor   |  brake only:  encoder   sensor  "
          "sensor/enc   CV     R2 min")
    print("                          (mN*m)    (mN*m)   |               (mN*m)    (mN*m)")
    for lv in ch.levels:
        cv = lv.encoder_cv_pct if lv.setpoint_raw == 0 else lv.encoder_brake_cv_pct
        ratio = "      -" if not math.isfinite(lv.sensor_over_encoder) \
            else f"{lv.sensor_over_encoder:7.2f}"
        print(f"{lv.setpoint_raw:>8} {lv.current_mean_raw:8.1f} {lv.n:3d} {_mnm(lv.encoder_mean_nm)}"
              f"  {_mnm(lv.sensor_mean_nm)}   |             {_mnm(lv.encoder_brake_mean_nm)}"
              f"  {_mnm(lv.sensor_brake_mean_nm)}    {ratio}  {cv:5.1f}%  {lv.min_r2:.4f}")
    off = next((lv for lv in ch.levels if lv.setpoint_raw == 0), None)
    if off is not None and math.isfinite(off.sensor_over_encoder):
        print(f"\nBrake-off, the sensor sees {off.sensor_over_encoder:.0%} of the friction the "
              "encoder measures (about two thirds on the test rig: assumption A1). Braked rows "
              "compare brake-only torque, which crosses the sensor in full: near 1, within the "
              "nominal k's +/-5%.")
    if ch.expected_range_nm:
        lo, hi = ch.expected_range_nm
        print(f"Expected band:         {lo * 1e3:.3f}-{hi * 1e3:.3f} mN*m")
    for n in ch.notes:
        print(f"Note:                  {n}")
    print(f"Verdict:               {'PASS' if ch.valid else 'FAIL'}")
    for f in ch.failures:
        print(f"  - {f}")
    return ch.valid


def plot_characterization(ch, save_to: Path | None = None, show: bool = True,
                          keep_open: bool = False) -> None:
    """Per-push torque by both routes, and the per-setpoint means against setpoint."""
    fig, (ax_p, ax_l) = plt.subplots(1, 2, figsize=(11, 4))
    idx = [p.index for p in ch.pushes]
    ax_p.plot(idx, [p.encoder_nm * 1e3 for p in ch.pushes], "o", label="encoder (J * 2pi * slope)")
    ax_p.plot(idx, [p.sensor_nm * 1e3 for p in ch.pushes], "s", mfc="none", label="sensor (k * counts)")
    for p in ch.pushes:
        ax_p.annotate(str(p.setpoint_raw), (p.index, p.encoder_nm * 1e3), fontsize=7,
                      textcoords="offset points", xytext=(0, 5), ha="center")
    ax_p.set(xlabel="push", ylabel="torque (mN*m)", title="Each push (label: setpoint)")
    ax_p.xaxis.set_major_locator(MaxNLocator(integer=True))
    ax_p.legend()
    u = [lv.setpoint_raw for lv in ch.levels]
    ax_l.errorbar(u, [lv.encoder_mean_nm * 1e3 for lv in ch.levels],
                  yerr=[(lv.encoder_sd_nm if math.isfinite(lv.encoder_sd_nm) else 0) * 1e3
                        for lv in ch.levels], fmt="o-", capsize=3, label="encoder")
    ax_l.errorbar(u, [lv.sensor_mean_nm * 1e3 for lv in ch.levels],
                  yerr=[(lv.sensor_sd_nm if math.isfinite(lv.sensor_sd_nm) else 0) * 1e3
                        for lv in ch.levels], fmt="s--", mfc="none", capsize=3, label="sensor")
    ax_l.set(xlabel="brake setpoint", ylabel="total torque (mN*m)", title="Per setpoint")
    ax_l.set_ylim(bottom=0)
    ax_l.legend()
    fig.suptitle(f"Characterization{f': {ch.label}' if ch.label else ''}"
                 f"  -  {'PASS' if ch.valid else 'FAIL'}", fontsize=11)
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=120)
    if show:
        plt.show()
    if not keep_open:
        plt.close(fig)


_PHASE_SHADE = {"zero": "#E8E8E8", "ramp": "#F6DDC8", "settle": "#F6DDC8", "rest": "#D6E6F5",
                "wait": "#F5D0D0"}


def plot_characterization_trace(trace, cfg: Config, ch=None, save_to: Path | None = None,
                                show: bool = True) -> None:
    """The whole run, start to end: torque, wheel speed and brake current against time.

    `trace` is SampleLog.frame(). Shaded: zero-current dwell (grey), ramp and settle (orange),
    rest reading (blue), retake waits (red). With `ch`, each push's sensor zero is drawn over
    its rest window, red where the stopped tail replaced the rest reading. Each push's
    coasting mean (the fitted samples, phase "coast") is drawn as an orange bar.
    """
    import numpy as np
    from .models import tick_delta

    t = trace["t_s"].to_numpy(float)
    if len(t) < 2:
        return
    fig, (ax_t, ax_v, ax_b) = plt.subplots(3, 1, figsize=(13, 8), sharex=True,
                                           gridspec_kw={"height_ratios": [3, 2, 1.4]})

    # Phase spans: contiguous runs of the same (push, phase).
    key = trace["push"].astype(str) + "|" + trace["phase"].astype(str)
    edges = np.flatnonzero(key.to_numpy()[1:] != key.to_numpy()[:-1]) + 1
    starts, ends = np.r_[0, edges], np.r_[edges, len(t)]
    for s, e in zip(starts, ends):
        colour = _PHASE_SHADE.get(trace["phase"].iat[s])
        if colour:
            for ax in (ax_t, ax_v, ax_b):
                ax.axvspan(t[s], t[min(e, len(t) - 1)], color=colour, lw=0, zorder=0)

    # Push labels: number and setpoint, at the start of each push's coast.
    for n in sorted(set(trace["push"]) - {0}):
        sel = (trace["push"] == n) & (trace["phase"] == "push")
        if sel.any():
            t0 = t[sel.to_numpy()][0]
            u = int(trace.loc[sel, "setpoint_raw"].iat[0])
            for ax in (ax_t, ax_v, ax_b):
                ax.axvline(t0, color="#999999", lw=0.6, zorder=1)
            ax_t.annotate(f"{n}\n{'off' if u == 0 else u}", (t0, 1), xycoords=("data", "axes fraction"),
                          xytext=(3, -3), textcoords="offset points", va="top", fontsize=7)

    tq = trace["torque_raw"]
    if tq.notna().any():
        ax_t.plot(t, tq.to_numpy(float), lw=0.6, color="#2C64A3", zorder=2)
        if ch is not None:
            for p in ch.pushes:
                sel = ((trace["push"] == p.index) & (trace["phase"] == "rest")).to_numpy()
                if sel.any() and np.isfinite(p.zero_raw):
                    tail = p.zero_source == "tail"
                    ax_t.hlines(p.zero_raw, t[sel][0], t[sel][-1], lw=2.5, zorder=3,
                                color="#C0392B" if tail else "#111111")
        # Coasting mean: the torque averaged over the fitted samples (phase "coast"), the
        # number the sensor route uses. Drawn from the log, so an aborted run shows it too.
        coast_mean = {}
        for n in sorted(set(trace["push"]) - {0}):
            sel = ((trace["push"] == n) & (trace["phase"] == "coast")).to_numpy()
            if sel.sum() >= 2:
                m = float(np.nanmean(tq.to_numpy(float)[sel]))
                coast_mean[n] = m
                ax_t.hlines(m, t[sel][0], t[sel][-1], lw=2.5, color="#E67E22", zorder=4)
        if ch is not None:
            for p in ch.pushes:
                if p.index in coast_mean and np.isfinite(p.delta_counts):
                    sel = ((trace["push"] == p.index) & (trace["phase"] == "coast")).to_numpy()
                    ax_t.annotate(f"{p.delta_counts:+.0f}", (t[sel][-1], coast_mean[p.index]),
                                  xytext=(3, 0), textcoords="offset points", va="center",
                                  fontsize=7, color="#A04000")
        ax_t.set_ylabel("torque (counts)")
        ax_t.set_title("Torque sensor  (black bar: zero used; red bar: tail zero replaced the "
                       "rest reading; orange bar: mean while coasting through the fit window, "
                       "labelled with counts above the zero)", fontsize=9, loc="left")
    else:
        ax_t.text(0.5, 0.5, "no torque sensor", transform=ax_t.transAxes, ha="center")

    enc = trace["encoder"].to_numpy(np.uint32)
    pos = np.r_[0, np.cumsum(tick_delta(enc[:-1], enc[1:]))] / cfg.ticks_per_rev
    lo = np.searchsorted(t, t - cfg.smooth_window_s)
    dt = t - t[lo]
    speed = np.abs(pos - pos[lo]) / np.where(dt > 0, dt, np.inf)
    ax_v.plot(t, speed, lw=0.8, color="#2E7D4F", zorder=2)
    band = cfg.spindown_speed_window_rev_s
    ax_v.axhspan(max(band[0], cfg.brake_min_speed_rev_s), band[1], color="#2E7D4F", alpha=0.08,
                 lw=0, zorder=1)
    ax_v.set_ylabel("wheel speed\n(rev/s, encoder)")
    ax_v.set_ylim(bottom=0)
    ax_v.set_title("Wheel speed from the encoder  (green band: fit window)", fontsize=9, loc="left")

    ax_b.plot(t, trace["brake_current_raw"].to_numpy(float), lw=0.8, color="#C4581A", zorder=2)
    ax_b.set_ylabel("coil current\n(counts)")
    ax_b.set_xlabel("time since start (s)")
    ax_b.set_title("Brake coil current (measured)", fontsize=9, loc="left")
    fig.suptitle(f"Characterization, whole run{f': {ch.label}' if ch is not None and ch.label else ''}"
                 + (f"  -  {'PASS' if ch.valid else 'FAIL'}" if ch is not None else "  -  aborted"),
                 fontsize=11)
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=120)
    if show:
        plt.show()
    plt.close(fig)


def print_wheel_comparison(cmp_) -> None:
    """Measured versus CAD inertia ratio for two wheels."""
    def _wheel(tag, label, j, m, f):
        mass = "mass not given" if math.isnan(m) else f"{m * 1000:.1f} g"
        shape = "" if math.isnan(f) else f", J/(m R^2) = {f:.2f}"
        print(f"Wheel {tag} ({label}):")
        print(f"  J (CAD):             {j:.5g} kg*m^2   [{mass}{shape}]")

    print("\n=== Wheel comparison ===")
    _wheel("A", cmp_.label_a or "unnamed", cmp_.inertia_a_kg_m2,
           cmp_.mass_a_kg, cmp_.shape_factor_a)
    _wheel("B", cmp_.label_b or "unnamed", cmp_.inertia_b_kg_m2,
           cmp_.mass_b_kg, cmp_.shape_factor_b)
    print(f"Shared setpoints:      {cmp_.n_pairs}  {list(cmp_.setpoints)}")
    print(f"Ratio J_b/J_a  CAD:    {cmp_.ratio_cad:.4f}")
    if math.isnan(cmp_.ratio_measured):
        print("Ratio J_b/J_a  measured: not enough shared setpoints")
    else:
        sd = "" if math.isnan(cmp_.ratio_sd) else f" +/- {cmp_.ratio_sd:.4f}"
        print(f"Ratio J_b/J_a  measured: {cmp_.ratio_measured:.4f}{sd} "
              f"({cmp_.disagreement_pct:.1f}% from CAD)")
    _print_verdict(cmp_)
    print("\nThis tests the CAD models against the rig's own dynamics. It gives no absolute")
    print("inertia and no sensor scale -- the torque sensor takes no part in it. Agreement means")
    print("the two CAD models are consistent with each other and with how the wheel decelerates.")
