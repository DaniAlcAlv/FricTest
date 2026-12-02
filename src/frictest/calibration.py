"""Pure calibration models and fits. No I/O, no hardware.

Implements the models documented in docs/calibration.md:

  torque sensor   tau = k * (r - r0)                      [N*m from raw counts]
  brake driver    i   = a * u + b                         [raw current from raw setpoint]
  brake torque    tau = tau_drag + k_b * i                [N*m from raw current]

Every fit returns the diagnostics that test its own assumptions, plus an explicit
`valid` flag and the list of failures. A calibration that is merely computed is not
usable; the caller is expected to check `valid` rather than trust the number.
"""
from dataclasses import dataclass, field

import numpy as np

from .config import Config

NAN = float("nan")
OZ_IN_NM = 0.00706155       # 1 inch-ounce in N*m; datasheets quote both the sensor and brake in oz-in


# --------------------------------------------------------------------------- known torque


def torque_from_mass(mass_kg: float, cfg: Config) -> float:
    """Torque a hanging mass applies at the wheel rim: tau = m * g * R.

    The wheel's own mass does not appear: its centre of mass is on the rotation axis,
    so its weight has zero moment arm (docs/calibration.md section 3).
    """
    return mass_kg * cfg.gravity_m_s2 * cfg.load_radius_m


def max_safe_mass_kg(cfg: Config, zero_offset_nm: float = 0.0) -> float:
    """Heaviest mass that keeps the sensor within torque_safety_fraction_fs of full scale.

    `zero_offset_nm` is the assembly pre-stress, subtracted whatever its sign: whether the load
    adds to it or opposes it depends on which side the mass hangs. If they oppose, this is merely
    conservative; if they add, it is what keeps the mass set legal.
    """
    budget = cfg.torque_full_scale_nm * cfg.torque_safety_fraction_fs - abs(zero_offset_nm)
    return max(0.0, budget) / (cfg.gravity_m_s2 * cfg.load_radius_m)


# --------------------------------------------------------------------------- containers


@dataclass(frozen=True)
class TorqueCalPoint:
    """One static load point."""
    mass_kg: float
    torque_nm: float        # applied, from mass and radius
    raw_mean: float         # sensor reading, counts
    raw_std: float
    ascending: bool         # True on the up-leg of the sweep, False on the down-leg
    t_s: float = 0.0        # seconds since the start of the sweep (for drift analysis)
    slipped: bool = False   # encoder moved -> the brake did not hold, equilibrium did not hold
    # The wheel held but the reading cannot be the load (e.g. the mass rests on the floor).
    discarded: bool = False

    @property
    def excluded(self) -> bool:
        return self.slipped or self.discarded


@dataclass(frozen=True)
class BrakeCalPoint:
    """One brake setpoint, measured while the wheel is slipping."""
    setpoint_raw: int
    current_mean_raw: float
    torque_nm: float        # measured brake torque, calibrated via a TorqueCalibration
    torque_raw_mean: float
    speed_mean_rev_s: float
    ascending: bool
    t_s: float = 0.0
    # Torque-vs-speed slope measured *within* this coast-down, where the current is fixed.
    # NaN means the point carries no speed information (assumption A12 untested).
    torque_speed_slope_nm_per_rev_s: float = NAN
    speed_span_rev_s: float = 0.0


@dataclass(frozen=True)
class TorqueCalibration:
    k_nm_per_count: float
    offset_count: float
    r2: float
    residual_rms_count: float
    nonlinearity_pct_fs: float
    hysteresis_pct_fs: float
    zero_return_count: float
    n_points: int
    full_scale_nm: float
    load_radius_m: float
    valid: bool
    failures: tuple[str, ...] = ()
    points: tuple[TorqueCalPoint, ...] = field(default=(), repr=False)
    nonlinearity_limit_pct_fs: float = NAN   # the limit actually applied (scales with the masses)
    notes: tuple[str, ...] = ()

    def to_nm(self, raw):
        """Raw counts -> N*m. Scalar or array."""
        return self.k_nm_per_count * (np.asarray(raw, dtype=float) - self.offset_count)


@dataclass(frozen=True)
class BrakeCalibration:
    # driver: i = a * u + b
    current_per_setpoint: float
    current_offset_raw: float
    driver_r2: float
    # Full curve through all points: the brake's real law. The B1 torque-vs-current curve is
    # convex throughout the range this rig can reach, so a single gain is a local convenience
    # and this polynomial is what `torque_at` actually evaluates.
    curve_coeffs: tuple[float, ...]
    curve_degree: int
    curve_rms_nm: float
    # brake: tau = tau_drag + k_b * i, the LOCAL gain over the linear window below
    k_b_nm_per_count: float
    # Intercept at zero coil current: the brake-off drag that REACHES THE SENSOR (residual
    # particle drag plus bearing drag). Not a measure of the wheel's friction: at ~20 counts it
    # is within the zero's uncertainty (docs/calibration.md assumption A1). Friction comes from
    # the encoder.
    drag_nm: float
    torque_r2: float
    residual_rms_nm: float
    hysteresis_pct_fs: float
    # Torque swing attributable to speed, as a fraction of full scale. 0 = speed-independent.
    speed_sensitivity: float
    saturation_setpoint_raw: int | None   # first setpoint above the linear region, if any
    # Setpoint span over which the linear model is valid. The B1 curve bends at both ends, so a
    # single gain is only meaningful inside this window.
    linear_from_setpoint_raw: int
    linear_to_setpoint_raw: int
    max_heat_w: float                     # peak slip power; datasheet limit is 3.5 W continuous
    # Torque beyond which commanding the brake would overload the torque sensor. The brake
    # outranges the sensor, so this -- not the brake's own capacity -- is the binding limit.
    safe_torque_limit_nm: float
    n_points: int
    valid: bool
    failures: tuple[str, ...] = ()
    notes: tuple[str, ...] = ()      # expected properties worth reporting, but not faults
    points: tuple[BrakeCalPoint, ...] = field(default=(), repr=False)

    def current_at(self, setpoint_raw):
        """Coil current [raw counts] the driver produces for a raw setpoint."""
        return (self.current_per_setpoint * np.asarray(setpoint_raw, dtype=float)
                + self.current_offset_raw)

    def torque_at(self, setpoint_raw):
        """Predicted brake torque [N*m] for a raw setpoint, through the driver and the curve.

        Uses the fitted curve, not the local linear gain: over the range this rig can reach the
        B1's response is convex everywhere, so extrapolating the gain is wrong by design.
        """
        return np.polyval(self.curve_coeffs, self.current_at(setpoint_raw))

    def setpoint_for_torque(self, torque_nm: float) -> int | None:
        """Raw setpoint that produces a wanted brake torque, or None if the curve cannot reach it.

        Inverts the curve by search rather than algebraically, so it works for any degree and
        stays on the measured branch instead of picking up a spurious polynomial root.

        Raises if the wanted torque would overload the torque sensor. The brake outranges the
        sensor, so a reachable setpoint is not the same as a safe one, and this is the method
        someone would reach for when using the brake as a torque source.
        """
        if torque_nm > self.safe_torque_limit_nm:
            raise ValueError(
                f"{torque_nm:.4g} N*m exceeds the safe limit of {self.safe_torque_limit_nm:.4g} N*m "
                "for this torque sensor. The brake can deliver it; the sensor cannot survive it.")
        lo = min(p.setpoint_raw for p in self.points)
        hi = max(p.setpoint_raw for p in self.points)
        grid = np.linspace(lo, hi, 2048)
        tau = self.torque_at(grid)
        if not (tau.min() <= torque_nm <= tau.max()):
            return None
        return int(round(float(grid[int(np.argmin(np.abs(tau - torque_nm)))])))


@dataclass(frozen=True)
class SpindownPoint:
    """One coast-down at a fixed brake setpoint. Encoder only -- no torque sensor needed."""
    setpoint_raw: int
    current_mean_raw: float
    slope_rev_s2: float          # decay slope, negative
    r2: float
    # Slopes over the fast and slow halves of the speed range, for the speed-independence test.
    slope_fast_rev_s2: float = NAN
    slope_slow_rev_s2: float = NAN
    speed_mean_rev_s: float = NAN
    speed_span_rev_s: float = 0.0
    ascending: bool = True
    t_s: float = 0.0
    torque_raw_mean: float = NAN   # sensor reading if present; unused by the fit, kept for compare
    direction: int = 0             # +1/-1 rotation; unused by the fit, recorded for assumption A5
    block: int = 0                 # compare-wheels: each block is referenced to its own baseline


@dataclass(frozen=True)
class BrakeComparison:
    """Static (sensor) versus spin-down (dynamics) brake calibration, on shared setpoints."""
    n_shared: int
    shape_r2: float                # how well the two methods agree on the SHAPE of the curve
    inertia_implied_kg_m2: float   # slope of tau_static vs delta-alpha: J in units of the sensor's k
    inertia_used_kg_m2: float      # what the spin-down fit assumed (the CAD value)
    inertia_ratio: float           # implied / used
    offset_nm: float               # brake-off drag the sensor sees and the spin-down subtracts
    valid: bool
    failures: tuple[str, ...] = ()
    notes: tuple[str, ...] = ()


# --------------------------------------------------------------------------- shared fitting


def _linfit(x: np.ndarray, y: np.ndarray) -> tuple[float, float, float]:
    """Least-squares y = slope*x + intercept, plus R^2. NaN R^2 when x or y is degenerate."""
    slope, intercept = np.polyfit(x, y, 1)
    r2 = NAN if np.ptp(x) == 0 or np.ptp(y) == 0 else float(np.corrcoef(x, y)[0, 1] ** 2)
    return float(slope), float(intercept), r2


def _longest_linear_run(x: np.ndarray, y: np.ndarray, tol: float) -> np.ndarray:
    """Boolean mask of the longest contiguous (in x) run that is straight within `tol`.

    Needed because the brake's torque-vs-current curve bends at BOTH ends: a convex toe at low
    current and saturation near rated current. Ties are broken toward the flattest run.
    """
    order = np.argsort(x)
    n = len(x)
    best, best_len, best_err = None, 0, np.inf
    for start in range(n - 2):
        for stop in range(start + 3, n + 1):
            idx = order[start:stop]
            if len(np.unique(x[idx])) < 2:
                continue
            slope, intercept = np.polyfit(x[idx], y[idx], 1)
            err = float(np.max(np.abs(y[idx] - (slope * x[idx] + intercept))))
            if err <= tol and (len(idx) > best_len or (len(idx) == best_len and err < best_err)):
                best, best_len, best_err = idx, len(idx), err
    mask = np.zeros(n, dtype=bool)
    if best is None:                      # nothing is straight: fall back to the whole sweep
        mask[:] = True
    else:
        mask[best] = True
    return mask


def _hysteresis_pct_fs(up_x, up_y, dn_x, dn_y, full_scale: float) -> float:
    """Largest up-leg vs down-leg disagreement at a shared x, as % of full scale.

    NaN when the sweep had no down-leg (nothing to compare), which the caller reports
    as "not tested" rather than as a pass.
    """
    if len(dn_x) == 0 or len(up_x) == 0 or full_scale == 0:
        return NAN
    shared = np.intersect1d(up_x, dn_x)
    if len(shared) == 0:
        return NAN
    gaps = [abs(float(np.mean(up_y[up_x == v])) - float(np.mean(dn_y[dn_x == v]))) for v in shared]
    return max(gaps) / abs(full_scale) * 100


# --------------------------------------------------------------------------- torque sensor


def _worst_load(good: list[TorqueCalPoint], k: float, intercept: float, cfg: Config) -> str:
    """Name the mass the fit disagrees with most, as the mass it actually behaves like.

    A strain gauge rated at 0.1 % nonlinearity does not bend by 2 %; a mislabelled mass, a hanger
    left uncounted or a string rubbing does. Stating it as grams points the operator at the scale,
    not at the electronics.
    """
    others = {}
    for p in good:
        if p.mass_kg > 0:
            others.setdefault(p.mass_kg, []).append(p.raw_mean)
    if len(others) < 3 or k == 0:
        return ""
    worst, worst_err = None, 0.0
    for m, raws in others.items():
        rest = [p for p in good if p.mass_kg != m]
        kk, cc = np.polyfit([p.raw_mean for p in rest], [p.torque_nm for p in rest], 1)
        acts = (kk * float(np.mean(raws)) + cc) / (cfg.gravity_m_s2 * cfg.load_radius_m)
        if abs(acts - m) > abs(worst_err):
            worst, worst_err = m, acts - m
    return (f"; worst load: the {worst * 1000:g} g point behaves like "
            f"{(worst + worst_err) * 1000:.1f} g against the others -- weigh it as hung")


def fit_torque_calibration(points: list[TorqueCalPoint], cfg: Config) -> TorqueCalibration:
    """Fit tau = k * (r - r0) over the loaded points and test every assumption behind it.

    Slipped and discarded points are left out: they measured slip torque, or no load at all,
    not the applied torque (finding F4 in docs/calibration.md).
    """
    good = [p for p in points if not p.excluded]
    if len(good) < 3:
        raise ValueError(f"Need at least 3 usable calibration points, got {len(good)}.")
    if not any(p.mass_kg > 0 for p in good):
        # Only zeros left (the brake could not hold even the lightest mass): there is no slope to
        # fit, and k would come out as exactly 0.
        raise ValueError("No loaded point survived, only zeros: nothing to fit. The brake could "
                         "not hold even the lightest mass; check that it is powered, or raise "
                         "cal_hold_setpoint_raw.")

    raw = np.array([p.raw_mean for p in good])
    tau = np.array([p.torque_nm for p in good])
    fs = cfg.torque_full_scale_nm

    # Fit torque as a function of counts, so the slope is k [N*m/count] directly.
    k, intercept, r2 = _linfit(raw, tau)
    offset = -intercept / k if k != 0 else NAN          # counts at zero torque
    resid_nm = tau - (k * raw + intercept)
    resid_rms_count = float(np.sqrt(np.mean(resid_nm ** 2)) / abs(k)) if k != 0 else NAN
    nonlin_pct = float(np.max(np.abs(resid_nm)) / fs * 100) if fs else NAN

    up = np.array([p.ascending for p in good])
    hyst_pct = _hysteresis_pct_fs(tau[up], raw[up], tau[~up], raw[~up],
                                  fs / abs(k) if k else 0.0)

    zeros = [p.raw_mean for p in points if p.mass_kg == 0 and not p.excluded]
    zero_return = float(np.ptp(zeros)) if len(zeros) > 1 else NAN

    failures = []
    if not (r2 >= cfg.cal_min_r2):
        failures.append(f"R2 {r2:.5f} < {cfg.cal_min_r2} (expect a mechanical fault, not noise)")
    nl_limit = nonlinearity_limit_pct_fs(cfg, float(tau.max()))
    if not (nonlin_pct <= nl_limit):
        failures.append(f"nonlinearity {nonlin_pct:.2f}% FS > {nl_limit:.2f}% (what a "
                        f"{cfg.cal_mass_tolerance_frac:.0%} mass tolerance can explain)"
                        + _worst_load(good, k, intercept, cfg))
    if np.isnan(hyst_pct):
        failures.append("hysteresis not tested (no descending leg)")
    elif hyst_pct > cfg.cal_max_hysteresis_pct:
        failures.append(f"hysteresis {hyst_pct:.2f}% FS > {cfg.cal_max_hysteresis_pct}% "
                        "(bearing stiction; static readings unreliable)")
    # Drift counts only if it clears both the fit scatter and the per-point noise: a zero return
    # inside the noise is not evidence of drift, however small the fit residuals happen to be.
    noise = float(np.median([p.raw_std for p in good])) if good else NAN
    drift_limit = np.nanmax([2 * resid_rms_count, noise])
    if not np.isnan(zero_return) and not np.isnan(drift_limit) and zero_return > drift_limit:
        failures.append(f"zero drifted {zero_return:.1f} counts, beyond the noise and scatter "
                        f"floor ({drift_limit:.1f}); fit is drift-limited")
    if any(p.slipped for p in points):
        failures.append(f"{sum(p.slipped for p in points)} point(s) slipped (the brake did not "
                        "hold) and were left out")
    if any(p.discarded for p in points):
        failures.append(f"{sum(p.discarded for p in points)} point(s) discarded: the reading "
                        "could not be the load (mass resting on something?)")

    return TorqueCalibration(
        k_nm_per_count=k,
        offset_count=offset,
        r2=r2,
        residual_rms_count=resid_rms_count,
        nonlinearity_pct_fs=nonlin_pct,
        hysteresis_pct_fs=hyst_pct,
        zero_return_count=zero_return,
        n_points=len(good),
        full_scale_nm=fs,
        load_radius_m=cfg.load_radius_m,
        valid=not failures,
        failures=tuple(failures),
        points=tuple(points),
        nonlinearity_limit_pct_fs=nl_limit,
        notes=(f"k is only as good as the masses: with a {cfg.cal_mass_tolerance_frac:.0%} "
               f"tolerance, expect it within about +/-{cfg.cal_mass_tolerance_frac:.0%} "
               "(simulation, 95%). Weigh the loads as hung to do better.",),
    )


def nonlinearity_limit_pct_fs(cfg: Config, max_torque_nm: float) -> float:
    """Largest residual [% FS] that the stated mass tolerance can produce on its own.

    A mass that is `tol` off puts a residual of up to `tol * tau_max` on the heaviest point,
    which is where it is largest. On top of that sits the sensor's own datasheet nonlinearity.
    Scaling with the heaviest load keeps the test equally strict if the masses change; a fixed
    % FS would be too strict for heavy masses and meaninglessly loose for light ones.
    """
    fs = cfg.torque_full_scale_nm
    return (cfg.cal_mass_tolerance_frac * max_torque_nm / fs * 100
            + cfg.cal_sensor_nonlinearity_pct)


# --------------------------------------------------------------------------- brake


def safe_torque_limit_nm(cfg: Config, zero_offset_nm: float = 0.0) -> float:
    """Ceiling on *applied* brake torque, derated by the assembly's own static torque.

    The RTS-10 is rated on the total torque crossing it, so a pre-stressed mount has already
    spent part of the budget. Spending it twice is how you drive the sensor past its rating
    while believing you are at 70% of it.
    """
    return max(0.0, cfg.torque_full_scale_nm * cfg.brake_safety_fraction_fs - abs(zero_offset_nm))


def zero_offset_to_nm(cfg: Config, zero_raw: float | None, k_nm_per_count: float) -> float:
    """Static torque implied by an unloaded reading away from midscale. 0 when unknown."""
    return 0.0 if zero_raw is None else abs(zero_raw - cfg.torque_zero_count) * abs(k_nm_per_count)


def fit_brake_calibration(points: list[BrakeCalPoint], cfg: Config,
                          zero_offset_nm: float = 0.0) -> BrakeCalibration:
    """Fit the driver (setpoint -> current) and the brake (current -> torque) separately.

    Fitting the two links apart means a torque nonlinearity is attributed to the brake
    rather than silently absorbed into the driver gain (docs/calibration.md section 4).
    """
    if len(points) < 3:
        raise ValueError(f"Need at least 3 brake points, got {len(points)}.")

    u = np.array([p.setpoint_raw for p in points], dtype=float)
    i = np.array([p.current_mean_raw for p in points])
    tau = np.array([p.torque_nm for p in points])
    v = np.array([p.speed_mean_rev_s for p in points])
    up = np.array([p.ascending for p in points])
    fs = cfg.torque_full_scale_nm

    a, b, driver_r2 = _linfit(u, i)

    # Find the usable linear region. The B1's published torque-vs-current curve is convex at low
    # current and saturates near rated current, so the straight part is in the MIDDLE: testing
    # only for an upper knee would fit a line through the low-current bend and miss both ends.
    tol = cfg.brake_linear_tol_fraction_fs * fs

    # The brake's real law: lowest-degree polynomial that fits within tolerance. Degree 1 is tried
    # first, so a genuinely linear brake still reports a straight line rather than a fitted wiggle.
    n_distinct = len(np.unique(i))
    coeffs, degree = None, 1
    for deg in range(1, min(3, n_distinct - 1) + 1):
        c = np.polyfit(i, tau, deg)
        coeffs, degree = c, deg
        if np.max(np.abs(tau - np.polyval(c, i))) <= tol:
            break
    curve_rms = float(np.sqrt(np.mean((tau - np.polyval(coeffs, i)) ** 2)))

    linear = _longest_linear_run(i, tau, tol)
    k_b, drag, torque_r2 = _linfit(i[linear], tau[linear])
    lin_u = u[linear]
    linear_from, linear_to = int(lin_u.min()), int(lin_u.max())
    sat = None
    above = u[~linear & (u > lin_u.max())]
    if len(above):
        sat = int(above.min())

    resid = tau - (k_b * i + drag)
    resid_rms = float(np.sqrt(np.mean(resid[linear] ** 2)))

    # Assumption 6: torque is speed-independent. Each point regressed torque on speed within its
    # own coast-down, at fixed current -- the well-conditioned form of this test. Report the
    # resulting torque swing across the sampled speed range as a fraction of full scale.
    slopes = np.array([p.torque_speed_slope_nm_per_rev_s for p in points])[linear]
    spans = np.array([p.speed_span_rev_s for p in points])[linear]
    usable = np.isfinite(slopes) & (spans > 0)
    speed_sens = (float(np.mean(np.abs(slopes[usable]) * spans[usable]) / fs)
                  if usable.any() and fs else NAN)

    hyst_pct = _hysteresis_pct_fs(u[up & linear], tau[up & linear],
                                  u[~up & linear], tau[~up & linear], fs)

    # Slip power, from the datasheet formula HEAT(W) = RPM * TORQUE(oz-in) / 1356.
    heat = float(np.max(v * 60 * (tau / OZ_IN_NM) / 1356)) if len(points) else NAN

    failures, notes = [], []
    if not (driver_r2 >= cfg.driver_min_r2):
        failures.append(f"driver R2 {driver_r2:.5f} < {cfg.driver_min_r2} "
                        "(setpoint->current should be near-perfect; check supply and coil)")
    # The curve, not the straight line, is the model that has to hold.
    if curve_rms > tol:
        failures.append(f"curve fit RMS {curve_rms:.4g} N*m exceeds the {tol:.4g} N*m tolerance "
                        "even at degree 3; the brake is not behaving repeatably")
    if degree > 1:
        notes.append(f"response is nonlinear (degree {degree} curve): expected for this brake. "
                     "Use torque_at()/setpoint_for_torque(), not the single gain.")
    if int(linear.sum()) < len(points):
        notes.append(f"single gain valid only over setpoints {linear_from}-{linear_to} "
                     f"({int(linear.sum())}/{len(points)} points); outside it use the curve")
    if heat > cfg.brake_max_heat_w:
        failures.append(f"slip power reached {heat:.1f} W, above the brake's {cfg.brake_max_heat_w} W "
                        "continuous rating; shorten the runs or let it cool")
    if np.isnan(speed_sens):
        failures.append("speed independence not tested (no within-point speed spread)")
    elif speed_sens > cfg.brake_speed_residual_tol:
        failures.append(f"torque varies with speed by {speed_sens:.1%} FS over the sampled range "
                        f"(> {cfg.brake_speed_residual_tol:.0%}); assumption A12 failed")
    if np.isnan(hyst_pct):
        failures.append("hysteresis not tested (no descending leg)")
    elif hyst_pct > cfg.brake_max_hysteresis_pct:
        failures.append(f"remanence hysteresis {hyst_pct:.2f}% FS > {cfg.brake_max_hysteresis_pct}%; "
                        "the zero-current dwell is not resetting the particles")

    return BrakeCalibration(
        current_per_setpoint=a,
        current_offset_raw=b,
        driver_r2=driver_r2,
        curve_coeffs=tuple(float(c) for c in coeffs),
        curve_degree=degree,
        curve_rms_nm=curve_rms,
        k_b_nm_per_count=k_b,
        drag_nm=drag,
        torque_r2=torque_r2,
        residual_rms_nm=resid_rms,
        hysteresis_pct_fs=hyst_pct,
        speed_sensitivity=speed_sens,
        saturation_setpoint_raw=sat,
        linear_from_setpoint_raw=linear_from,
        linear_to_setpoint_raw=linear_to,
        max_heat_w=heat,
        safe_torque_limit_nm=safe_torque_limit_nm(cfg, zero_offset_nm),
        n_points=int(linear.sum()),
        valid=not failures,
        failures=tuple(failures),
        notes=tuple(notes),
        points=tuple(points),
    )


# --------------------------------------------------------------------------- spin-down brake

def baseline_drift(ref: list[SpindownPoint]):
    """Brake-off decay as a function of time, plus its drift rate.

    Returns `(baseline_at, drift_rev_s2_per_s)`. With interleaved brake-off runs the bearing's
    slow wander (warming, settling) is fitted and subtracted per point instead of being averaged
    into a constant that is wrong at both ends of the sweep. With a single baseline, or several
    taken at the same instant, it degrades to that constant.
    """
    t = np.array([s.t_s for s in ref], dtype=float)
    a = np.array([s.slope_rev_s2 for s in ref], dtype=float)
    if len(ref) >= 2 and np.ptp(t) > 0:
        k, c = np.polyfit(t, a, 1)
        return (lambda ts: float(k) * ts + float(c)), float(k)
    mean = float(a.mean())
    return (lambda ts: mean), 0.0


@dataclass(frozen=True)
class WheelComparison:
    """Two wheels of known CAD inertia, compared dynamically against the same brake torques."""
    inertia_a_kg_m2: float
    inertia_b_kg_m2: float
    ratio_cad: float           # J_b / J_a, from CAD
    ratio_measured: float      # J_b / J_a, from the coast-downs
    ratio_sd: float
    disagreement_pct: float    # measured vs CAD
    n_pairs: int               # setpoints present in both wheels' data
    # Provenance. None of this enters the arithmetic -- J cannot be derived from a mass, because
    # distribution is what matters (section 3). It is recorded so the saved result says WHICH
    # wheels were compared, and so a mistyped inertia can be caught before it is blamed on CAD.
    label_a: str = ""
    label_b: str = ""
    mass_a_kg: float = NAN
    mass_b_kg: float = NAN
    shape_factor_a: float = NAN   # J / (m R^2): 0.5 solid disc, 1.0 thin rim
    shape_factor_b: float = NAN
    setpoints: tuple[int, ...] = ()
    ratios: tuple[float, ...] = ()
    valid: bool = False
    failures: tuple[str, ...] = ()
    notes: tuple[str, ...] = ()


def delta_alpha_by_setpoint(spins: list[SpindownPoint]) -> dict[int, float]:
    """Drift-corrected change in deceleration per setpoint: alpha(u) - alpha(0), in rev/s^2.

    Referencing each point to the interleaved baseline AT ITS OWN TIME is what makes the
    friction term cancel, which is what lets two wheels of different mass -- and therefore
    different bearing load and different friction -- be compared at all.

    Each `block` gets its own baseline: a wheel is re-seated between blocks, so its friction can
    step, and one drift line through several blocks would split that step across all of them.
    """
    blocks: dict[int, list[SpindownPoint]] = {}
    for s in spins:
        blocks.setdefault(s.block, []).append(s)
    out: dict[int, list[float]] = {}
    for b, block in blocks.items():
        ref = [s for s in block if s.setpoint_raw == 0]
        if not ref:
            raise ValueError(f"Block {b} has no brake-off (setpoint 0) run; every block needs one.")
        baseline_at, _ = baseline_drift(ref)
        for s in block:
            if s.setpoint_raw != 0:
                out.setdefault(s.setpoint_raw, []).append(baseline_at(s.t_s) - s.slope_rev_s2)
    return {u: float(np.mean(v)) for u, v in out.items()}


def _shape_factor(inertia_kg_m2: float, mass_kg: float, radius_m: float) -> float:
    """J / (m R^2). A real wheel sits between 0.5 (solid disc) and 1.0 (all mass at the rim)."""
    if not (mass_kg and radius_m) or not np.isfinite(mass_kg):
        return NAN
    return inertia_kg_m2 / (mass_kg * radius_m ** 2)


def compare_wheels(spins_a: list[SpindownPoint], spins_b: list[SpindownPoint],
                   inertia_a_kg_m2: float, inertia_b_kg_m2: float,
                   cfg: Config, mass_a_kg: float = NAN, mass_b_kg: float = NAN,
                   radius_a_m: float = NAN, radius_b_m: float = NAN,
                   label_a: str = "", label_b: str = "") -> WheelComparison:
    """Measure J_b/J_a from coast-downs and test it against what CAD claims.

    With the brake torque the same for both wheels, (J + J_fixed) * dAlpha = tau_b(u), so

        J_b / J_a  ~=  dAlpha_a(u) / dAlpha_b(u)

    at every shared setpoint. J_fixed (brake rotor, shaft, encoder) cancels to within its own
    size, which the B1 datasheet puts at 0.02 % of the wheel -- far below what this can resolve,
    so it is ignored rather than fitted (trying to fit it is catastrophic cancellation).

    This does NOT give an absolute inertia, and it cannot: the sensor is not involved, so no
    absolute torque enters. What it tests is whether the CAD models of the two wheels are
    consistent with how the rig actually decelerates.
    """
    da, db = delta_alpha_by_setpoint(spins_a), delta_alpha_by_setpoint(spins_b)
    shared = sorted(set(da) & set(db))
    ratios = [da[u] / db[u] for u in shared if db[u] != 0]
    ratio_cad = inertia_b_kg_m2 / inertia_a_kg_m2

    failures, notes = [], []
    if len(ratios) < 2:
        failures.append(f"only {len(ratios)} shared setpoint(s); need at least 2 to see scatter")
    measured = float(np.mean(ratios)) if ratios else NAN
    sd = float(np.std(ratios, ddof=1)) if len(ratios) > 1 else NAN
    disagree = 100 * abs(measured / ratio_cad - 1) if ratios and ratio_cad else NAN

    if np.isfinite(disagree) and disagree > cfg.wheel_compare_tol_pct:
        failures.append(
            f"measured J ratio {measured:.4f} disagrees with CAD {ratio_cad:.4f} by "
            f"{disagree:.1f}% (> {cfg.wheel_compare_tol_pct}%). One of the two CAD models is "
            "wrong, or the brake did not repeat between the blocks.")
    if np.isfinite(sd) and np.isfinite(measured) and measured and 100 * sd / measured > 5:
        notes.append(f"ratio scatter {100 * sd / measured:.1f}% across setpoints is high; the "
                     "brake may not be repeating -- interleave the blocks more finely.")
    dirs = {s.direction for s in spins_a + spins_b if s.direction}
    if len(dirs) > 1:
        failures.append("the two blocks were not all turned the same way (assumption A5)")

    # Catch a mistyped inertia BEFORE the ratio check blames CAD for it. A wheel cannot carry
    # more inertia than a hoop with all its mass at the rim, so f > 1 is not a shape, it is a
    # typo -- and an order-of-magnitude slip is exactly what this is here to catch.
    f_a = _shape_factor(inertia_a_kg_m2, mass_a_kg, radius_a_m)
    f_b = _shape_factor(inertia_b_kg_m2, mass_b_kg, radius_b_m)
    for name, f, j, m in (("A", f_a, inertia_a_kg_m2, mass_a_kg),
                          ("B", f_b, inertia_b_kg_m2, mass_b_kg)):
        if not np.isfinite(f):
            continue
        if f > 1.2:
            failures.append(
                f"wheel {name}: J/(m R^2) = {f:.2f}, above a thin rim (1.0). {j:.4g} kg*m^2 at "
                f"{m * 1000:.0f} g is not a physical wheel -- check the inertia for a unit or "
                "decimal slip before trusting any disagreement below.")
        elif f < 0.3:
            notes.append(f"wheel {name}: J/(m R^2) = {f:.2f} is unusually hub-heavy "
                         "(solid disc is 0.5); worth double-checking the CAD value.")

    return WheelComparison(
        inertia_a_kg_m2=inertia_a_kg_m2, inertia_b_kg_m2=inertia_b_kg_m2,
        ratio_cad=ratio_cad, ratio_measured=measured, ratio_sd=sd,
        disagreement_pct=disagree, n_pairs=len(ratios),
        setpoints=tuple(shared), ratios=tuple(ratios),
        label_a=label_a, label_b=label_b, mass_a_kg=mass_a_kg, mass_b_kg=mass_b_kg,
        shape_factor_a=f_a, shape_factor_b=f_b,
        valid=not failures, failures=tuple(failures), notes=tuple(notes))


def spindown_to_brake_points(spins: list[SpindownPoint],
                             inertia_kg_m2: float) -> list[BrakeCalPoint]:
    """Turn coast-down slopes into brake torques: tau_b(u) = J * 2pi * (alpha_u - alpha_0).

    Subtracting the brake-off run cancels the unknown bearing friction, which is why this needs
    no torque sensor and no masses. The same subtraction is also the method's limitation: what
    comes out is the brake's torque *above brake-off*, so the residual drag that the static
    method reads as a non-zero intercept is zero here by construction.
    """
    ref = [s for s in spins if s.setpoint_raw == 0]
    if not ref:
        raise ValueError("Spin-down calibration needs at least one brake-off (setpoint 0) run.")
    baseline_at, _ = baseline_drift(ref)
    # The reference's own fast/slow split is subtracted too: bearing drag is itself speed
    # dependent, and without this the test would blame the brake for viscous bearing losses.
    ref_tilt = float(np.mean([s.slope_fast_rev_s2 - s.slope_slow_rev_s2 for s in ref
                              if np.isfinite(s.slope_fast_rev_s2 - s.slope_slow_rev_s2)] or [NAN]))

    out = []
    for s in spins:
        tau = inertia_kg_m2 * 2 * np.pi * (baseline_at(s.t_s) - s.slope_rev_s2)
        tilt = s.slope_fast_rev_s2 - s.slope_slow_rev_s2
        dv = s.speed_span_rev_s / 2
        slope_nm_per_rev_s = (inertia_kg_m2 * 2 * np.pi * (tilt - ref_tilt) / dv
                              if dv > 0 and np.isfinite(tilt) and np.isfinite(ref_tilt) else NAN)
        out.append(BrakeCalPoint(
            setpoint_raw=s.setpoint_raw, current_mean_raw=s.current_mean_raw,
            torque_nm=float(tau), torque_raw_mean=s.torque_raw_mean,
            speed_mean_rev_s=s.speed_mean_rev_s, ascending=s.ascending, t_s=s.t_s,
            torque_speed_slope_nm_per_rev_s=float(slope_nm_per_rev_s),
            speed_span_rev_s=s.speed_span_rev_s))
    return out


@dataclass(frozen=True)
class BrakeCheck:
    """Routine verification: does the brake still produce the torque its calibration says?"""
    setpoints: tuple[int, ...]
    measured_nm: tuple[float, ...]
    expected_nm: tuple[float, ...]
    deviation_pct: tuple[float, ...]
    tol_pct: float
    valid: bool
    failures: tuple[str, ...] = ()


def check_brake(spins: list[SpindownPoint], inertia_kg_m2: float, saved: dict | None,
                cfg: Config) -> BrakeCheck:
    """Compare a few coast-downs with the saved spin-down brake calibration.

    `saved` is the calibration as stored (`brake_spindown_calibration.json`). Expected torque is
    taken through the saved driver model from the SETPOINT, because a setpoint is what an
    experiment commands: a drifting driver is as much a fault as a drifting brake.
    """
    tol = cfg.brake_check_tol_pct
    if saved is None or not saved.get("valid", False):
        why = ("no brake calibration found" if saved is None
               else "the saved brake calibration failed its own checks")
        return BrakeCheck((), (), (), (), tol, False,
                          (f"{why}; run `frictest calibrate-brake --method spindown` on this "
                           "rig first",))
    by: dict[int, list[float]] = {}
    for p in spindown_to_brake_points(spins, inertia_kg_m2):
        if p.setpoint_raw:
            by.setdefault(p.setpoint_raw, []).append(p.torque_nm)
    sps = sorted(by)
    measured = [float(np.mean(by[u])) for u in sps]
    expected = [float(np.polyval(saved["curve_coeffs"],
                                 saved["current_per_setpoint"] * u + saved["current_offset_raw"]))
                for u in sps]
    dev = [100 * (m / e - 1) if e > 0 else NAN for m, e in zip(measured, expected)]
    failures = [f"setpoint {u}: {m * 1e3:.2f} mN*m measured, {e * 1e3:.2f} calibrated "
                f"({d:+.1f}%, tolerance +/-{tol:g}%)"
                for u, m, e, d in zip(sps, measured, expected, dev) if not abs(d) <= tol]
    if not sps:
        failures.append("no braked coast-down was recorded")
    return BrakeCheck(tuple(sps), tuple(measured), tuple(expected), tuple(dev), tol,
                      not failures, tuple(failures))


def compare_brake_methods(static_points: list[BrakeCalPoint],
                          spins: list[SpindownPoint],
                          inertia_used_kg_m2: float,
                          cfg: Config) -> BrakeComparison:
    """Cross-check the two routes, and get J out of the disagreement.

    At each setpoint the sensor reads a torque and the coast-down gives an angular
    deceleration. They are related by one unknown constant:

        tau_static(u) = J * (alpha_u - alpha_0) + tau_offset

    So regressing one on the other gives J -- in units of the sensor's k, since spin-down and
    sensor together only ever fix J/k -- with the intercept absorbing the drag the sensor sees
    but the subtraction removes. The R^2 of that regression is the real cross-validation: it is
    scale-free, so it tests whether the two methods agree on the shape of the curve.

    Each coast-down is referenced to the drift-fitted baseline at its own time, exactly as in
    `spindown_to_brake_points`; a plain mean would put the drift back into the comparison.
    """
    ref = [s for s in spins if s.setpoint_raw == 0]
    if not ref:
        raise ValueError("Comparison needs a brake-off (setpoint 0) spin-down.")
    baseline_at, _ = baseline_drift(ref)

    by_setpoint: dict[int, list[float]] = {}
    for s in spins:
        by_setpoint.setdefault(s.setpoint_raw, []).append(baseline_at(s.t_s) - s.slope_rev_s2)

    x, y = [], []
    for p in static_points:
        if p.setpoint_raw in by_setpoint:
            x.append(2 * np.pi * float(np.mean(by_setpoint[p.setpoint_raw])))
            y.append(p.torque_nm)
    x, y = np.array(x), np.array(y)

    failures, notes = [], []
    if len(x) < 3 or np.ptp(x) == 0:
        return BrakeComparison(len(x), NAN, NAN, inertia_used_kg_m2, NAN, NAN, False,
                               (f"only {len(x)} shared setpoint(s) with a usable spread; "
                                "run both methods over the same sweep",))

    j_implied, offset, shape_r2 = _linfit(x, y)
    ratio = j_implied / inertia_used_kg_m2 if inertia_used_kg_m2 else NAN

    if not (shape_r2 >= cfg.compare_min_shape_r2):
        failures.append(f"the two methods disagree on the curve shape (R2 {shape_r2:.4f} < "
                        f"{cfg.compare_min_shape_r2}); at least one of them is measuring "
                        "something other than brake torque")
    if j_implied <= 0:
        failures.append(f"implied inertia {j_implied:.4g} kg*m^2 is not positive; check that the "
                        "brake-off run really had the brake off")
    if np.isfinite(ratio) and not (1 / cfg.compare_max_inertia_ratio <= ratio
                                   <= cfg.compare_max_inertia_ratio):
        notes.append(f"implied J is {ratio:.2f}x the CAD value. It carries the sensor's k, so "
                     "suspect the torque calibration (or its masses) before the CAD model.")
    notes.append(f"intercept {offset:+.5g} N*m is brake-off drag the sensor sees but the "
                 "spin-down subtracts away -- not the wheel's friction (assumption A1)")

    return BrakeComparison(
        n_shared=len(x), shape_r2=shape_r2, inertia_implied_kg_m2=j_implied,
        inertia_used_kg_m2=inertia_used_kg_m2, inertia_ratio=ratio, offset_nm=offset,
        valid=not failures, failures=tuple(failures), notes=tuple(notes))


# --------------------------------------------------------------------------- derived


def inertia_kg_m2(slope_brake_off_rev_s2: float, slope_brake_on_rev_s2: float,
                  brake_torque_nm: float) -> float:
    """Wheel moment of inertia from a pair of coast-downs: J = d(tau) / d(alpha).

    J*alpha = tau_friction + tau_brake, so subtracting a brake-off run from a brake-on run
    cancels the unknown friction. alpha = 2*pi*slope, since the project's slope is in rev/s^2.
    Both slopes are negative (decelerating); the brake-on run decelerates harder.
    """
    d_alpha = 2 * np.pi * (slope_brake_off_rev_s2 - slope_brake_on_rev_s2)
    if d_alpha == 0:
        return NAN
    return float(brake_torque_nm / d_alpha)


def friction_torque_nm(slope_rev_s2: float, inertia_kg_m2: float) -> float:
    """Friction torque from a coast-down slope, given the wheel inertia. Positive = retarding."""
    return float(-inertia_kg_m2 * 2 * np.pi * slope_rev_s2)
