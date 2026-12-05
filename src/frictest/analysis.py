"""Pure functions: raw trial -> velocity -> decay slope. No I/O."""
from dataclasses import dataclass

import numpy as np
import pandas as pd

from .config import Config
from .acquisition import rotation_direction
from .models import Trial, TrialResult, tick_delta

NAN = float("nan")


def velocity(trial: Trial, cfg: Config) -> tuple[np.ndarray, np.ndarray]:
    """Return (t, v) in s and rev/s: wrap-safe, speed averaged over smooth_window_s."""
    pos_rev = np.concatenate([[0], np.cumsum(tick_delta(trial.encoder[:-1], trial.encoder[1:]))]) / cfg.ticks_per_rev
    lo = np.searchsorted(trial.t, trial.t - cfg.smooth_window_s)   # sample ~smooth_window_s earlier
    dt = trial.t - trial.t[lo]
    v = np.abs(pos_rev - pos_rev[lo]) / np.where(dt > 0, dt, np.inf)   # 0 where dt == 0
    return trial.t, v


def _mean_std(x: np.ndarray | None) -> tuple[float, float]:
    return (NAN, NAN) if x is None or len(x) == 0 else (float(x.mean()), float(x.std()))


def analyze(trial: Trial, cfg: Config) -> TrialResult:
    t, v = velocity(trial, cfg)
    stop = trial.stop_index
    peak = int(np.argmax(v[:stop + 1]))
    seg_t, seg_v = t[peak:stop + 1], v[peak:stop + 1]
    mask = seg_v >= cfg.fit_min_rev_s
    if mask.sum() < 3:
        raise ValueError(f"Trial {trial.index}: too few decay samples above fit_min_rev_s.")
    tf, vf = seg_t[mask], seg_v[mask]
    slope = np.polyfit(tf, vf, 1)[0]
    r2 = np.corrcoef(tf, vf)[0, 1] ** 2 if np.ptp(vf) > 0 else NAN   # R^2 of a linear fit
    tq = trial.torque_raw
    spin_m, spin_s = _mean_std(None if tq is None else tq[:stop])
    rest_m, rest_s = _mean_std(None if tq is None else tq[stop:])
    brake_m, brake_s = _mean_std(trial.brake_current_raw)
    return TrialResult(
        index=trial.index,
        slope_rev_s2=float(slope),
        r2_linear=float(r2),
        peak_velocity_rev_s=float(v[peak]),
        duration_s=float(t[stop]),
        torque_spin_mean_raw=spin_m,
        torque_spin_std_raw=spin_s,
        torque_rest_mean_raw=rest_m,
        torque_rest_std_raw=rest_s,
        brake_current_mean_raw=brake_m,
        brake_current_std_raw=brake_s,
        direction=rotation_direction(trial.encoder, cfg),
    )


@dataclass(frozen=True)
class PushRecord:
    """One push of the characterization sequence, as recorded."""
    setpoint_raw: int
    t_s: float                       # since the sequence started
    slope_rev_s2: float              # decay slope over the fit band, negative
    r2: float
    speed_mean_rev_s: float
    current_mean_raw: float
    direction: int
    torque_rest_raw: float = NAN     # still wheel just before the push, same brake state
    torque_coast_raw: float = NAN    # mean while coasting through the fit band
    torque_rest_sd_raw: float = NAN
    rest_moved_ticks: int = 0        # peak-to-peak encoder ticks during the (last) rest reading
    rest_tries: int = 1
    torque_tail_raw: float = NAN     # stopped wheel at the end of the push: the fallback zero
    torque_tail_sd_raw: float = NAN


@dataclass(frozen=True)
class PushTorque:
    """One push, in N*m by both routes."""
    index: int
    setpoint_raw: int
    t_s: float
    slope_rev_s2: float
    r2: float
    current_mean_raw: float
    direction: int
    zero_raw: float                  # the sensor zero used: rest reading, or the tail if it disagreed
    zero_source: str                 # "rest" or "tail"
    rest_minus_tail_counts: float    # how far the two zeros disagreed (NaN without a tail)
    delta_counts: float              # coasting minus the zero (NaN without a sensor)
    encoder_nm: float                # J * 2pi * |slope|: everything retarding the wheel
    sensor_nm: float                 # k * |delta|: what crosses the sensor
    encoder_brake_nm: float          # encoder_nm minus the brake-off value at t; NaN when off
    sensor_brake_nm: float           # same for the sensor


@dataclass(frozen=True)
class LevelSummary:
    """All pushes at one setpoint."""
    setpoint_raw: int
    n: int
    current_mean_raw: float
    encoder_mean_nm: float
    encoder_sd_nm: float
    encoder_cv_pct: float
    sensor_mean_nm: float
    sensor_sd_nm: float
    encoder_brake_mean_nm: float     # NaN for brake-off
    encoder_brake_cv_pct: float
    sensor_brake_mean_nm: float
    # Sensor over encoder: of the total for brake-off (the friction share the sensor sees, A1),
    # of the brake-only torque for a braked level.
    sensor_over_encoder: float
    min_r2: float


@dataclass(frozen=True)
class Characterization:
    """One wheel: friction and brake torques in N*m from the encoder and the sensor, plus a verdict."""
    label: str
    inertia_kg_m2: float
    k_nm_per_count: float            # the sensor scale used (nominal, from the datasheet)
    n_pushes: int
    friction_nm: tuple[float, ...]   # encoder, per brake-off push
    friction_mean_nm: float
    friction_sd_nm: float
    friction_cv_pct: float
    trend_pct: float                 # brake-off change across the sequence, % of the mean
    min_r2: float
    directions: tuple[int, ...]
    expected_range_nm: tuple[float, float] | None
    levels: tuple[LevelSummary, ...]
    pushes: tuple[PushTorque, ...]
    valid: bool
    failures: tuple[str, ...] = ()
    notes: tuple[str, ...] = ()


def _cv_pct(x: np.ndarray) -> tuple[float, float, float]:
    """(mean, sd, CV %), NaN where undefined."""
    x = x[np.isfinite(x)]
    if not len(x):
        return NAN, NAN, NAN
    mean = float(x.mean())
    sd = float(x.std(ddof=1)) if len(x) > 1 else NAN
    return mean, sd, (abs(sd / mean) * 100 if mean else NAN)


def _over_time(t: np.ndarray, y: np.ndarray):
    """Brake-off value as a function of time: a line through the brake-off pushes.

    The brake-off runs are spread through the sequence, so the bearing's slow drift is
    subtracted at each braked push's own time instead of as one average (finding F7).
    """
    ok = np.isfinite(y)
    t, y = t[ok], y[ok]
    if not len(y):
        return lambda ts: NAN
    if len(y) >= 2 and np.ptp(t) > 0:
        k, c = np.polyfit(t, y, 1)
        return lambda ts: float(k * ts + c)
    m = float(y.mean())
    return lambda ts: m


def _zero(r: PushRecord, cfg: Config) -> tuple[float, str]:
    """The sensor zero for one push: the rest reading, unless the stopped tail contradicts it.

    The rest reading is quieter, but a wheel moving or held before the beep loads the sensor
    through the brake and shifts it towards the coast level (12-04 runs, first push after each
    level change). The tail, the wheel at rest after its own stop, is never touched by the
    operator, so a rest reading taken on a moving wheel or one off the tail is replaced by it.
    """
    rest, tail = r.torque_rest_raw, r.torque_tail_raw
    if not np.isfinite(tail):
        return rest, "rest"
    if (np.isfinite(rest) and r.rest_moved_ticks <= cfg.characterize_rest_max_move_ticks
            and abs(rest - tail) <= cfg.characterize_zero_tol_raw):
        return rest, "rest"
    return tail, "tail"


def characterize(records: list[PushRecord], inertia_kg_m2: float, k_nm_per_count: float,
                 cfg: Config, label: str = "",
                 expected_range_nm: tuple[float, float] | None = None) -> Characterization:
    """Every push in N*m by two routes, summarised per setpoint, with the checks that matter.

    - Encoder: tau = J * 2pi * |slope|, everything that retards the wheel.
    - Sensor: tau = k * |coasting - zero|, with each push's own rest reading as its zero, or
      the stopped wheel after the push where the rest reading disagrees with it (see _zero).

    For a braked push both are also given brake-only, minus the brake-off value at that moment.
    Fails only on what makes the encoder numbers wrong: a decay that is not straight, pushes at
    one level that disagree, or friction outside the band expected for this wheel type. The
    sensor never fails it: on the test rig it sees only part of the friction (assumption A1).
    """
    if not records:
        raise ValueError("No pushes to characterize.")
    scale = inertia_kg_m2 * 2 * np.pi
    t = np.array([r.t_s for r in records], dtype=float)
    enc = scale * np.abs(np.array([r.slope_rev_s2 for r in records], dtype=float))
    zeros = [_zero(r, cfg) for r in records]
    delta = np.array([r.torque_coast_raw - z for r, (z, _) in zip(records, zeros)], dtype=float)
    sen = k_nm_per_count * np.abs(delta)
    off = np.array([r.setpoint_raw == 0 for r in records])
    enc_off_at = _over_time(t[off], enc[off])
    sen_off_at = _over_time(t[off], sen[off])

    pushes = []
    for i, r in enumerate(records):
        braked = r.setpoint_raw != 0
        pushes.append(PushTorque(
            index=i + 1, setpoint_raw=r.setpoint_raw, t_s=r.t_s, slope_rev_s2=r.slope_rev_s2,
            r2=r.r2, current_mean_raw=r.current_mean_raw, direction=r.direction,
            zero_raw=float(zeros[i][0]), zero_source=zeros[i][1],
            rest_minus_tail_counts=float(r.torque_rest_raw - r.torque_tail_raw),
            delta_counts=float(delta[i]), encoder_nm=float(enc[i]), sensor_nm=float(sen[i]),
            encoder_brake_nm=float(enc[i] - enc_off_at(t[i])) if braked else NAN,
            sensor_brake_nm=float(sen[i] - sen_off_at(t[i])) if braked else NAN))

    levels = []
    for u in sorted({p.setpoint_raw for p in pushes}):
        ps = [p for p in pushes if p.setpoint_raw == u]
        e_mean, e_sd, e_cv = _cv_pct(np.array([p.encoder_nm for p in ps]))
        s_mean, s_sd, _ = _cv_pct(np.array([p.sensor_nm for p in ps]))
        eb_mean, _, eb_cv = _cv_pct(np.array([p.encoder_brake_nm for p in ps]))
        sb_mean = _cv_pct(np.array([p.sensor_brake_nm for p in ps]))[0]
        num, den = (s_mean, e_mean) if u == 0 else (sb_mean, eb_mean)
        ratio = num / den if den and np.isfinite(den) else NAN
        levels.append(LevelSummary(
            setpoint_raw=u, n=len(ps),
            current_mean_raw=float(np.mean([p.current_mean_raw for p in ps])),
            encoder_mean_nm=e_mean, encoder_sd_nm=e_sd, encoder_cv_pct=e_cv,
            sensor_mean_nm=s_mean, sensor_sd_nm=s_sd,
            encoder_brake_mean_nm=eb_mean, encoder_brake_cv_pct=eb_cv,
            sensor_brake_mean_nm=sb_mean, sensor_over_encoder=float(ratio),
            min_r2=float(np.nanmin([p.r2 for p in ps]))))

    friction = enc[off]
    mean, sd, cv = _cv_pct(friction)
    t_off = t[off]
    trend = (float(np.polyfit(t_off, friction, 1)[0]) * float(np.ptp(t_off)) / mean * 100
             if len(friction) > 2 and np.ptp(t_off) > 0 and mean else NAN)
    directions = tuple(r.direction for r in records)

    failures, notes = [], []
    curved = [p.index for p in pushes if not (p.r2 >= cfg.characterize_min_r2)]
    if curved:
        failures.append(f"push(es) {curved} not a straight decay (R2 < {cfg.characterize_min_r2}): "
                        "the torque is not constant, or the wheel was touched while coasting")
    if len(friction) < 3:
        failures.append(f"only {len(friction)} brake-off push(es); repeatability needs at least 3")
    elif not (cv <= cfg.characterize_max_cv_pct):
        failures.append(f"brake-off pushes disagree: CV {cv:.1f}% > {cfg.characterize_max_cv_pct}% "
                        "(something is rubbing intermittently, or the pushes were inconsistent)")
    for lv in levels:
        if lv.setpoint_raw and lv.n >= 2 and not (lv.encoder_brake_cv_pct
                                                  <= cfg.characterize_brake_max_cv_pct):
            failures.append(f"setpoint {lv.setpoint_raw}: brake torque CV "
                            f"{lv.encoder_brake_cv_pct:.1f}% > {cfg.characterize_brake_max_cv_pct}% "
                            "(the brake is not repeating; try --condition)")
    if expected_range_nm is not None:
        lo, hi = expected_range_nm
        if not lo <= mean <= hi:
            failures.append(f"friction {mean * 1e3:.3f} mN*m outside the expected "
                            f"{lo * 1e3:.3f}-{hi * 1e3:.3f} mN*m for this wheel type")
    else:
        notes.append("no expected friction band set (--expect-mnm), so this says the "
                     "measurement is sound, not that the wheel is like the others")
    if abs(trend) > cfg.characterize_warn_trend_pct:
        notes.append(f"brake-off friction {'rose' if trend > 0 else 'fell'} {abs(trend):.1f}% "
                     "across the sequence; if that repeats, the bearing is settling or warming, "
                     "or the brake leaves drag after high current (F9)")
    tail_zero = [p for p in pushes if p.zero_source == "tail"]
    if tail_zero:
        off_by = ", ".join(f"{p.index} ({p.rest_minus_tail_counts:+.0f})" for p in tail_zero)
        notes.append(f"sensor zero taken from the stopped wheel after the push for push(es) "
                     f"{off_by} counts: the rest reading before it disagreed, so the wheel was "
                     "moving or touched before the beep. Keep hands off until the beep")
    if len({d for d in directions if d}) > 1:
        notes.append("pushes went both ways; push the same way every time (assumption A5)")
    if not np.isfinite(delta).any():
        notes.append("no torque sensor: torques from the encoder only")
    return Characterization(
        label=label, inertia_kg_m2=inertia_kg_m2, k_nm_per_count=k_nm_per_count,
        n_pushes=len(pushes), friction_nm=tuple(float(x) for x in friction),
        friction_mean_nm=mean, friction_sd_nm=sd, friction_cv_pct=cv, trend_pct=trend,
        min_r2=float(np.nanmin([p.r2 for p in pushes])), directions=directions,
        expected_range_nm=expected_range_nm, levels=tuple(levels), pushes=tuple(pushes),
        valid=not failures, failures=tuple(failures), notes=tuple(notes))


def summarize(results: list[TrialResult]) -> dict[str, float]:
    df = pd.DataFrame([r.__dict__ for r in results])
    slope = df["slope_rev_s2"]
    multi = len(df) > 1

    def trend(y):
        return float(np.polyfit(df["index"], y, 1)[0]) if multi and y.notna().all() else NAN

    sd = float(slope.std(ddof=1)) if multi else NAN
    return {
        "n_trials": len(df),
        "slope_mean_rev_s2": float(slope.mean()),
        "slope_std_rev_s2": sd,
        "slope_cv_pct": abs(sd / slope.mean()) * 100,
        "slope_trend_per_trial": trend(slope),
        "torque_spin_mean_raw": float(df["torque_spin_mean_raw"].mean()),
        "torque_spin_std_raw": float(df["torque_spin_std_raw"].mean()),
        "torque_rest_mean_raw": float(df["torque_rest_mean_raw"].mean()),
        "torque_rest_std_raw": float(df["torque_rest_std_raw"].mean()),
        "torque_rest_drift_per_trial": trend(df["torque_rest_mean_raw"]),
        "brake_current_mean_raw": float(df["brake_current_mean_raw"].mean()),
        "brake_current_std_raw": float(df["brake_current_std_raw"].mean()),
    }
