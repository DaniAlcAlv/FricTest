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
class Characterization:
    """Routine verdict on one wheel system: its friction in N*m and whether to trust it."""
    label: str
    inertia_kg_m2: float
    n_trials: int
    friction_nm: tuple[float, ...]       # per trial
    friction_mean_nm: float
    friction_sd_nm: float
    friction_cv_pct: float
    trend_pct: float                     # change across the run, % of the mean
    min_r2: float
    directions: tuple[int, ...]
    expected_range_nm: tuple[float, float] | None
    valid: bool
    failures: tuple[str, ...] = ()
    notes: tuple[str, ...] = ()


def characterize(results: list[TrialResult], inertia_kg_m2: float, cfg: Config, label: str = "",
                 expected_range_nm: tuple[float, float] | None = None) -> Characterization:
    """Friction torque per trial, tau = J * 2pi * |slope|, and the checks that make it usable.

    Fails only on what makes the number wrong: a decay that is not straight (friction is not
    constant, or the wheel was touched), trials that disagree, or friction outside the band
    expected for this wheel type. Drift and mixed push directions are reported, not failed.
    """
    if not results:
        raise ValueError("No trials to characterize.")
    slopes = np.array([abs(r.slope_rev_s2) for r in results])
    tau = inertia_kg_m2 * 2 * np.pi * slopes
    mean = float(tau.mean())
    sd = float(tau.std(ddof=1)) if len(tau) > 1 else NAN
    cv = abs(sd / mean) * 100 if mean else NAN
    trend = (float(np.polyfit(np.arange(len(tau)), tau, 1)[0]) * (len(tau) - 1) / mean * 100
             if len(tau) > 2 and mean else NAN)
    r2s = [r.r2_linear for r in results]
    min_r2 = float(np.nanmin(r2s))
    directions = tuple(r.direction for r in results)

    failures, notes = [], []
    curved = [r.index for r in results if not (r.r2_linear >= cfg.characterize_min_r2)]
    if curved:
        failures.append(f"trial(s) {curved} not a straight decay (R2 < {cfg.characterize_min_r2}): "
                        "friction is not constant, or the wheel was touched while coasting")
    if len(tau) < 3:
        failures.append(f"only {len(tau)} trial(s); repeatability needs at least 3")
    elif not (cv <= cfg.characterize_max_cv_pct):
        failures.append(f"trials disagree: CV {cv:.1f}% > {cfg.characterize_max_cv_pct}% "
                        "(something is rubbing intermittently, or the pushes were inconsistent)")
    if expected_range_nm is not None:
        lo, hi = expected_range_nm
        if not lo <= mean <= hi:
            failures.append(f"friction {mean * 1e3:.3f} mN*m outside the expected "
                            f"{lo * 1e3:.3f}-{hi * 1e3:.3f} mN*m for this wheel type")
    else:
        notes.append("no expected friction band set (--expect-mnm), so this says the "
                     "measurement is sound, not that the wheel is like the others")
    if abs(trend) > cfg.characterize_warn_trend_pct:
        notes.append(f"friction {'rose' if trend > 0 else 'fell'} {abs(trend):.1f}% across the run; "
                     "if that repeats, the bearing is still settling or warming")
    if len({d for d in directions if d}) > 1:
        notes.append("pushes went both ways; push the same way every time (assumption A5)")
    return Characterization(
        label=label, inertia_kg_m2=inertia_kg_m2, n_trials=len(tau),
        friction_nm=tuple(float(x) for x in tau), friction_mean_nm=mean, friction_sd_nm=sd,
        friction_cv_pct=cv, trend_pct=trend, min_r2=min_r2, directions=directions,
        expected_range_nm=expected_range_nm, valid=not failures,
        failures=tuple(failures), notes=tuple(notes))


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
