"""Pure functions: raw trial -> velocity -> decay slope. No I/O."""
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
