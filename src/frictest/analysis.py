"""Pure functions: raw trial -> velocity -> decay slope. No I/O."""
import numpy as np
import pandas as pd

from .config import Config
from .models import Trial, TrialResult


def velocity(trial: Trial, cfg: Config) -> tuple[np.ndarray, np.ndarray]:
    """Return (t, v) in s and rev/s: wrap-safe, speed averaged over smooth_window_s."""
    enc = trial.encoder.astype(np.int64)
    steps = (np.diff(enc) + 2**31) % 2**32 - 2**31
    pos_rev = np.concatenate([[0], np.cumsum(steps)]) / cfg.ticks_per_rev
    n = max(1, int(round(cfg.smooth_window_s * cfg.sample_rate_hz)))
    idx = np.arange(len(pos_rev))
    lo = np.clip(idx - n, 0, None)
    dt = trial.t[idx] - trial.t[lo]
    safe = np.where(dt > 0, dt, 1.0)
    v = np.where(dt > 0, np.abs(pos_rev[idx] - pos_rev[lo]) / safe, 0.0)
    return trial.t, v


def analyze(trial: Trial, cfg: Config) -> TrialResult:
    t, v = velocity(trial, cfg)
    peak_i = int(np.argmax(v))
    t_d, v_d = t[peak_i:], v[peak_i:]
    mask = v_d >= cfg.fit_min_rev_s
    if mask.sum() < 3:
        raise ValueError(f"Trial {trial.index}: too few decay samples above fit_min_rev_s.")
    tf, vf = t_d[mask], v_d[mask]

    slope, intercept = np.polyfit(tf, vf, 1)
    resid = vf - (slope * tf + intercept)
    ss_tot = np.sum((vf - vf.mean()) ** 2)
    r2 = 1 - np.sum(resid**2) / ss_tot if ss_tot > 0 else float("nan")

    return TrialResult(
        index=trial.index,
        slope_rev_s2=float(slope),
        r2_linear=float(r2),
        peak_velocity_rev_s=float(v[peak_i]),
        duration_s=float(t[-1]),
        torque_mean_raw=float("nan") if trial.torque_raw is None else float(trial.torque_raw.mean()),
        torque_std_raw=float("nan") if trial.torque_raw is None else float(trial.torque_raw.std()),
    )


def summarize(results: list[TrialResult]) -> dict[str, float]:
    df = pd.DataFrame([r.__dict__ for r in results])
    s = df["slope_rev_s2"]
    multi = len(df) > 1
    has_torque = bool(df["torque_mean_raw"].notna().all())
    nan = float("nan")
    return {
        "n_trials": len(df),
        "slope_mean_rev_s2": float(s.mean()),
        "slope_std_rev_s2": float(s.std(ddof=1)) if multi else nan,
        "slope_cv_pct": float(abs(s.std(ddof=1) / s.mean()) * 100) if multi else nan,
        "slope_trend_per_trial": float(np.polyfit(df["index"], s, 1)[0]) if multi else nan,
        "torque_mean_raw": float(df["torque_mean_raw"].mean()),
        "torque_drift_per_trial": float(np.polyfit(df["index"], df["torque_mean_raw"], 1)[0]) if multi and has_torque else nan,
    }
