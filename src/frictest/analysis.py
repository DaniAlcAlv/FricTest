"""Pure functions: raw trial -> velocity -> decay slope. No I/O."""
import numpy as np
import pandas as pd

from .config import Config
from .models import Trial, TrialResult, tick_delta

NAN = float("nan")


def velocity(trial: Trial, cfg: Config) -> tuple[np.ndarray, np.ndarray]:
    """Return (t, v) in s and rev/s: wrap-safe, speed averaged over smooth_window_s."""
    pos_rev = np.concatenate([[0], np.cumsum(tick_delta(trial.encoder[:-1], trial.encoder[1:]))]) / cfg.ticks_per_rev
    n = max(1, round(cfg.smooth_window_s * cfg.sample_rate_hz))
    lo = np.clip(np.arange(len(pos_rev)) - n, 0, None)
    dt = trial.t - trial.t[lo]
    v = np.abs(pos_rev - pos_rev[lo]) / np.where(dt > 0, dt, np.inf)   # 0 where dt == 0
    return trial.t, v


def analyze(trial: Trial, cfg: Config) -> TrialResult:
    t, v = velocity(trial, cfg)
    peak = int(np.argmax(v))
    mask = v[peak:] >= cfg.fit_min_rev_s
    if mask.sum() < 3:
        raise ValueError(f"Trial {trial.index}: too few decay samples above fit_min_rev_s.")
    tf, vf = t[peak:][mask], v[peak:][mask]
    slope = np.polyfit(tf, vf, 1)[0]
    r2 = np.corrcoef(tf, vf)[0, 1] ** 2 if np.ptp(vf) > 0 else NAN   # R^2 of a linear fit
    tq = trial.torque_raw
    return TrialResult(
        index=trial.index,
        slope_rev_s2=float(slope),
        r2_linear=float(r2),
        peak_velocity_rev_s=float(v[peak]),
        duration_s=float(t[-1]),
        torque_mean_raw=NAN if tq is None else float(tq.mean()),
        torque_std_raw=NAN if tq is None else float(tq.std()),
    )


def summarize(results: list[TrialResult]) -> dict[str, float]:
    df = pd.DataFrame([r.__dict__ for r in results])
    slope, torque = df["slope_rev_s2"], df["torque_mean_raw"]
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
        "torque_mean_raw": float(torque.mean()),
        "torque_drift_per_trial": trend(torque),
    }
