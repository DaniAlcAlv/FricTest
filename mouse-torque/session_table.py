"""One row per behaviour session: friction from the torque sensor, plus quality, context and running.

Used by friction_table.ipynb. Friction method as in analyze.py: with the brake off the sensor reads
one level while the wheel turns the running way and another while it turns back; the mid-point is
the zero and zero - run is the friction the sensor sees.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from analyze import Settings, brake_setpoints, load_session, speed_rev_s

CHUNK_MIN = 10.0          # friction per chunk of this length, for its spread
N_BOOT = 200              # bootstrap resamples (1 s blocks)
TRIM = 0.10               # trimmed-mean fraction at each end


# ----------------------------------------------------------------------------- metadata

def _json(path: Path) -> dict:
    try:
        return json.loads(path.read_text())
    except Exception:
        return {}


def metadata(sess: Path) -> dict:
    """Subject, timing, behaviour and hardware fields from the session's aind-data-schema files."""
    acq = _json(sess / "acquisition_vrforaging.json")
    ins = _json(sess / "instrument_vrforaging.json")
    sd = acq.get("subject_details") or {}
    epochs = acq.get("stimulus_epochs") or [{}]
    wheel = next((c for c in ins.get("components", []) if c.get("object_type") == "Wheel"), {})
    return {
        "instrument_id": acq.get("instrument_id"),
        "subject_id": acq.get("subject_id"),
        "start_time": acq.get("acquisition_start_time"),
        "end_time": acq.get("acquisition_end_time"),
        "curriculum_status": epochs[0].get("curriculum_status"),
        "reward_ml": _float(sd.get("reward_consumed_total")),
        "animal_weight_g": _float(sd.get("animal_weight_prior")),
        "wheel_radius_cm": _float(wheel.get("radius")),
        "ticks_per_rev": wheel.get("pulse_per_revolution"),
        "brake_model": (wheel.get("magnetic_brake") or {}).get("model"),
        "sensor_model": (wheel.get("torque_sensor") or {}).get("model"),
    }


def _float(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


# ----------------------------------------------------------------------------- sensor levels

def _trimmed_mean_from_hist(values: np.ndarray, counts: np.ndarray, trim: float = TRIM) -> float:
    """Trimmed mean of integer readings given as a histogram (exact, fractional at the cuts)."""
    total = counts.sum()
    if total <= 0:
        return np.nan
    lo, hi = trim * total, (1 - trim) * total
    cum = np.concatenate([[0.0], np.cumsum(counts)])
    kept = np.clip(np.minimum(cum[1:], hi) - np.maximum(cum[:-1], lo), 0, None)
    return float((kept * values).sum() / kept.sum())


def _block_hists(tq: np.ndarray, mask: np.ndarray, block: np.ndarray, nblk: int, vmin: int, nval: int):
    """Counts of each integer reading, per 1 s block, for the samples in `mask`."""
    idx = block[mask] * nval + (tq[mask].astype(int) - vmin)
    return np.bincount(idx, minlength=nblk * nval).reshape(nblk, nval).astype(float)


# ----------------------------------------------------------------------------- one session

def session_row(sess: Path, k_nm_per_count: float, s: Settings | None = None) -> dict:
    s = s or Settings()
    meta = metadata(sess)
    if meta["ticks_per_rev"]:
        s = Settings(**{**s.__dict__, "ticks_per_rev": int(meta["ticks_per_rev"])})
    row = {"session": sess.name, **meta}
    notes = []

    df = load_session(sess)
    t = df.t.to_numpy()
    tq = df.torque.to_numpy()
    v = speed_rev_s(df, s)
    moving = np.abs(v) > s.moving_rev_s
    sign = 1 if np.nansum(v[moving] > 0) >= np.nansum(v[moving] < 0) else -1
    u = v * sign                                       # running direction positive
    run, rev = u > s.moving_rev_s, u < -s.moving_rev_s
    rest = np.abs(u) < 0.01

    # Levels and their bootstrap, from per-second histograms of the whole-count readings.
    block = np.floor(t).astype(int)
    nblk = int(block.max()) + 1
    vmin, vmax = int(tq.min()), int(tq.max())
    values = np.arange(vmin, vmax + 1, dtype=float)
    Hrun = _block_hists(tq, run, block, nblk, vmin, len(values))
    Hrev = _block_hists(tq, rev, block, nblk, vmin, len(values))
    r_run = _trimmed_mean_from_hist(values, Hrun.sum(0))
    r_rev = _trimmed_mean_from_hist(values, Hrev.sum(0))
    zero = (r_run + r_rev) / 2
    friction = zero - r_run
    rng = np.random.default_rng(0)
    boots = []
    for _ in range(N_BOOT):
        w = np.bincount(rng.integers(0, nblk, nblk), minlength=nblk).astype(float)
        a, b = w @ Hrun, w @ Hrev
        if a.sum() and b.sum():
            boots.append((_trimmed_mean_from_hist(values, b) - _trimmed_mean_from_hist(values, a)) / 2)
    ci = np.percentile(boots, [2.5, 97.5]) if boots else (np.nan, np.nan)

    # Stability: friction per chunk.
    chunk = (block // int(CHUNK_MIN * 60))
    per_chunk = []
    for c in np.unique(chunk):
        m = chunk == c
        a, b = Hrun[np.unique(block[m])].sum(0), Hrev[np.unique(block[m])].sum(0)
        if a.sum() > 500 and b.sum() > 500:
            per_chunk.append((_trimmed_mean_from_hist(values, b) - _trimmed_mean_from_hist(values, a)) / 2)

    # Viscous: slope of the running-way reading against speed.
    edges = np.array([0.1, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.7, 2.5])
    which = np.digitize(u, edges)
    pts = [(np.nanmean(u[which == j]), np.median(tq[which == j]))
           for j in range(1, len(edges)) if np.sum(which == j) >= 200]
    visc = float(np.polyfit(*zip(*pts), 1)[0]) if len(pts) >= 3 else np.nan

    # Running behaviour.
    r_m = (meta["wheel_radius_cm"] or np.nan) / 100
    step = np.abs(np.diff(df.ticks.to_numpy()))
    revs = step.sum() / s.ticks_per_rev
    spd = np.abs(v[moving])

    # Flags.
    if rev.sum() < s.min_samples_per_side:
        notes.append(f"only {int(rev.sum())} reverse samples")
    if np.any(brake_setpoints(sess) != 0) or df.current.max() > 100:
        notes.append("brake driven")
    if len(per_chunk) >= 2 and np.ptp(per_chunk) > 0.1 * friction:
        notes.append("friction drifted > 10 % across chunks")
    if meta["sensor_model"] and meta["sensor_model"] != "RTS-10":
        notes.append("different torque sensor: test-rig k does not apply")

    row.update({
        "torque_zero": round(zero, 1),
        "torque_run": round(r_run, 1),
        "coil_current_max": float(df.current.max()),
        f"friction_mNm_at_k{k_nm_per_count:.3g}": round(friction * k_nm_per_count * 1e3, 3),
        "friction_counts": round(friction, 2),
        "friction_ci95_counts": f"{ci[0]:.2f}-{ci[1]:.2f}",
        "friction_chunk_range_counts": round(float(np.ptp(per_chunk)), 2) if per_chunk else None,
        "viscous_counts_per_rev_s": round(visc, 2),
        "rest_minus_zero_counts": round(float(np.median(tq[rest])) - zero, 1),
        "reverse_pct": round(100 * rev.mean(), 2),
        "running_pct": round(100 * run.mean(), 1),
        "speed_median_rev_s": round(float(np.median(spd)), 2) if spd.size else None,
        "speed_p95_rev_s": round(float(np.percentile(spd, 95)), 2) if spd.size else None,
        "distance_m": round(revs * 2 * np.pi * r_m, 1) if np.isfinite(r_m) else None,
        "running_sign": sign,
        "duration_min": round(t[-1] / 60, 1),
        "note": "; ".join(notes) or None,
    })
    return row
