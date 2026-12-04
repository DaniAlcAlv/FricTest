"""Wheel friction from a behaviour session's treadmill-board log (brake off, mouse on the wheel).

Reads the raw Harp files a behaviour rig writes (`<session>/behavior/Treadmill.harp/`) and
estimates the wheel's friction torque two ways:

1. SENSOR (primary). The reaction sensor sits between the brake body and ground. The mouse is
   head-fixed and pushes the wheel, not the sensor, so the sensor carries only the drag torques
   generated on the live side of it. With the brake off that is friction, which opposes motion:
   the reading takes one value whenever the wheel turns one way and another when it turns the
   other way. Half the difference is the Coulomb friction the sensor sees; the mid-point is the
   true zero, so no tare or at-rest reading is needed (a mouse standing still loads the wheel, so
   the at-rest reading is not a zero). A slope with speed would be viscous drag.
   Caveat (docs/calibration.md A1): on the test rig the sensor saw only ~64 % of the friction.

2. ENCODER (cross-check). friction = J * 2*pi * deceleration over stretches where the wheel slows
   in a straight line. The mouse is always on the wheel, so a straight decay may still include it
   pushing or braking; these coasts are reported, not trusted.

Usage:
    python mouse-torque/analyze.py data/real-data-from-mice/*/ \
        --inertia 878027_2026-12-02T222719Z=7.3482e-4

Sessions not named in --inertia use the config's wheel A inertia. Results go to
mouse-torque/results/<session>/ (summary.json, speed_bins.csv, coasts.csv, plots).
"""
from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from frictest.config import Config  # noqa: E402  (defaults: J of wheel A, ticks/rev)

# ----------------------------------------------------------------------------- Harp decoding

_HARP_TYPES = {0x01: "u1", 0x02: "u2", 0x04: "u4", 0x08: "u8",
               0x81: "i1", 0x82: "i2", 0x84: "i4", 0x88: "i8", 0x44: "f4"}
_HAS_TIMESTAMP = 0x10


def read_harp(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Decode one Harp register file into (timestamps_s, payload[n, values]).

    Harp binary: [msg type, length, address, port, payload type, (seconds u32, ticks u16 of
    32 us), payload..., checksum]. Every message in a register file has the same layout.
    """
    raw = np.fromfile(path, dtype=np.uint8)
    if raw.size == 0:
        return np.empty(0), np.empty((0, 0))
    length = int(raw[1]) + 2
    ptype = int(raw[4])
    if ptype & _HAS_TIMESTAMP == 0:
        raise ValueError(f"{path.name}: messages carry no timestamp")
    dtype = np.dtype(_HARP_TYPES[ptype & ~_HAS_TIMESTAMP & 0xFF]).newbyteorder("<")
    msgs = raw[: raw.size // length * length].reshape(-1, length)
    seconds = msgs[:, 5:9].copy().view("<u4").ravel().astype(float)
    ticks = msgs[:, 9:11].copy().view("<u2").ravel().astype(float)
    payload = msgs[:, 11:length - 1].copy().view(dtype)
    return seconds + ticks * 32e-6, payload


def load_session(session: Path) -> pd.DataFrame:
    """The packaged SensorData stream (register 35): encoder, torque, brake current per sample."""
    folder = session / "behavior" / "Treadmill.harp"
    t, p = read_harp(folder / "Treadmill_35.bin")
    enc = p[:, 0].astype(np.int64)
    # Unwrap S32 roll-over so the position is continuous.
    step = np.diff(enc)
    step = (step + 2**31) % 2**32 - 2**31
    enc = np.concatenate([[0], np.cumsum(step)])
    return pd.DataFrame({"t": t - t[0], "ticks": enc, "torque": p[:, 1].astype(float),
                         "current": p[:, 2].astype(float)})


def brake_setpoints(session: Path) -> np.ndarray:
    f = session / "behavior" / "Treadmill.harp" / "Treadmill_37.bin"
    return read_harp(f)[1].ravel() if f.exists() and f.stat().st_size else np.empty(0)


# ----------------------------------------------------------------------------- analysis


@dataclass
class Settings:
    ticks_per_rev: int = 8192
    k_nm_per_count: float = 4.73e-5        # test-rig mass calibration; unconfirmed for these rigs
    speed_window_s: float = 0.040          # centred difference for the speed
    moving_rev_s: float = 0.10             # |speed| that counts as turning, for the step
    coast_min_s: float = 1.0               # a straight decay at least this long
    coast_min_r2: float = 0.99
    coast_min_speed_rev_s: float = 0.15
    chunk_min: float = 10.0                # stability: the step in chunks of this length
    min_samples_per_side: int = 2000       # ~8 s at 250 Hz in each direction


@dataclass
class Result:
    session: str
    inertia_kg_m2: float
    duration_min: float
    sample_rate_hz: float
    brake_setpoints_nonzero: int
    coil_current_max: float
    running_sign: int                      # encoder sign of the mouse's running direction
    time_running_pct: float
    time_reverse_pct: float
    sensor_run_counts: float               # median reading while turning the running way
    sensor_reverse_counts: float           # ... and the other way
    sensor_zero_counts: float              # mid-point: the true zero
    sensor_at_rest_counts: float           # for reference only: loaded by the mouse
    coulomb_counts: float                  # half the step: friction seen by the sensor
    coulomb_counts_ci95: tuple[float, float]
    coulomb_chunks_counts: list[float]
    viscous_counts_per_rev_s: float        # slope of the reading with speed, running way
    friction_sensor_mnm: float             # coulomb_counts * k
    n_coasts: int
    coast_decel_median_rev_s2: float
    friction_encoder_median_mnm: float
    implied_k_over_share: float            # encoder torque / sensor counts, per coast (median)
    notes: list[str] = field(default_factory=list)


def speed_rev_s(df: pd.DataFrame, s: Settings) -> np.ndarray:
    dt = np.median(np.diff(df.t))
    h = max(1, int(round(s.speed_window_s / dt / 2)))
    rev = df.ticks.to_numpy() / s.ticks_per_rev
    t = df.t.to_numpy()
    v = np.full(len(rev), np.nan)
    v[h:-h] = (rev[2 * h:] - rev[:-2 * h]) / (t[2 * h:] - t[:-2 * h])
    return v


def rolling_linfit(t: np.ndarray, y: np.ndarray, w: int):
    """Slope and R^2 of y(t) over every window of w samples, via cumulative sums."""
    def csum(a):
        return np.concatenate([[0.0], np.cumsum(a)])
    St, Sy, Stt, Syy, Sty = csum(t), csum(y), csum(t * t), csum(y * y), csum(t * y)
    n = w
    st, sy = St[w:] - St[:-w], Sy[w:] - Sy[:-w]
    stt, syy, sty = Stt[w:] - Stt[:-w], Syy[w:] - Syy[:-w], Sty[w:] - Sty[:-w]
    vt, vy, cty = stt - st * st / n, syy - sy * sy / n, sty - st * sy / n
    with np.errstate(invalid="ignore", divide="ignore"):
        slope = cty / vt
        r2 = cty * cty / (vt * vy)
    return slope, r2


def _level(x: np.ndarray, weight: np.ndarray | None = None, trim: float = 0.10) -> float:
    """Mean of x after dropping the top and bottom `trim` (weighted, for the bootstrap)."""
    if weight is None:
        weight = np.ones(len(x))
    keep = weight > 0
    x, weight = x[keep], weight[keep].astype(float)
    order = np.argsort(x, kind="stable")
    x, weight = x[order], weight[order]
    cw = np.cumsum(weight) / weight.sum()
    m = (cw > trim) & (cw <= 1 - trim)
    if not m.any():
        return float(np.average(x, weights=weight))
    return float(np.average(x[m], weights=weight[m]))


def find_coasts(df, u, s: Settings, dt: float) -> pd.DataFrame:
    """Non-overlapping straight decays in the running direction (u = speed, running way +)."""
    w = int(round(s.coast_min_s / dt))
    t = df.t.to_numpy()
    good = np.nan_to_num(u, nan=-1.0)
    slope, r2 = rolling_linfit(t - t[0], good, w)
    # every sample in the window must be moving the running way
    low = np.concatenate([[0], np.cumsum(good < s.coast_min_speed_rev_s)])
    clear = (low[w:] - low[:-w]) == 0
    ok = clear & (slope < 0) & (r2 >= s.coast_min_r2)
    rows, i = [], 0
    idx = np.flatnonzero(ok)
    tq = df.torque.to_numpy()
    last_end = -1
    for i in idx:
        if i < last_end:
            continue
        rows.append(dict(t_start_s=t[i], decel_rev_s2=-slope[i], r2=r2[i],
                         speed_mean_rev_s=good[i:i + w].mean(),
                         torque_mean_counts=tq[i:i + w].mean()))
        last_end = i + w
    return pd.DataFrame(rows)


def analyze(session: Path, inertia: float, s: Settings, out: Path) -> Result:
    df = load_session(session)
    dt = float(np.median(np.diff(df.t)))
    v = speed_rev_s(df, s)
    moving = np.abs(v) > s.moving_rev_s
    sign = 1 if np.nansum(v[moving] > 0) >= np.nansum(v[moving] < 0) else -1
    u = v * sign                                   # running direction positive
    tq = df.torque.to_numpy()
    notes = []

    sp = brake_setpoints(session)
    if np.any(sp != 0) or df.current.max() > 100:
        notes.append("the brake was driven during this session; friction would include it")

    run, rev = u > s.moving_rev_s, u < -s.moving_rev_s
    rest = np.abs(u) < 0.01
    if rev.sum() < s.min_samples_per_side:
        notes.append(f"only {rev.sum()} samples turning the reverse way; the step is uncertain")
    # A trimmed mean, not a median: the readings are whole counts, so a median only moves in
    # half-count steps and its bootstrap interval collapses to a point.
    r_run, r_rev = _level(tq[run]), _level(tq[rev])
    coulomb = (r_rev - r_run) / 2

    # 95 % interval: bootstrap over 1 s blocks (samples within a block are not independent)
    rng = np.random.default_rng(0)
    block = np.floor(df.t.to_numpy()).astype(int)
    nblk = block.max() + 1
    boots = []
    for _ in range(200):
        weight = np.bincount(rng.integers(0, nblk, nblk), minlength=nblk)[block]
        a, b = weight * run, weight * rev
        if a.sum() and b.sum():
            boots.append((_level(tq, b) - _level(tq, a)) / 2)
    ci = (float(np.percentile(boots, 2.5)), float(np.percentile(boots, 97.5)))

    chunk = np.floor(df.t.to_numpy() / (s.chunk_min * 60)).astype(int)
    chunks = []
    for c in np.unique(chunk):
        m = chunk == c
        if (run & m).sum() > 500 and (rev & m).sum() > 500:
            chunks.append(float((_level(tq[rev & m]) - _level(tq[run & m])) / 2))

    bins = np.array([-1.0, -0.3, -0.1, -0.02, 0.02, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.7, 2.5])
    which = np.digitize(u, bins)
    sb = []
    for j in range(1, len(bins)):
        m = which == j
        if m.sum() >= 200:
            sb.append(dict(speed_lo=bins[j - 1], speed_hi=bins[j], n=int(m.sum()),
                           speed_mean=float(np.nanmean(u[m])),
                           torque_median=float(np.median(tq[m])),
                           torque_q25=float(np.percentile(tq[m], 25)),
                           torque_q75=float(np.percentile(tq[m], 75))))
    sb = pd.DataFrame(sb)
    fwd = sb[sb.speed_lo >= 0.1]
    visc = float(np.polyfit(fwd.speed_mean, fwd.torque_median, 1)[0]) if len(fwd) >= 3 else np.nan
    zero = (r_run + r_rev) / 2

    coasts = find_coasts(df, u, s, dt)
    if len(coasts):
        coasts["friction_encoder_mnm"] = inertia * 2 * np.pi * coasts.decel_rev_s2 * 1e3
        coasts["sensor_counts"] = zero - coasts.torque_mean_counts
        coasts["implied_k_over_share"] = coasts.friction_encoder_mnm * 1e-3 / coasts.sensor_counts
    if len(coasts) < 5:
        notes.append(f"only {len(coasts)} clean coasts of {s.coast_min_s:g} s; the encoder "
                     "cross-check carries little weight")

    res = Result(
        session=session.name, inertia_kg_m2=inertia,
        duration_min=float(df.t.iloc[-1] / 60), sample_rate_hz=1 / dt,
        brake_setpoints_nonzero=int(np.sum(sp != 0)), coil_current_max=float(df.current.max()),
        running_sign=sign, time_running_pct=float(100 * run.mean()),
        time_reverse_pct=float(100 * rev.mean()),
        sensor_run_counts=r_run, sensor_reverse_counts=r_rev, sensor_zero_counts=zero,
        sensor_at_rest_counts=float(np.median(tq[rest])),
        coulomb_counts=coulomb, coulomb_counts_ci95=ci, coulomb_chunks_counts=chunks,
        viscous_counts_per_rev_s=visc,
        friction_sensor_mnm=coulomb * s.k_nm_per_count * 1e3,
        n_coasts=len(coasts),
        coast_decel_median_rev_s2=float(coasts.decel_rev_s2.median()) if len(coasts) else np.nan,
        friction_encoder_median_mnm=float(coasts.friction_encoder_mnm.median()) if len(coasts) else np.nan,
        implied_k_over_share=float(coasts.implied_k_over_share.median()) if len(coasts) else np.nan,
        notes=notes)

    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(asdict(res), indent=2, default=float))
    sb.to_csv(out / "speed_bins.csv", index=False)
    coasts.to_csv(out / "coasts.csv", index=False)
    _plot(res, sb, coasts, s, out)
    return res


def _plot(res: Result, sb: pd.DataFrame, coasts: pd.DataFrame, s: Settings, out: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.5))
    a = ax[0]
    a.errorbar(sb.speed_mean, sb.torque_median,
               yerr=[sb.torque_median - sb.torque_q25, sb.torque_q75 - sb.torque_median],
               fmt="o", capsize=3)
    a.axhline(res.sensor_zero_counts, color="grey", ls="--", label="zero (mid-point)")
    a.axhline(res.sensor_run_counts, color="tab:blue", lw=0.8)
    a.axhline(res.sensor_reverse_counts, color="tab:orange", lw=0.8)
    a.set_xlabel("wheel speed, running direction + (rev/s)")
    a.set_ylabel("torque sensor (counts), median and IQR")
    a.set_title(f"{res.session}: Coulomb step {res.coulomb_counts:.1f} counts "
                f"= {res.friction_sensor_mnm:.2f} mN·m at k={s.k_nm_per_count:.3g}")
    a.legend(loc="best")
    a = ax[1]
    if len(coasts):
        a.hist(coasts.friction_encoder_mnm, bins=20)
    a.axvline(res.friction_sensor_mnm, color="k", ls="--", label="sensor (as seen)")
    a.axvline(res.friction_sensor_mnm / 0.64, color="grey", ls=":", label="sensor / 0.64 (test-rig share)")
    a.set_xlabel("friction from encoder coasts (mN·m)")
    a.set_ylabel("coasts")
    a.set_title(f"{res.n_coasts} straight decays ≥ {s.coast_min_s:g} s, R² ≥ {s.coast_min_r2}")
    a.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out / "friction.png", dpi=120)
    plt.close(fig)


# ----------------------------------------------------------------------------- CLI


def main(argv=None) -> None:
    cfg = Config()
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("sessions", nargs="+", type=Path, help="session folders (containing behavior/)")
    ap.add_argument("--inertia", action="append", default=[], metavar="SESSION=J",
                    help="wheel inertia for a session, kg*m^2 (default: config wheel A, "
                         f"{cfg.wheel_inertia_kg_m2:.4g})")
    ap.add_argument("--k", type=float, default=Settings.k_nm_per_count,
                    help="torque sensor scale, N*m/count (default: test-rig 4.73e-5)")
    ap.add_argument("--ticks-per-rev", type=int, default=cfg.ticks_per_rev)
    ap.add_argument("--out", type=Path, default=Path(__file__).parent / "results")
    a = ap.parse_args(argv)
    J = {k: float(v) for k, v in (x.split("=", 1) for x in a.inertia)}
    s = Settings(ticks_per_rev=a.ticks_per_rev, k_nm_per_count=a.k)

    rows = []
    for sess in a.sessions:
        sess = sess.resolve()
        j = J.get(sess.name, cfg.wheel_inertia_kg_m2)
        r = analyze(sess, j, s, a.out / sess.name)
        rows.append(r)
        lo, hi = r.coulomb_counts_ci95
        print(f"\n{r.session}  (J = {j:.4g} kg*m^2, {r.duration_min:.0f} min, "
              f"running {r.time_running_pct:.0f} %, reverse {r.time_reverse_pct:.1f} %)")
        print(f"  sensor: running {r.sensor_run_counts:.1f}, reverse {r.sensor_reverse_counts:.1f}, "
              f"zero {r.sensor_zero_counts:.1f}, at rest {r.sensor_at_rest_counts:.1f} counts")
        print(f"  Coulomb friction seen by the sensor: {r.coulomb_counts:.1f} counts "
              f"(95 % {lo:.1f}-{hi:.1f}; per {s.chunk_min:g} min: "
              f"{', '.join(f'{c:.1f}' for c in r.coulomb_chunks_counts)})")
        print(f"    = {r.friction_sensor_mnm:.2f} mN*m at k = {s.k_nm_per_count:.3g}; "
              f"{r.friction_sensor_mnm / 0.64:.2f} mN*m if the sensor sees 64 % of it (test rig)")
        print(f"  viscous: {r.viscous_counts_per_rev_s:+.2f} counts per rev/s (flat = pure Coulomb)")
        print(f"  encoder coasts: {r.n_coasts}; median {r.friction_encoder_median_mnm:.2f} mN*m; "
              f"implied k/share {r.implied_k_over_share:.3g} (k alone would be {s.k_nm_per_count:.3g}, "
              f"k/0.64 = {s.k_nm_per_count / 0.64:.3g})")
        for n in r.notes:
            print(f"  note: {n}")
    pd.DataFrame([asdict(r) for r in rows]).to_csv(a.out / "summary.csv", index=False)
    print(f"\nResults in {a.out}")


if __name__ == "__main__":
    main()
