import numpy as np

from frictest.analysis import analyze, summarize
from frictest.config import Config
from frictest.models import Trial


def make_trial(coulomb=0.2, v0=3.0, rate=100.0, wrap=False):
    cfg = Config()
    t = np.arange(0, v0 / coulomb, 1 / rate)
    v = v0 - coulomb * t
    pos = np.concatenate([[0], np.cumsum(v[:-1] / rate)]) * cfg.ticks_per_rev
    start = 2**32 - 500 if wrap else 0
    enc = ((np.round(pos) + start) % 2**32).astype(np.uint32)
    return Trial(1, t, enc, np.full(len(t), 0, dtype=np.int16), len(t) - 1), cfg


def test_recovers_linear_slope():
    trial, cfg = make_trial(coulomb=0.2)
    assert abs(analyze(trial, cfg).slope_rev_s2 + 0.2) < 0.01


def test_encoder_wraparound():
    trial, cfg = make_trial(coulomb=0.2, wrap=True)
    assert abs(analyze(trial, cfg).slope_rev_s2 + 0.2) < 0.01


def test_summary_stats():
    trial, cfg = make_trial()
    r = analyze(trial, cfg)
    s = summarize([r, r])
    assert s["n_trials"] == 2 and s["slope_std_rev_s2"] == 0


def test_trial_without_torque():
    trial, cfg = make_trial()
    trial.torque_raw = None
    r = analyze(trial, cfg)
    assert np.isnan(r.torque_spin_mean_raw) and np.isnan(r.torque_rest_mean_raw)
    assert np.isnan(summarize([r])["torque_spin_mean_raw"])
