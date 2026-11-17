import threading

from frictest.acquisition import record_trial
from frictest.analysis import analyze
from frictest.config import Config
from frictest.hardware import SimulatedWheel


def test_simulated_trial_end_to_end():
    cfg = Config(sample_rate_hz=200, stop_hold_s=0.3)
    wheel = SimulatedWheel(coulomb=0.5, viscous=0.0, push_speed=1.0)
    threading.Timer(0.2, wheel.push).start()
    trial = record_trial(wheel, cfg, 1)
    res = analyze(trial, cfg)
    assert abs(res.slope_rev_s2 + 0.5) < 0.1
