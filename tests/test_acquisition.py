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
    assert trial.t[-1] - trial.t[trial.stop_index] >= cfg.post_stop_s
    assert res.torque_rest_mean_raw == 0


def test_no_torque_sensor_stores_none(tmp_path):
    import pandas as pd

    from frictest.storage import CsvStore
    cfg = Config(sample_rate_hz=200, stop_hold_s=0.3)
    wheel = SimulatedWheel(coulomb=0.5, viscous=0.0, push_speed=1.0, has_torque=False)
    threading.Timer(0.2, wheel.push).start()
    trial = record_trial(wheel, cfg, 1)
    assert trial.torque_raw is None
    store = CsvStore(tmp_path)
    store.save_trial(trial)
    assert "torque_raw" not in pd.read_csv(store.dir / "trial_1.csv").columns
