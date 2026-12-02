import threading

import pytest

from frictest.acquisition import record_trial
from frictest.analysis import analyze
from frictest.config import Config
from frictest.hardware import SimulatedWheel


def test_simulated_trial_end_to_end():
    cfg = Config(stop_hold_s=0.3)
    wheel = SimulatedWheel(coulomb=0.5, viscous=0.0, push_speed=2.0)
    threading.Timer(0.2, wheel.push).start()
    trial = record_trial(wheel, cfg, 1)
    res = analyze(trial, cfg)
    assert abs(res.slope_rev_s2 + 0.5) < 0.1
    assert trial.t[-1] - trial.t[trial.stop_index] >= cfg.post_stop_s
    # The reaction sensor is midscale-offset (~2048 counts at zero torque), like the real board.
    # (the rest window opens at the start of the stop-hold window, so it catches a little creep)
    assert res.torque_rest_mean_raw == pytest.approx(wheel.torque_zero_count, abs=10)
    assert res.torque_spin_mean_raw > res.torque_rest_mean_raw


def test_no_torque_sensor_stores_none(tmp_path):
    import pandas as pd

    from frictest.storage import CsvStore
    cfg = Config(stop_hold_s=0.3)
    wheel = SimulatedWheel(coulomb=0.5, viscous=0.0, push_speed=2.0, has_torque=False)
    threading.Timer(0.2, wheel.push).start()
    trial = record_trial(wheel, cfg, 1)
    assert trial.torque_raw is None
    store = CsvStore(tmp_path)
    store.save_trial(trial)
    assert "torque_raw" not in pd.read_csv(store.dir / "trial_1.csv").columns


def test_record_static_holds_and_reports_no_slip():
    from frictest.acquisition import record_static
    from frictest.calibration import torque_from_mass
    cfg = Config(cal_settle_s=0.1, cal_average_s=0.2)
    wheel = SimulatedWheel(brake_k_b_nm_per_count=7.6e-6, brake_drag_nm=0.002)
    wheel.set_brake(cfg.cal_hold_setpoint_raw)
    tau = torque_from_mass(0.020, cfg)
    wheel.apply_static_load(tau)
    r = record_static(wheel, cfg)
    assert not r.slipped and r.moved_ticks == 0
    assert r.torque_mean_raw == pytest.approx(2048 + tau / 3.45e-5, abs=2)


def test_record_static_flags_a_slipping_wheel():
    from frictest.acquisition import record_static
    cfg = Config(cal_settle_s=0.1, cal_average_s=0.3)
    # Brake far too weak to hold the load: the wheel accelerates away.
    wheel = SimulatedWheel(coulomb=0.0, brake_k_b_nm_per_count=0.0, brake_drag_nm=1e-5)
    wheel.set_brake(1000)
    wheel.apply_static_load(0.02)
    assert record_static(wheel, cfg).slipped


def test_record_brake_window_measures_the_running_torque():
    from frictest.acquisition import record_brake_window
    cfg = Config(stop_hold_s=0.3, brake_min_speed_rev_s=0.3)
    wheel = SimulatedWheel(coulomb=0.3, viscous=0.0, push_speed=3.0,
                           brake_k_b_nm_per_count=7.6e-6, brake_drag_nm=0.002)
    wheel.set_brake(8000)
    threading.Timer(0.2, wheel.push).start()
    r = record_brake_window(wheel, cfg)
    assert r.speed_mean_rev_s >= cfg.brake_min_speed_rev_s
    assert r.current_mean_raw == pytest.approx(2000.0, rel=0.01)
    # Sensor reads bearing drag plus brake torque while slipping.
    expected = wheel.inertia_kg_m2 * 2 * 3.14159265 * 0.3 + wheel.brake_torque_nm
    assert r.torque_mean_raw == pytest.approx(2048 + expected / 3.45e-5, rel=0.05)


def test_record_brake_window_aborts_above_the_safety_limit():
    from frictest.acquisition import AcquisitionError, record_brake_window
    cfg = Config(stop_hold_s=0.3)
    wheel = SimulatedWheel(coulomb=0.3, viscous=0.0, push_speed=3.0,
                           brake_k_b_nm_per_count=7.6e-6, brake_drag_nm=0.002)
    wheel.set_brake(8000)
    threading.Timer(0.2, wheel.push).start()
    with pytest.raises(AcquisitionError, match="safety limit"):
        record_brake_window(wheel, cfg, guard=(1900, 2100))


def test_guard_trips_when_counts_go_down():
    """The real rig's braking drives counts DOWN. The old `abs(raw) > limit` test could not see
    that at all -- on 2026-12-01 readings fell to 1524 with the guard never armed."""
    from frictest.acquisition import AcquisitionError, check_guard
    check_guard(2048, (1000, 3000))
    check_guard(None, (1000, 3000))          # no sensor
    check_guard(10, None)                    # no calibration -> no guard
    with pytest.raises(AcquisitionError, match="safety limit"):
        check_guard(999, (1000, 3000))
    with pytest.raises(AcquisitionError, match="safety limit"):
        check_guard(3001, (1000, 3000))


class _ScriptedWheel:
    """A coast-down with a real push: the hand ramps the speed up, lets go, the brake decays it.

    SimulatedWheel.push() sets the speed instantaneously, so it cannot reproduce the push-phase
    bias at all; this can.
    """
    has_torque = False

    def __init__(self, push_s=0.08, v_lo=0.9, v_peak=1.6, alpha=6.0, idle_s=0.05):
        import time
        self.t0 = time.perf_counter()
        self.push_s, self.v_lo, self.v_peak, self.alpha, self.idle_s = (
            push_s, v_lo, v_peak, alpha, idle_s)

    def _pos(self, t):
        a, p, v0, v1, al = self.idle_s, self.push_s, self.v_lo, self.v_peak, self.alpha
        if t < a:
            return 0.0
        if t < a + p:
            s = t - a
            return v0 * s + (v1 - v0) * s * s / (2 * p)
        x = v0 * p + (v1 - v0) * p / 2
        s = min(t - a - p, v1 / al)
        return x + v1 * s - al * s * s / 2

    def read_sample(self):
        import time
        from frictest.models import Sample
        time.sleep(0.001)
        now = time.perf_counter()
        return Sample(now, int(round(self._pos(now - self.t0) * 8192)) % 2**32, None, 0)


def test_spindown_fit_excludes_the_push():
    """Assumption 13. With the brake on, the push is a large part of the samples in the fit band;
    fitting it made the 16000 setpoint read 0.65x its sensor torque on 2026-12-01."""
    from frictest.acquisition import record_spindown
    cfg = Config(stop_hold_s=0.3)
    r = record_spindown(_ScriptedWheel(alpha=6.0), cfg)
    assert r.slope_rev_s2 == pytest.approx(-6.0, rel=0.05)
    assert 0.0 < r.release_t_s < 0.15
    assert r.trace is not None and len(r.trace.t) == len(r.trace.encoder)


def test_release_index_finds_the_peak_not_a_noise_spike():
    import numpy as np
    from frictest.acquisition import release_index
    v = np.array([1.0, 1.2, 1.4, 1.6, 1.55, 1.5, 1.45, 1.4, 1.35, 1.3])
    # at the peak or one sample after it (the 3-sample mean can only delay it, which is safe)
    assert release_index(v) in (3, 4)
    spiky = v.copy()
    spiky[7] = 1.7          # a single noisy sample above the true peak, after release
    assert release_index(spiky) in (3, 4)
    assert release_index(np.array([1.0])) == 0


def test_record_spindown_recovers_brake_torque_without_the_torque_sensor():
    """The weight-free route, end to end through the real recording path.

    Two coast-downs -- brake off, then brake on -- differ only by the brake, so
    J * 2pi * (slope difference) must return the torque the simulator applied.
    """
    import numpy as np

    from frictest.acquisition import record_spindown

    cfg = Config(stop_hold_s=0.3, brake_min_speed_rev_s=0.3)
    j, k_b = 2.0e-3, 7.6e-6
    wheel = SimulatedWheel(coulomb=0.5, viscous=0.0, push_speed=3.0, has_torque=False,
                           inertia_kg_m2=j, brake_k_b_nm_per_count=k_b)

    def coast(setpoint):
        wheel.set_brake(setpoint)
        threading.Timer(0.2, wheel.push).start()
        return record_spindown(wheel, cfg)

    off = coast(0)
    on = coast(8000)
    expected = wheel.brake_torque_nm        # ground truth while the brake is engaged
    measured = j * 2 * np.pi * (off.slope_rev_s2 - on.slope_rev_s2)
    assert measured == pytest.approx(expected, rel=0.05)
    assert off.r2 > 0.98 and on.r2 > 0.98


# ------------------------------------------------------------------ assumption A5: direction

def test_rotation_direction_is_signed_and_wrap_safe():
    from frictest.acquisition import rotation_direction
    cfg = Config()
    assert rotation_direction([0, 10, 20, 30], cfg) == 1
    assert rotation_direction([30, 20, 10, 0], cfg) == -1
    assert rotation_direction([100, 100, 100], cfg) == 0
    assert rotation_direction([5], cfg) == 0
    # across the uint32 wrap, both ways
    assert rotation_direction([2**32 - 5, 2**32 - 2, 2], cfg) == 1
    assert rotation_direction([2, 2**32 - 2, 2**32 - 5], cfg) == -1


def test_direction_is_recorded_but_changes_no_result():
    """Recording direction must not perturb any fitted number -- it is evidence, not input."""
    import threading
    from frictest.acquisition import record_spindown
    out = {}
    for name, sign in (("fwd", 1.0), ("rev", -1.0)):
        w = SimulatedWheel(coulomb=0.3, viscous=0.0, push_speed=3.0, inertia_kg_m2=6.4e-4)
        cfg = Config(sample_period_s=0.002, max_trial_s=20.0)
        with w:
            threading.Timer(0.1, w.push, args=(3.0 * sign,)).start()
            out[name] = record_spindown(w, cfg)
    assert out["fwd"].direction == 1
    assert out["rev"].direction == -1
    # the simulator is direction-symmetric, so the slopes must match: a difference here would
    # mean direction had leaked into the fit
    assert out["fwd"].slope_rev_s2 == pytest.approx(out["rev"].slope_rev_s2, rel=0.05)
