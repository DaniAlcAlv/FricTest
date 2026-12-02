"""CLI-level calibration behaviour, driven end to end through the simulator.

Each test here reproduces a specific failure from the 2026-12-01 battery on the real rig.
"""
import json

import matplotlib
import pytest

matplotlib.use("Agg")      # the calibration saves its plot; no display in a test run

from frictest import calibration
from frictest.cli import _brake_guard, _load_torque_cal, run_torque_calibration
from frictest.config import Config
from frictest.hardware import SimulatedWheel
from frictest.storage import CsvStore

FAST = dict(cal_settle_s=0.05, cal_average_s=0.1)


def _wheel():
    # Holding capacity: 0.002 + 7.6e-6 * 5000 = 0.040 N*m (~52 g) at setpoint 20000, and
    # 0.002 + 7.6e-6 * 6000 = 0.048 N*m (~62 g) at the default hold of 24000 (R 78.8 mm)
    return SimulatedWheel(brake_k_b_nm_per_count=7.6e-6, brake_drag_nm=0.002)


def _run(tmp_path, cfg, prompt_for):
    wheel = _wheel()
    store = CsvStore(tmp_path)
    with wheel:
        cal = run_torque_calibration(cfg, wheel, store, prompt_for(wheel), show_plot=False,
                                     zero_raw=2048.0)
    return cal


def test_a_mass_resting_on_the_floor_is_caught_and_retaken(tmp_path):
    """The 50 g point that slipped while settling and was fitted at the zero reading (R2 0.31)."""
    cfg = Config(cal_masses_kg=(0.005, 0.010, 0.020), **FAST)
    calls = {"n": 0}

    def prompt_for(wheel):
        def prompt(m):
            calls["n"] += 1
            # The first time the 20 g mass is hung on the way down, it is on the floor.
            on_floor = m == 0.020 and calls["n"] == 6
            wheel.apply_static_load(0.0 if on_floor else calibration.torque_from_mass(m, cfg))
        return prompt

    cal = _run(tmp_path, cfg, prompt_for)
    assert calls["n"] == 10          # 9 points + 1 retake
    assert cal.valid, cal.failures   # the retake replaced the bad reading
    assert cal.r2 > 0.999


def test_a_floor_reading_without_a_retake_is_discarded_not_fitted(tmp_path):
    cfg = Config(cal_masses_kg=(0.005, 0.010, 0.020), cal_retakes=0, **FAST)

    def prompt_for(wheel):
        def prompt(m):
            wheel.apply_static_load(0.0 if m == 0.020 else calibration.torque_from_mass(m, cfg))
        return prompt

    cal = _run(tmp_path, cfg, prompt_for)
    assert any("discarded" in f for f in cal.failures)
    # ...but the fit itself is clean, because the bad points never entered it
    assert cal.r2 > 0.999
    assert cal.k_nm_per_count == pytest.approx(3.45e-5, rel=0.01)


def test_a_mass_the_brake_cannot_hold_stops_the_climb(tmp_path):
    """50 g at a hold of 38.0 mN*m slipped every time. Heavier masses would only slip harder."""
    cfg = Config(cal_masses_kg=(0.005, 0.010, 0.020, 0.060, 0.070), cal_hold_setpoint_raw=20000,
                 **FAST)
    hung = []

    def prompt_for(wheel):
        def prompt(m):
            hung.append(m)
            wheel.apply_static_load(calibration.torque_from_mass(m, cfg))
        return prompt

    cal = _run(tmp_path, cfg, prompt_for)
    assert 0.070 not in hung                       # never tried once 60 g slipped
    assert hung.count(0.060) == 1                  # a slip is not retaken
    assert cal.r2 > 0.999                          # the held points still calibrate


def test_the_prestress_ceiling_stops_the_climb_but_keeps_the_points(tmp_path):
    """Hitting the derated ceiling used to SystemExit and throw every point away."""
    cfg = Config(cal_masses_kg=(0.005, 0.010, 0.020, 0.035), **FAST)
    hung = []

    def prompt_for(wheel):
        def prompt(m):
            hung.append(m)
            wheel.apply_static_load(calibration.torque_from_mass(m, cfg))
        return prompt

    wheel = _wheel()
    store = CsvStore(tmp_path)
    with wheel:
        # ~31 mN*m of pre-stress at the simulator's scale: the ceiling drops to ~33 g
        cal = run_torque_calibration(cfg, wheel, store, prompt_for(wheel), show_plot=False,
                                     zero_raw=2948.0)
    assert 0.035 not in hung
    assert cal.r2 > 0.999 and (store.dir / "torque_calibration.json").exists()


def test_the_interlock_aborts_the_sweep_and_resets_the_latch():
    from frictest.acquisition import AcquisitionError
    from frictest.cli import _check_interlock

    class Board:
        cleared = False

        def __init__(self, tripped):
            self._t = tripped

        def torque_limit_tripped(self):
            return self._t

        def clear_torque_limit(self):
            self.cleared = True

    _check_interlock(Board(False))
    _check_interlock(object())                    # a backend without the register: no-op
    board = Board(True)
    with pytest.raises(AcquisitionError, match="interlock fired"):
        _check_interlock(board)
    assert board.cleared


def test_guard_is_centred_on_the_true_zero_not_r0():
    """Pre-stress counts with its sign: the band does not move with the fitted r0."""
    cfg = Config()
    a = _brake_guard(cfg, {"k_nm_per_count": -4.33e-5, "offset_count": 2367.5})
    b = _brake_guard(cfg, {"k_nm_per_count": -4.33e-5, "offset_count": 2000.0})
    assert a == b
    half = cfg.torque_full_scale_nm * cfg.brake_safety_fraction_fs / 4.33e-5
    assert a == pytest.approx((2048 - half, 2048 + half))
    assert _brake_guard(cfg, None) is None


def test_an_invalid_torque_calibration_is_not_used(tmp_path, capsys):
    (tmp_path / "torque_calibration.json").write_text(json.dumps(
        {"k_nm_per_count": -3.06e-5, "offset_count": 2558.3, "valid": False,
         "failures": ["R2 0.30683 < 0.999"]}))
    assert _load_torque_cal(tmp_path) is None
    assert "R2 0.30683" in capsys.readouterr().out
    (tmp_path / "torque_calibration.json").write_text(json.dumps(
        {"k_nm_per_count": -4.33e-5, "offset_count": 2367.5, "valid": True, "failures": []}))
    assert _load_torque_cal(tmp_path)["k_nm_per_count"] == -4.33e-5


def test_a_near_miss_calibration_arms_the_guard_but_measures_nothing(tmp_path):
    """The 2nd 2026-12-01 run: R2 0.996, failed on 1.9% nonlinearity. Good enough for a +/-70%
    band, not for converting counts; a floor-landed R2 0.31 fit is good for neither."""
    cfg = Config()
    near = {"k_nm_per_count": -4.30e-5, "offset_count": 2384.2, "valid": False, "r2": 0.99589,
            "failures": ["nonlinearity 1.88% FS > 1.0%"]}
    (tmp_path / "torque_calibration.json").write_text(json.dumps(near))
    assert _load_torque_cal(tmp_path) is None
    assert _load_torque_cal(tmp_path, cfg, for_guard=True)["r2"] == pytest.approx(0.99589)
    (tmp_path / "torque_calibration.json").write_text(json.dumps({**near, "r2": 0.30683}))
    assert _load_torque_cal(tmp_path, cfg, for_guard=True) is None


def test_nonlinearity_failure_names_the_load_that_is_off():
    """A '35 g' far outside the mass tolerance is named as the grams it acts like, not reported
    as sensor curvature."""
    cfg = Config()
    k, r0 = -4.7e-5, 2370.0
    pts = []
    for m, asc in [(0, 1), (0.005, 1), (0.010, 1), (0.020, 1), (0.035, 1), (0, 1),
                   (0.035, 0), (0.020, 0), (0.010, 0), (0.005, 0), (0, 0)]:
        actual = 0.042 if m == 0.035 else m          # 20% off: no tolerance explains that
        raw = r0 + calibration.torque_from_mass(actual, cfg) / k
        pts.append(calibration.TorqueCalPoint(m, calibration.torque_from_mass(m, cfg), raw, 1.0,
                                              bool(asc), 0.0))
    cal = calibration.fit_torque_calibration(pts, cfg)
    msg = next(f for f in cal.failures if "nonlinearity" in f)
    assert "35 g point behaves like 42.0 g" in msg


def test_the_second_2026_12_01_calibration_is_accepted():
    """R2 0.996, 1.88% FS: inside what 5% masses explain, so it passes and says how good k is."""
    cfg = Config()
    rows = [(0.0, 2369.05, 1), (0.005, 2295.33, 1), (0.010, 2210.94, 1), (0.020, 2055.65, 1),
            (0.035, 1737.45, 1), (0.0, 2370.52, 1), (0.035, 1744.64, 0), (0.020, 2039.64, 0),
            (0.010, 2215.84, 0), (0.005, 2295.89, 0), (0.0, 2374.77, 0)]
    pts = [calibration.TorqueCalPoint(m, calibration.torque_from_mass(m, cfg), raw, 1.0,
                                      bool(a), 0.0) for m, raw, a in rows]
    cal = calibration.fit_torque_calibration(pts, cfg)
    assert cal.valid, cal.failures
    assert cal.nonlinearity_pct_fs == pytest.approx(1.88, abs=0.01)
    assert cal.nonlinearity_limit_pct_fs == pytest.approx(2.02, abs=0.01)
    assert any("+/-5%" in n for n in cal.notes)
    # ...and tightening the tolerance (weighed masses) would fail the same data
    tight = calibration.fit_torque_calibration(pts, Config(cal_mass_tolerance_frac=0.03))
    assert not tight.valid
