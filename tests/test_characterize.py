"""The routine per-wheel check: friction in N*m and a verdict that fails only on what matters."""
import math
import threading
from types import SimpleNamespace

import matplotlib
import pytest

from frictest.analysis import characterize
from frictest.config import Config
from frictest.models import TrialResult

matplotlib.use("Agg")

J = 1412.65 * 4.5359237e-7      # the CAD wheel


def _res(slopes, r2=0.995, directions=None):
    directions = directions or [1] * len(slopes)
    return [TrialResult(i + 1, -s, r2 if not isinstance(r2, list) else r2[i], 1.5, 3.0,
                        math.nan, math.nan, math.nan, math.nan, 2.6, 1.2, d)
            for i, (s, d) in enumerate(zip(slopes, directions))]


def test_the_2026_12_01_run_passes_at_1p64_mNm():
    slopes = [0.3914, 0.4119, 0.4057, 0.4110, 0.4207]          # the 2nd battery's run
    ch = characterize(_res(slopes), J, Config())
    assert ch.valid, ch.failures
    assert ch.friction_mean_nm * 1e3 == pytest.approx(1.643, abs=0.002)
    assert ch.friction_cv_pct == pytest.approx(2.6, abs=0.1)
    # its 5.7% drift is reported, not failed: with 5 trials that is mostly noise
    assert any("rose" in n for n in ch.notes)


def test_a_curved_decay_fails():
    ch = characterize(_res([0.40] * 5, r2=[0.995, 0.995, 0.95, 0.995, 0.995]), J, Config())
    assert not ch.valid and any("[3]" in f for f in ch.failures)


def test_inconsistent_trials_fail():
    ch = characterize(_res([0.40, 0.44, 0.36, 0.42, 0.38]), J, Config())
    assert not ch.valid and any("CV" in f for f in ch.failures)


def test_too_few_trials_fail():
    assert not characterize(_res([0.40, 0.41]), J, Config()).valid


def test_the_expected_band_catches_a_dragging_wheel():
    band = (1.4e-3, 1.9e-3)
    assert characterize(_res([0.40] * 5), J, Config(), expected_range_nm=band).valid
    dragging = characterize(_res([0.60] * 5), J, Config(), expected_range_nm=band)
    assert not dragging.valid and any("outside the expected" in f for f in dragging.failures)
    # without a band it still passes, but says what it has not checked
    assert any("no expected friction band" in n
               for n in characterize(_res([0.60] * 5), J, Config()).notes)


def test_mixed_directions_are_noted_not_failed():
    ch = characterize(_res([0.40] * 5, directions=[1, 1, -1, 1, 1]), J, Config())
    assert ch.valid and any("both ways" in n for n in ch.notes)


K_B = 7.6e-6              # simulated brake: N*m per coil-current count
DRAG = 0.002              # its residual drag at zero current, which the wheel feels as friction
FRICTION = J * 2 * math.pi * 2.0 + DRAG
SIM_CAL = {"valid": True, "curve_coeffs": [K_B, 0.0],
           "current_per_setpoint": 0.25, "current_offset_raw": 0.0}


def _characterize(tmp_path, check_brake=False, saved_cal=None):
    import json

    from frictest import cli
    from frictest.hardware import SimulatedWheel
    from frictest.storage import CsvStore

    if saved_cal is not None:
        (tmp_path / "brake_spindown_calibration.json").write_text(json.dumps(saved_cal))
    cfg = Config(stop_hold_s=0.3, post_stop_s=0.3, brake_cooldown_s=0.1, brake_settle_s=0.05,
                 output_dir=str(tmp_path))
    wheel = SimulatedWheel(coulomb=2.0, viscous=0.0, push_speed=2.0, inertia_kg_m2=J,
                           torque_noise_counts=1.0, brake_k_b_nm_per_count=K_B,
                           brake_drag_nm=DRAG)
    a = SimpleNamespace(trials=3, inertia=J, label="w", expect_mnm=None, check_brake=check_brake)
    store = CsvStore(tmp_path)
    with wheel:
        ok = cli.run_characterization(cfg, wheel, store, a, show_plot=False,
                                      on_ready=lambda: threading.Timer(0.2, wheel.push).start())
    return ok, json.loads((store.dir / "characterization.json").read_text())


def test_check_brake_passes_a_brake_that_matches_its_calibration(tmp_path):
    ok, out = _characterize(tmp_path, check_brake=True, saved_cal=SIM_CAL)
    assert ok, out.get("brake_check")
    chk = out["brake_check"]
    assert list(chk["setpoints"]) == [8000, 16000]
    assert all(abs(d) < 5 for d in chk["deviation_pct"])


def test_check_brake_fails_without_a_calibration_and_asks_for_no_pushes(tmp_path):
    ok, out = _characterize(tmp_path, check_brake=True, saved_cal=None)
    assert not ok
    assert "calibrate-brake --method spindown" in out["brake_check"]["failures"][0]
    # the wheel's friction is still there, and passes on its own
    assert out["friction_mean_nm"] == pytest.approx(FRICTION, rel=0.05)
    assert out["failures"] == []


def test_an_aborted_brake_check_keeps_the_friction_result(tmp_path, monkeypatch):
    from frictest import cli
    from frictest.acquisition import AcquisitionError

    def boom(*_a, **_k):
        raise AcquisitionError("Torque reading 900 left the safety limit band")
    monkeypatch.setattr(cli, "run_brake_check", boom)
    ok, out = _characterize(tmp_path, check_brake=True)
    assert not ok
    assert out["friction_mean_nm"] == pytest.approx(FRICTION, rel=0.05)
    assert out["brake_check"] is None and "safety limit" in out["brake_error"]


def _spins(k_b_true, setpoints=(0, 8000, 16000, 0, 8000, 0)):
    from frictest.calibration import SpindownPoint
    out = []
    for n, u in enumerate(setpoints):
        tau = k_b_true * 0.25 * u
        slope = -0.4 - tau / (J * 2 * math.pi)
        out.append(SpindownPoint(u, 0.25 * u, slope, 0.999, t_s=10.0 * n))
    return out


def test_check_brake_catches_a_brake_that_has_drifted():
    from frictest.calibration import check_brake
    weak = check_brake(_spins(K_B * 0.85), J, SIM_CAL, Config())    # 15 % below calibration
    assert not weak.valid
    assert all(d == pytest.approx(-15, abs=0.1) for d in weak.deviation_pct)
    assert check_brake(_spins(K_B * 0.95), J, SIM_CAL, Config()).valid   # inside +/-10 %


def test_check_brake_refuses_a_calibration_that_failed_its_own_checks():
    from frictest.calibration import check_brake
    chk = check_brake(_spins(K_B), J, {**SIM_CAL, "valid": False}, Config())
    assert not chk.valid and "failed its own checks" in chk.failures[0]


def test_a_health_failure_is_recorded_not_just_printed(tmp_path, monkeypatch):
    from frictest import selftest
    monkeypatch.setattr(selftest, "check_brake_off",
                        lambda *_: selftest.Check("Brake at rest", selftest.FAIL, "driven"))
    ok, out = _characterize(tmp_path)
    assert not ok and out["valid"] is False
    assert any("Brake at rest" in f for f in out["failures"])


def test_end_to_end_through_the_recording_path(tmp_path):
    import json

    from frictest.cli import run_characterization
    from frictest.hardware import SimulatedWheel
    from frictest.storage import CsvStore

    cfg = Config(stop_hold_s=0.3, post_stop_s=0.3)
    wheel = SimulatedWheel(coulomb=2.0, viscous=0.0, push_speed=2.0, inertia_kg_m2=J,
                           torque_noise_counts=1.0)
    a = SimpleNamespace(trials=3, inertia=J, label="wheel 7", expect_mnm=None, check_brake=False)
    store = CsvStore(tmp_path)
    with wheel:
        ok = run_characterization(cfg, wheel, store, a, show_plot=False,
                                  on_ready=lambda: threading.Timer(0.2, wheel.push).start())
    assert ok
    out = json.loads((store.dir / "characterization.json").read_text())
    assert out["label"] == "wheel 7" and out["valid"] is True
    # tau = J * 2pi * 2.0 rev/s^2
    assert out["friction_mean_nm"] == pytest.approx(J * 2 * math.pi * 2.0, rel=0.1)
    assert {c["name"] for c in out["health"]} >= {"Board identity", "Brake at rest"}
