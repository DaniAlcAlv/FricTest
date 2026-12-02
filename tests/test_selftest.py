"""The weight-free hardware self-test: it must pass a good rig and fail a bad one."""
import pytest

from dataclasses import replace
from pathlib import Path

from frictest import selftest
from frictest.config import Config
from frictest.hardware import SimulatedWheel
from frictest.selftest import FAIL, PASS, SKIP, WARN

CFG = Config(check_spin_s=0.4, sample_period_s=0.002)


def _spin(wheel):
    """Stand in for the operator's hand during the encoder check."""
    import threading

    def prompt(_msg):
        threading.Timer(0.05, wheel.push, args=(2.0,)).start()
        threading.Timer(CFG.check_spin_s / 2, wheel.push, args=(-2.0,)).start()
    return prompt


def _by_name(checks):
    return {c.name: c for c in checks}


def test_good_rig_passes_everything():
    wheel = SimulatedWheel(torque_noise_counts=1.5, brake_k_b_nm_per_count=7.6e-6,
                           brake_drag_nm=0.002)
    checks = selftest.run_checks(wheel, CFG, prompt=_spin(wheel))
    assert all(c.status in (PASS, SKIP) for c in checks), [str(c) for c in checks]
    assert selftest.print_checks(checks) is True


def test_the_brake_is_always_tested():
    wheel = SimulatedWheel(torque_noise_counts=1.5)
    checks = _by_name(selftest.run_checks(wheel, CFG, prompt=_spin(wheel)))
    assert {"Brake responds", "Brake releases", "Setpoint clamp"} <= set(checks)
    assert "Brake drive" not in checks             # no "skipped" entry any more


def test_a_backend_that_cannot_drive_the_brake_fails_instead_of_skipping():
    wheel = SimulatedWheel(torque_noise_counts=1.5, allow_brake=False)
    checks = _by_name(selftest.run_checks(wheel, CFG, prompt=_spin(wheel)))
    assert checks["Brake drive"].status == FAIL


def test_pre_stressed_mount_is_caught():
    """A zero outside the assembly window means built-in torque, which biases everything."""
    wheel = SimulatedWheel(torque_noise_counts=1.5, torque_zero_count=2300.0)
    warn = _by_name(selftest.run_checks(wheel, CFG, prompt=_spin(wheel)))
    assert warn["Torque zero"].status == WARN       # inside 1500-2500, outside 2000-2096

    wheel = SimulatedWheel(torque_noise_counts=1.5, torque_zero_count=2800.0)
    bad = _by_name(selftest.run_checks(wheel, CFG, prompt=_spin(wheel)))
    assert bad["Torque zero"].status == FAIL        # outside the safe range entirely
    assert selftest.print_checks(list(bad.values())) is False


def test_dead_sensor_is_caught_by_its_silence():
    # A live strain-gauge bridge is never perfectly still; an unplugged one is.
    wheel = SimulatedWheel(torque_noise_counts=0.0)
    checks = _by_name(selftest.run_checks(wheel, CFG, prompt=_spin(wheel)))
    assert checks["Torque noise"].status == FAIL


def test_missing_torque_sensor_is_reported_as_fatal_for_calibration():
    wheel = SimulatedWheel(has_torque=False)
    checks = _by_name(selftest.run_checks(wheel, CFG, prompt=_spin(wheel)))
    assert checks["Torque sensor"].status == SKIP
    assert "impossible" in checks["Torque sensor"].detail


def test_still_wheel_fails_the_encoder_check():
    wheel = SimulatedWheel(torque_noise_counts=1.5)
    checks = _by_name(selftest.run_checks(wheel, CFG,
                                          prompt=lambda _msg: None))   # nobody spins it
    assert checks["Encoder"].status == FAIL


def test_unclamped_setpoint_is_caught():
    """Guards the real clamp: a backend that passes the setpoint straight through must fail."""
    wheel = SimulatedWheel(torque_noise_counts=1.5, brake_k_b_nm_per_count=7.6e-6,
                           max_setpoint_raw=10**9)
    checks = _by_name(selftest.run_checks(wheel, CFG, prompt=_spin(wheel)))
    assert checks["Setpoint clamp"].status == FAIL


def test_brake_left_on_is_caught():
    wheel = SimulatedWheel(torque_noise_counts=1.5, brake_k_b_nm_per_count=7.6e-6)
    wheel.set_brake(8000)
    checks = _by_name(selftest.run_checks(wheel, CFG, prompt=_spin(wheel)))
    assert checks["Brake at rest"].status == FAIL


# ------------------------------------------------------------ assembly zero gate


class _FakeSensor:
    def __init__(self, zero, has_torque=True):
        self._zero, self.has_torque = zero, has_torque

    def read_sample(self):
        from frictest.models import Sample
        return Sample(0.0, 0, self._zero, 0)


def test_gate_torque_zero_passes_a_mildly_prestressed_mount():
    # 2340 counts is what the real rig reads: outside the assembly window, inside the gate.
    cfg = replace(Config(), sample_period_s=0.0)
    zero = selftest.gate_torque_zero(_FakeSensor(2340), cfg, seconds=0.01)
    assert zero == pytest.approx(2340)


def test_gate_torque_zero_rejects_a_badly_prestressed_mount():
    cfg = replace(Config(), sample_period_s=0.0)
    with pytest.raises(selftest.AssemblyError, match="Reassemble the wheel"):
        selftest.gate_torque_zero(_FakeSensor(2600), cfg, seconds=0.01)


def test_gate_torque_zero_is_skipped_without_a_torque_sensor():
    cfg = replace(Config(), sample_period_s=0.0)
    assert selftest.gate_torque_zero(_FakeSensor(9999, has_torque=False), cfg, 0.01) is None


def test_gate_limit_is_symmetric():
    cfg = replace(Config(), sample_period_s=0.0)
    lim = cfg.torque_zero_max_deviation_raw
    for sign in (+1, -1):
        selftest.gate_torque_zero(_FakeSensor(cfg.torque_zero_count + sign * lim), cfg, 0.01)
        with pytest.raises(selftest.AssemblyError):
            selftest.gate_torque_zero(_FakeSensor(cfg.torque_zero_count + sign * (lim + 1)),
                                      cfg, 0.01)


# ------------------------------------------- simulated runs must never touch real calibrations

def test_simulate_nests_output_under_sim():
    from frictest.cli import _output_dir

    class A:
        out, simulate = "data", True
    assert _output_dir(A()) == str(Path("data") / "sim")

    class B:
        out, simulate = "data", False
    assert _output_dir(B()) == "data"

    # an explicit --out is still nested: the flag chooses the root, not the escape hatch
    class C:
        out, simulate = "/tmp/scratch", True
    assert _output_dir(C()).endswith(str(Path("sim")))

    # a command with no --simulate flag at all must not crash
    class D:
        out = "data"
    assert _output_dir(D()) == "data"
