import numpy as np
import pytest

from frictest import calibration
from frictest.calibration import (
    BrakeCalPoint,
    TorqueCalPoint,
    fit_brake_calibration,
    fit_torque_calibration,
    friction_torque_nm,
    inertia_kg_m2,
    max_safe_mass_kg,
    torque_from_mass,
)
from frictest.config import Config
from frictest.hardware import SimulatedWheel
from frictest.hardware.harp_treadmill import BrakeNotAllowedError


# --------------------------------------------------------------------- known torque


def test_torque_from_mass_uses_radius_not_wheel_mass():
    cfg = Config(load_radius_m=0.0788)
    # 20 g at 78.8 mm
    assert torque_from_mass(0.020, cfg) == pytest.approx(0.020 * 9.80665 * 0.0788)
    # Scaling the radius scales the torque; the wheel's own mass never enters.
    assert torque_from_mass(0.020, Config(load_radius_m=0.1576)) == pytest.approx(
        2 * torque_from_mass(0.020, cfg))


def test_max_safe_mass_matches_the_documented_limit():
    cfg = Config(torque_full_scale_nm=0.0706, load_radius_m=0.0788, torque_safety_fraction_fs=1.0)
    assert max_safe_mass_kg(cfg) == pytest.approx(0.091, abs=0.002)   # ~91 g, docs section 7


# --------------------------------------------------------------------- torque sensor fit


def _synthetic_points(cfg, k=3.45e-5, r0=2048.0, masses=(0.005, 0.010, 0.020, 0.035, 0.050),
                      curvature=0.0, hysteresis_counts=0.0, drift=0.0):
    """Build sweep points from a known k and r0, optionally with planted defects."""
    points = []
    seq = [(0.0, True)] + [(m, True) for m in masses] + [(0.0, True)] \
        + [(m, False) for m in reversed(masses)] + [(0.0, False)]
    for n, (m, up) in enumerate(seq):
        tau = torque_from_mass(m, cfg)
        raw = r0 + tau / k
        raw += curvature * (tau / k) ** 2                 # quadratic bend
        raw += 0.0 if up else hysteresis_counts           # down-leg offset
        raw += drift * n                                  # monotonic zero drift
        points.append(TorqueCalPoint(m, tau, raw, 0.5, up, t_s=float(n)))
    return points


def test_recovers_sensitivity_and_midscale_offset():
    cfg = Config()
    cal = fit_torque_calibration(_synthetic_points(cfg), cfg)
    assert cal.k_nm_per_count == pytest.approx(3.45e-5, rel=1e-6)
    # The real sensor reads ~2048 at zero, not 0: the offset must be fitted, not assumed.
    assert cal.offset_count == pytest.approx(2048.0, abs=0.1)
    assert cal.valid, cal.failures
    assert cal.r2 > 0.9999


def test_to_nm_round_trips():
    cfg = Config()
    cal = fit_torque_calibration(_synthetic_points(cfg), cfg)
    assert cal.to_nm(2048.0) == pytest.approx(0.0, abs=1e-9)
    assert float(cal.to_nm(2048.0 + 0.0386 / 3.45e-5)) == pytest.approx(0.0386, rel=1e-4)
    assert cal.to_nm(np.array([2048.0, 2048.0])).shape == (2,)


def test_nonlinearity_is_rejected():
    cfg = Config()
    cal = fit_torque_calibration(_synthetic_points(cfg, curvature=2e-4), cfg)
    assert not cal.valid
    assert any("nonlinearity" in f or "R2" in f for f in cal.failures)


def test_hysteresis_is_rejected():
    cfg = Config()
    # Bearing stiction: the down-leg reads high by well over 2 % of full scale.
    fs_counts = cfg.torque_full_scale_nm / 3.45e-5
    cal = fit_torque_calibration(
        _synthetic_points(cfg, hysteresis_counts=0.05 * fs_counts), cfg)
    assert not cal.valid
    assert any("hysteresis" in f for f in cal.failures)


def test_zero_drift_is_reported():
    cfg = Config()
    cal = fit_torque_calibration(_synthetic_points(cfg, drift=2.0), cfg)
    assert cal.zero_return_count > 0
    assert not cal.valid
    assert any("drift" in f for f in cal.failures)


def test_zero_return_inside_the_noise_is_not_called_drift():
    cfg = Config()
    pts = _synthetic_points(cfg)
    # Nudge the final zero by less than the per-point noise (raw_std = 0.5 counts).
    last = pts[-1]
    pts[-1] = TorqueCalPoint(last.mass_kg, last.torque_nm, last.raw_mean + 0.3, last.raw_std,
                             last.ascending, last.t_s)
    cal = fit_torque_calibration(pts, cfg)
    assert not any("drift" in f for f in cal.failures), cal.failures


def test_slipped_points_are_discarded_and_flagged():
    cfg = Config()
    points = _synthetic_points(cfg)
    bad = points[3]
    points[3] = TorqueCalPoint(bad.mass_kg, bad.torque_nm, bad.raw_mean + 500, bad.raw_std,
                               bad.ascending, bad.t_s, slipped=True)
    cal = fit_torque_calibration(points, cfg)
    assert cal.n_points == len(points) - 1
    assert cal.k_nm_per_count == pytest.approx(3.45e-5, rel=1e-6)   # the bad point did not bias it
    assert any("slipped" in f for f in cal.failures)


def test_too_few_points_raises():
    cfg = Config()
    with pytest.raises(ValueError, match="at least 3"):
        fit_torque_calibration(_synthetic_points(cfg)[:2], cfg)


# --------------------------------------------------------------------- brake fit


def _brake_points(a=0.25, b=0.0, k_b=7.6e-6, drag=0.002,
                  setpoints=(0, 4000, 8000, 12000, 16000, 20000), speed=1.0, hyst=0.0):
    seq = [(u, True) for u in setpoints] + [(u, False) for u in reversed(setpoints[:-1])]
    pts = []
    for u, up in seq:
        i = a * u + b
        tau = drag + k_b * i + (0.0 if up else hyst)
        pts.append(BrakeCalPoint(u, i, tau, 2048 + tau / 3.45e-5, speed, up))
    return pts


def test_brake_fit_recovers_gain_and_drag():
    cfg = Config()
    cal = fit_brake_calibration(_brake_points(), cfg)
    assert cal.current_per_setpoint == pytest.approx(0.25, rel=1e-6)
    assert cal.k_b_nm_per_count == pytest.approx(7.6e-6, rel=1e-6)
    assert cal.drag_nm == pytest.approx(0.002, abs=1e-9)
    # Speed independence cannot be tested with a constant speed; that is a failure, not a pass.
    assert any("speed independence not tested" in f for f in cal.failures)


def _with_speed_info(points, slope_nm_per_rev_s, span=2.0):
    return [BrakeCalPoint(p.setpoint_raw, p.current_mean_raw, p.torque_nm, p.torque_raw_mean,
                          p.speed_mean_rev_s, p.ascending, p.t_s,
                          torque_speed_slope_nm_per_rev_s=slope_nm_per_rev_s,
                          speed_span_rev_s=span)
            for p in points]


def test_brake_speed_independence_passes_when_torque_is_flat_in_speed():
    cfg = Config()
    cal = fit_brake_calibration(_with_speed_info(_brake_points(), 0.0), cfg)
    assert cal.speed_sensitivity == pytest.approx(0.0)
    assert cal.valid, cal.failures


def test_brake_speed_dependence_is_detected():
    cfg = Config()
    # Torque rises 0.01 N*m per rev/s within each coast-down: over a 2 rev/s span that is
    # 0.02 N*m, ~28 % of full scale, far above the tolerance. Violates assumption 6.
    cal = fit_brake_calibration(_with_speed_info(_brake_points(), 0.01), cfg)
    assert not cal.valid
    assert cal.speed_sensitivity > cfg.brake_speed_residual_tol
    assert any("varies with speed" in f for f in cal.failures)


def test_brake_remanence_tolerance_is_looser_than_the_sensor():
    # The B1 datasheet publishes separate rising and falling curves, so brake remanence is large
    # and expected. Applying the sensor's own 2 % threshold here would fail every real sweep.
    cfg = Config()
    assert cfg.brake_max_hysteresis_pct > cfg.cal_max_hysteresis_pct
    modest = fit_brake_calibration(
        _with_speed_info(_brake_points(hyst=0.05 * cfg.torque_full_scale_nm), 0.0), cfg)
    assert not any("remanence" in f for f in modest.failures)


def test_brake_remanence_hysteresis_is_detected():
    cfg = Config()
    cal = fit_brake_calibration(
        _with_speed_info(_brake_points(hyst=0.15 * cfg.torque_full_scale_nm), 0.0), cfg)
    assert any("remanence" in f for f in cal.failures)


def test_brake_saturation_knee_is_found():
    cfg = Config()
    pts = _brake_points()
    # Clamp the top setpoint's torque: the magnetic circuit has saturated.
    pts = [BrakeCalPoint(p.setpoint_raw, p.current_mean_raw,
                         min(p.torque_nm, 0.030), p.torque_raw_mean,
                         p.speed_mean_rev_s, p.ascending) for p in pts]
    cal = fit_brake_calibration(pts, cfg)
    assert cal.saturation_setpoint_raw is not None
    assert cal.linear_to_setpoint_raw < 20000
    # A bent response is an expected property of this brake, so it is a note, not a failure:
    # the curve still models it, and the calibration remains usable.
    assert any("single gain valid only" in n for n in cal.notes)


def test_linear_region_excludes_the_low_current_toe():
    """The B1 curve is convex at low current as well as saturating at high current.

    A detector that only looks for an upper knee fits a line through the toe and reports a
    gain that is wrong everywhere. The linear region must exclude both ends.
    """
    cfg = Config()
    pts = _brake_points(setpoints=(0, 2000, 4000, 8000, 12000, 16000, 20000))
    bent = []
    for p in pts:
        tau = p.torque_nm
        if p.setpoint_raw <= 2000:          # convex toe: real torque falls below the line
            tau -= 0.004
        if p.setpoint_raw >= 20000:         # saturation: torque stops rising
            tau -= 0.006
        bent.append(BrakeCalPoint(p.setpoint_raw, p.current_mean_raw, tau, p.torque_raw_mean,
                                  p.speed_mean_rev_s, p.ascending))
    cal = fit_brake_calibration(bent, cfg)
    assert cal.linear_from_setpoint_raw >= 4000, cal.linear_from_setpoint_raw
    assert cal.linear_to_setpoint_raw <= 16000, cal.linear_to_setpoint_raw
    # Inside the straight region the planted gain is recovered despite both bends.
    assert cal.k_b_nm_per_count == pytest.approx(7.6e-6, rel=1e-3)


# Points read off the Placid B1 datasheet's LOWER torque curve (the one that applies when the
# current is approached from 0 A, which is what the zero-dwell protocol guarantees).
_B1_PERCENT = (0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100)
_B1_OZ_IN = (0.3, 0.6, 1.1, 1.9, 2.8, 4.0, 5.6, 7.6, 10.0, 12.8, 16.0)


def _datasheet_curve_points():
    from frictest.calibration import OZ_IN_NM
    pts = []
    # Both legs land on the same curve, because the zero-current dwell means every point is
    # approached from 0 A and so sits on the datasheet's lower curve.
    for ascending in (True, False):
        for pct, ozin in zip(_B1_PERCENT, _B1_OZ_IN):
            u = int(pct / 100 * 20000)
            pts.append(BrakeCalPoint(u, 0.25 * u, ozin * OZ_IN_NM, 0.0, 1.5, ascending,
                                     torque_speed_slope_nm_per_rev_s=0.0, speed_span_rev_s=2.0))
    return pts


def test_curve_beats_a_single_gain_on_the_real_datasheet_response():
    """The B1 is convex across the whole range this rig can reach.

    A single straight line through it is wrong by ~100 %, which is why the calibration fits and
    reports a curve. This is the check that the curve actually earns its place.
    """
    cfg = Config()
    cal = fit_brake_calibration(_datasheet_curve_points(), cfg)
    i = np.array([p.current_mean_raw for p in cal.points])
    tau = np.array([p.torque_nm for p in cal.points])

    curve_err = np.max(np.abs(tau - cal.torque_at(np.array([p.setpoint_raw for p in cal.points]))))
    slope, intercept = np.polyfit(i, tau, 1)
    line_err = np.max(np.abs(tau - (slope * i + intercept)))

    assert cal.curve_degree > 1                     # a straight line was tried first and rejected
    assert curve_err < line_err / 5                 # the curve is dramatically better
    assert any("nonlinear" in n for n in cal.notes)
    assert cal.valid, cal.failures                  # nonlinearity is modelled, not a failure


def test_setpoint_for_torque_inverts_the_curve():
    cfg = Config()
    cal = fit_brake_calibration(_datasheet_curve_points(), cfg)
    for wanted in (0.01, 0.02, 0.04):
        u = cal.setpoint_for_torque(wanted)
        assert u is not None
        assert float(cal.torque_at(u)) == pytest.approx(wanted, abs=0.002)

def test_setpoint_for_torque_refuses_to_overload_the_sensor():
    """The brake can deliver more torque than the sensor survives.

    A reachable setpoint is not the same as a safe one, so asking for a torque above the
    sensor's safety limit must raise rather than quietly hand back a destructive setpoint.
    """
    from frictest.calibration import OZ_IN_NM
    cfg = Config()
    cal = fit_brake_calibration(_datasheet_curve_points(), cfg)
    assert cal.safe_torque_limit_nm == pytest.approx(0.7 * cfg.torque_full_scale_nm)
    # 7 oz-in sits just under the limit and resolves to a setpoint.
    assert cal.setpoint_for_torque(6.5 * OZ_IN_NM) is not None
    # 8 oz-in is within the brake's range but past the sensor's: it must refuse.
    with pytest.raises(ValueError, match="sensor cannot survive"):
        cal.setpoint_for_torque(8 * OZ_IN_NM)


def test_slip_power_above_the_brake_rating_is_flagged():
    cfg = Config()
    # 16 oz-in at 3000 rev/min is far beyond the datasheet's 3.5 W continuous limit.
    pts = [BrakeCalPoint(p.setpoint_raw, p.current_mean_raw, p.torque_nm, p.torque_raw_mean,
                         50.0, p.ascending) for p in _brake_points()]
    cal = fit_brake_calibration(pts, cfg)
    assert cal.max_heat_w > cfg.brake_max_heat_w
    assert any("slip power" in f for f in cal.failures)


def test_torque_at_predicts_through_both_links():
    cfg = Config()
    cal = fit_brake_calibration(_brake_points(), cfg)
    assert float(cal.torque_at(20000)) == pytest.approx(0.002 + 7.6e-6 * 5000, rel=1e-6)


# --------------------------------------------------------------------- derived quantities


def test_inertia_from_a_coast_down_pair():
    # J*alpha = tau, so a known extra brake torque gives J from the extra deceleration.
    j_true, brake_nm = 2.0e-3, 0.040
    extra_rev_s2 = brake_nm / (j_true * 2 * np.pi)
    j = inertia_kg_m2(slope_brake_off_rev_s2=-0.30,
                      slope_brake_on_rev_s2=-0.30 - extra_rev_s2,
                      brake_torque_nm=brake_nm)
    assert j == pytest.approx(j_true, rel=1e-9)


def test_friction_torque_is_positive_for_a_decelerating_wheel():
    tau = friction_torque_nm(slope_rev_s2=-0.30, inertia_kg_m2=2.0e-3)
    assert tau == pytest.approx(2.0e-3 * 2 * np.pi * 0.30, rel=1e-9)
    assert tau > 0


# --------------------------------------------------------------------- hardware guards


def test_simulated_brake_requires_opt_in():
    wheel = SimulatedWheel(allow_brake=False)
    with pytest.raises(RuntimeError, match="not enabled"):
        wheel.set_brake(1000)


def test_harp_set_brake_requires_opt_in():
    dev = object.__new__(__import__("frictest.hardware.harp_treadmill",
                                    fromlist=["HarpTreadmill"]).HarpTreadmill)
    dev.brake_capable = False
    with pytest.raises(BrakeNotAllowedError):
        dev.set_brake(1000)


def test_harp_set_brake_clamps_to_the_configured_ceiling():
    mod = __import__("frictest.hardware.harp_treadmill", fromlist=["HarpTreadmill"])
    dev = object.__new__(mod.HarpTreadmill)
    dev.brake_capable = True
    dev._cfg = Config(brake_max_setpoint_raw=24000)
    written = []
    dev._dev = type("D", (), {"write": lambda self, reg, val: written.append(val)})()
    dev.set_brake(60000)
    dev.set_brake(-5)
    assert written == [24000, 0]


def test_simulated_wheel_reports_midscale_at_rest():
    wheel = SimulatedWheel()
    assert wheel.read_sample().torque_raw == pytest.approx(2048, abs=1)


def test_simulated_brake_model_is_self_consistent():
    wheel = SimulatedWheel(brake_k_b_nm_per_count=7.6e-6, brake_drag_nm=0.002)
    wheel.set_brake(20000)
    assert wheel.brake_current_raw == pytest.approx(5000.0)
    assert wheel.brake_torque_nm == pytest.approx(0.002 + 7.6e-6 * 5000)


def test_simulated_static_load_is_held_and_read_by_the_sensor():
    cfg = Config()
    wheel = SimulatedWheel(brake_k_b_nm_per_count=7.6e-6, brake_drag_nm=0.002)
    wheel.set_brake(cfg.cal_hold_setpoint_raw)
    tau = calibration.torque_from_mass(0.020, cfg)
    wheel.apply_static_load(tau)
    before = wheel.read_sample()
    after = wheel.read_sample()
    # Held: the sensor reads the applied torque and the encoder does not move.
    assert after.torque_raw == pytest.approx(2048 + tau / 3.45e-5, abs=2)
    assert after.encoder == before.encoder


# --------------------------------------------------------------------- spin-down brake


def test_wheel_properties_are_si_cad_values():
    from frictest.config import Config
    c = Config()
    assert c.wheel_mass_kg == pytest.approx(0.125)
    assert c.wheel_volume_m3 == pytest.approx(1.3522818249e-4)
    # CAD Lxx = 1412.65 lb*mm^2 about the spin axis, converted to SI
    assert c.wheel_inertia_kg_m2 == pytest.approx(6.40766e-4, rel=1e-5)
    # sanity: J must sit between a solid disc (0.5 m R^2) and a rim (1.0 m R^2)
    f = c.wheel_inertia_kg_m2 / (c.wheel_mass_kg * c.load_radius_m ** 2)
    assert 0.5 < f < 1.0


def _spindowns(j=2.0e-3, a=0.25, k_b=7.6e-6, drag=0.002, coulomb=0.3, viscous=0.05,
               setpoints=(0, 4000, 8000, 12000, 16000, 20000), brake_speed_slope=0.0):
    """Synthetic coast-downs from a known rig: alpha = coulomb + viscous*v + tau_b/(J*2pi)."""
    seq = [(u, True) for u in setpoints] + [(u, False) for u in reversed(setpoints[:-1])]
    out = []
    for u, up in seq:
        i = a * u
        # A particle brake drags even at zero coil current, so the drag is in the brake-off run
        # too -- which is precisely why the subtraction hides it.
        tau_b = drag + k_b * i
        # Any speed dependence scales with engagement, so it is absent from the brake-off run.
        def tau_at(v, i=i, tau_b=tau_b):
            return tau_b + brake_speed_slope * v * i / 5000
        v_fast, v_slow = 2.0, 1.0
        decel = coulomb + tau_b / (j * 2 * np.pi)
        # Fast and slow halves differ by the viscous bearing term plus any brake speed effect.
        fast = -(coulomb + viscous * v_fast + tau_at(v_fast) / (j * 2 * np.pi))
        slow = -(coulomb + viscous * v_slow + tau_at(v_slow) / (j * 2 * np.pi))
        out.append(calibration.SpindownPoint(
            setpoint_raw=u, current_mean_raw=i, slope_rev_s2=-(decel + viscous * 1.5), r2=0.999,
            slope_fast_rev_s2=fast, slope_slow_rev_s2=slow,
            speed_mean_rev_s=1.5, speed_span_rev_s=2.0, ascending=up))
    return out


def test_spindown_recovers_the_brake_gain_without_a_torque_sensor():
    cfg = Config()
    j = 2.0e-3
    points = calibration.spindown_to_brake_points(_spindowns(j=j), j)
    cal = fit_brake_calibration(points, cfg)
    assert cal.k_b_nm_per_count == pytest.approx(7.6e-6, rel=1e-6)
    assert cal.valid, cal.failures


def test_spindown_drag_is_zero_by_construction_not_by_measurement():
    """The brake-off run is subtracted, so residual drag cannot be seen this way.

    This is the documented blind spot of the method, and the thing the static route adds.
    """
    j = 2.0e-3
    points = calibration.spindown_to_brake_points(_spindowns(j=j, drag=0.002), j)
    cal = fit_brake_calibration(points, Config())
    # The planted 2 mN*m of residual drag is invisible: the intercept is the fit's own, tiny.
    assert abs(cal.drag_nm) < 1e-4


def test_spindown_needs_a_brake_off_reference():
    with pytest.raises(ValueError, match="setpoint 0"):
        calibration.spindown_to_brake_points(_spindowns(setpoints=(4000, 8000, 12000)), 2.0e-3)


def test_spindown_does_not_blame_the_brake_for_viscous_bearing_drag():
    """Bearing drag is speed dependent and lives in every run, including brake-off.

    Subtracting the reference's own fast/slow tilt is what keeps it from being reported as a
    speed-dependent brake -- the assumption-6 failure would otherwise be spurious.
    """
    j = 2.0e-3
    cal = fit_brake_calibration(
        calibration.spindown_to_brake_points(_spindowns(j=j, viscous=0.5), j), Config())
    assert cal.speed_sensitivity == pytest.approx(0.0, abs=1e-6)
    assert not any("assumption 6" in f for f in cal.failures)


def test_spindown_still_detects_a_genuinely_speed_dependent_brake():
    j = 2.0e-3
    cal = fit_brake_calibration(
        calibration.spindown_to_brake_points(_spindowns(j=j, brake_speed_slope=0.02), j), Config())
    assert any("assumption 6" in f for f in cal.failures)


# --------------------------------------------------------------------- method comparison


def test_comparison_measures_the_wheel_inertia_and_the_bearing_offset():
    """The two methods together pin down J, which neither can get on its own."""
    cfg = Config()
    j, coulomb = 2.0e-3, 0.3
    spins = _spindowns(j=j, coulomb=coulomb)
    # The reaction sensor also sees bearing drag, so its torques sit above the spin-down ones.
    bearing = j * 2 * np.pi * coulomb
    static = [BrakeCalPoint(s.setpoint_raw, s.current_mean_raw,
                            bearing + 0.002 + 7.6e-6 * s.current_mean_raw,
                            2048.0, 1.5, s.ascending)
              for s in spins]
    cmp_ = calibration.compare_brake_methods(static, spins, 1.0e-3, cfg)
    assert cmp_.shape_r2 == pytest.approx(1.0, abs=1e-9)
    assert cmp_.inertia_implied_kg_m2 == pytest.approx(j, rel=1e-6)
    # The intercept is everything the sensor sees at brake-off: bearing drag plus the brake's
    # own residual drag -- exactly the quantity the spin-down subtraction throws away.
    assert cmp_.offset_nm == pytest.approx(bearing + 0.002, abs=1e-9)
    assert cmp_.inertia_ratio == pytest.approx(2.0, rel=1e-6)   # the assumed J was half the truth
    assert cmp_.valid, cmp_.failures


def test_comparison_flags_methods_that_disagree_on_the_curve_shape():
    cfg = Config()
    spins = _spindowns()
    rng = np.random.default_rng(0)
    scrambled = [BrakeCalPoint(s.setpoint_raw, s.current_mean_raw, float(rng.uniform(0, 0.05)),
                               2048.0, 1.5, s.ascending) for s in spins]
    cmp_ = calibration.compare_brake_methods(scrambled, spins, 2.0e-3, cfg)
    assert not cmp_.valid
    assert any("disagree on the curve shape" in f for f in cmp_.failures)


def test_safe_torque_limit_is_derated_by_assembly_prestress():
    cfg = Config()
    full = cfg.torque_full_scale_nm * cfg.brake_safety_fraction_fs
    assert calibration.safe_torque_limit_nm(cfg) == pytest.approx(full)
    assert calibration.safe_torque_limit_nm(cfg, 0.01) == pytest.approx(full - 0.01)
    # sign of the offset must not matter, and the ceiling never goes negative
    assert calibration.safe_torque_limit_nm(cfg, -0.01) == pytest.approx(full - 0.01)
    assert calibration.safe_torque_limit_nm(cfg, 10.0) == 0.0


def test_zero_offset_to_nm_converts_counts_away_from_midscale():
    cfg = Config()
    k = 1.0e-4
    assert calibration.zero_offset_to_nm(cfg, None, k) == 0.0
    assert calibration.zero_offset_to_nm(cfg, cfg.torque_zero_count, k) == pytest.approx(0.0)
    # the real rig's 2340 counts, 292 off midscale
    assert calibration.zero_offset_to_nm(cfg, 2340.0, k) == pytest.approx(292 * k)
    assert calibration.zero_offset_to_nm(cfg, 2048 - 292, k) == pytest.approx(292 * k)
