"""The routine per-wheel check: pushes brake-off and braked, torque from encoder and sensor."""
import json
import math
import threading
from types import SimpleNamespace

import matplotlib
import pytest

from frictest.analysis import PushRecord, characterize
from frictest.cli import characterize_order
from frictest.config import Config

matplotlib.use("Agg")

J = 1412.65 * 4.5359237e-7      # the CAD wheel
K = Config().torque_k_nominal_nm_per_count


def test_nominal_k_from_the_datasheet():
    # 0.0706155 N*m / (1.36 mV/V * 256 * 4096 counts)
    assert K == pytest.approx(4.952e-5, rel=1e-3)
    # the test rig's certificate (1.4252 mV/V) at the same gain gives its encoder-verified 4.73e-5
    rig = Config(torque_rated_output_mv_per_v=1.4252).torque_k_nominal_nm_per_count
    assert rig == pytest.approx(4.725e-5, rel=1e-3)


def test_order_spreads_the_brake_off_pushes():
    assert characterize_order(4, (6000, 12000), 3) == \
        [0, 0, 6000, 6000, 6000, 0, 12000, 12000, 12000, 0]
    assert characterize_order(4, (), 3) == [0, 0, 0, 0]
    assert characterize_order(1, (6000,), 2) == [0, 6000, 6000]


def _rec(setpoint, slope, t, r2=0.995, rest=2340.0, delta=None, direction=1):
    coast = rest - (delta if delta is not None else abs(slope) * J * 2 * math.pi / K)
    return PushRecord(setpoint, t, -slope, r2, 1.0, 0.0624 * setpoint, direction, rest, coast)


def _sequence(off=(0.40, 0.41, 0.40, 0.41), braked=((6000, 1.6), (12000, 4.1)), share=0.7):
    """Records in characterize_order's order; the sensor sees `share` of the friction."""
    recs, t, off = [], 0.0, list(off)
    for s in off[:2]:
        recs.append(_rec(0, s, t, delta=share * s * J * 2 * math.pi / K)); t += 10
    for (u, a), s in zip(braked, off[2:]):
        for _ in range(3):
            # brake torque crosses the sensor in full, friction only by `share`
            d = (share * s + a) * J * 2 * math.pi / K
            recs.append(_rec(u, s + a, t, delta=d)); t += 10
        recs.append(_rec(0, s, t, delta=share * s * J * 2 * math.pi / K)); t += 10
    return recs


def test_torques_by_both_routes():
    ch = characterize(_sequence(), J, K, Config())
    assert ch.valid, ch.failures
    assert ch.friction_mean_nm == pytest.approx(J * 2 * math.pi * 0.405, rel=1e-3)
    off, u6, u12 = ch.levels
    assert off.sensor_over_encoder == pytest.approx(0.7, rel=1e-3)    # A1: part of the friction
    assert u6.encoder_brake_mean_nm == pytest.approx(J * 2 * math.pi * 1.6, rel=0.01)
    assert u12.encoder_brake_mean_nm == pytest.approx(J * 2 * math.pi * 4.1, rel=0.01)
    assert u6.sensor_over_encoder == pytest.approx(1.0, abs=0.01)     # brake crosses in full
    assert u12.sensor_over_encoder == pytest.approx(1.0, abs=0.01)


def test_the_sensor_zero_is_each_pushs_own_rest_reading():
    recs = _sequence()
    shifted = [PushRecord(**{**r.__dict__, "torque_rest_raw": r.torque_rest_raw + 30 * i,
                             "torque_coast_raw": r.torque_coast_raw + 30 * i})
               for i, r in enumerate(recs)]
    a, b = characterize(recs, J, K, Config()), characterize(shifted, J, K, Config())
    assert [p.sensor_nm for p in a.pushes] == pytest.approx([p.sensor_nm for p in b.pushes])


def _with_tail(recs, off_by=None, moved=None):
    """Give every push a stopped tail equal to its rest reading; disturb push index 6 (#7)."""
    out = []
    for i, r in enumerate(recs):
        rest = r.torque_rest_raw
        if i == 6 and off_by is not None:
            rest = r.torque_coast_raw + off_by      # rest dragged towards the coast level
        out.append(PushRecord(**{**r.__dict__, "torque_rest_raw": rest,
                                 "torque_tail_raw": r.torque_rest_raw,
                                 "rest_moved_ticks": moved if (i == 6 and moved) else 0}))
    return out


def test_a_disturbed_rest_reading_falls_back_to_the_tail():
    # 12-04 run, push 7: the rest reading sat 15 counts from the coast level
    good = characterize(_with_tail(_sequence()), J, K, Config())
    bad = characterize(_with_tail(_sequence(), off_by=15.0), J, K, Config())
    assert all(p.zero_source == "rest" for p in good.pushes)
    p7 = bad.pushes[6]
    assert p7.zero_source == "tail" and p7.zero_raw == pytest.approx(_sequence()[6].torque_rest_raw)
    assert [p.sensor_nm for p in bad.pushes] == pytest.approx([p.sensor_nm for p in good.pushes])
    assert any("stopped wheel after the push" in n and "7 (" in n for n in bad.notes)
    assert bad.valid                       # the sensor never fails the verdict


def test_a_rest_reading_on_a_moving_wheel_is_not_trusted():
    recs = _with_tail(_sequence(), moved=40)
    assert characterize(recs, J, K, Config()).pushes[6].zero_source == "tail"


def test_small_disagreements_keep_the_rest_reading():
    recs = _with_tail(_sequence())
    recs[6] = PushRecord(**{**recs[6].__dict__, "torque_tail_raw": recs[6].torque_rest_raw + 4})
    assert characterize(recs, J, K, Config()).pushes[6].zero_source == "rest"


def test_without_a_sensor_the_encoder_still_gives_everything():
    recs = [PushRecord(**{**r.__dict__, "torque_rest_raw": math.nan,
                          "torque_coast_raw": math.nan}) for r in _sequence()]
    ch = characterize(recs, J, K, Config())
    assert ch.valid and any("no torque sensor" in n for n in ch.notes)
    assert all(math.isnan(lv.sensor_mean_nm) for lv in ch.levels)


def test_a_curved_decay_fails():
    recs = _sequence()
    recs[3] = PushRecord(**{**recs[3].__dict__, "r2": 0.95})
    ch = characterize(recs, J, K, Config())
    assert not ch.valid and any("[4]" in f for f in ch.failures)


def test_inconsistent_brake_off_pushes_fail():
    ch = characterize(_sequence(off=(0.40, 0.46, 0.36, 0.42)), J, K, Config())
    assert not ch.valid and any("brake-off pushes disagree" in f for f in ch.failures)


def test_a_brake_that_does_not_repeat_fails():
    recs = _sequence()
    recs[2] = PushRecord(**{**recs[2].__dict__, "slope_rev_s2": -(0.41 + 1.6 * 1.4)})
    ch = characterize(recs, J, K, Config())
    assert not ch.valid and any("setpoint 6000" in f and "--condition" in f for f in ch.failures)


def test_too_few_brake_off_pushes_fail():
    recs = [r for r in _sequence() if r.setpoint_raw][:3] + [_rec(0, 0.4, 100), _rec(0, 0.4, 110)]
    assert not characterize(recs, J, K, Config()).valid


def test_the_expected_band_catches_a_dragging_wheel():
    band = (1.4e-3, 1.9e-3)
    assert characterize(_sequence(), J, K, Config(), expected_range_nm=band).valid
    dragging = characterize(_sequence(off=(0.60,) * 4), J, K, Config(), expected_range_nm=band)
    assert not dragging.valid and any("outside the expected" in f for f in dragging.failures)
    assert any("no expected friction band" in n for n in characterize(_sequence(), J, K,
                                                                       Config()).notes)


def test_mixed_directions_are_noted_not_failed():
    recs = _sequence()
    recs[1] = PushRecord(**{**recs[1].__dict__, "direction": -1})
    ch = characterize(recs, J, K, Config())
    assert ch.valid and any("both ways" in n for n in ch.notes)


# --------------------------------------------------------------------- through the recording path

K_B = 7.6e-6              # simulated brake: N*m per coil-current count
COULOMB = 2.0             # rev/s^2


def _run(tmp_path, setpoints=(6000, 12000), condition=False, brake_off=4):
    from frictest import cli
    from frictest.hardware import SimulatedWheel
    from frictest.storage import CsvStore

    cfg = Config(stop_hold_s=0.3, post_stop_s=0.3, brake_cooldown_s=0.05, brake_settle_s=0.05,
                 characterize_rest_s=0.1, output_dir=str(tmp_path))
    wheel = SimulatedWheel(coulomb=COULOMB, viscous=0.0, push_speed=2.5, inertia_kg_m2=J,
                           torque_noise_counts=1.0, torque_k_nm_per_count=K,
                           brake_k_b_nm_per_count=K_B, allow_brake=bool(setpoints))
    a = SimpleNamespace(brake_off_pushes=brake_off, setpoints=list(setpoints), repeats=2,
                        condition=condition, inertia=J, label="wheel 7", expect_mnm=None)
    store = CsvStore(tmp_path)
    pushes = []

    def push():
        pushes.append(1)
        threading.Timer(0.2, wheel.push).start()
    with wheel:
        ok = cli.run_characterization(cfg, wheel, store, a, show_plot=False, on_ready=push)
    return ok, json.loads((store.dir / "characterization.json").read_text()), store, len(pushes)


def test_end_to_end_brake_off_and_braked(tmp_path):
    ok, out, store, n = _run(tmp_path)
    assert ok, out["failures"]
    assert n == 4 + 2 * 2                       # no conditioning by default
    assert out["label"] == "wheel 7" and out["valid"] is True
    assert out["friction_mean_nm"] == pytest.approx(J * 2 * math.pi * COULOMB, rel=0.1)
    by = {lv["setpoint_raw"]: lv for lv in out["levels"]}
    assert set(by) == {0, 6000, 12000}
    for u in (6000, 12000):
        assert by[u]["encoder_brake_mean_nm"] == pytest.approx(K_B * 0.25 * u, rel=0.1)
        # the simulated sensor sees everything, at the nominal k
        assert by[u]["sensor_over_encoder"] == pytest.approx(1.0, abs=0.1)
    assert by[0]["sensor_over_encoder"] == pytest.approx(1.0, abs=0.1)
    assert (store.dir / "characterization_pushes.csv").exists()
    assert (store.dir / "characterization.png").exists()
    assert (store.dir / "characterization_trace.png").exists()
    assert not list(store.dir.glob("push_*_u*.csv"))      # one trace file, not one per push
    import pandas as pd
    trace = pd.read_csv(store.dir / "characterization_trace.csv")
    assert set(trace["push"]) == set(range(1, 9))
    assert {"zero", "settle", "rest", "push"} <= set(trace["phase"])   # sim here: no ramp
    assert trace["t_s"].is_monotonic_increasing
    # the brake current in the log follows the setpoint
    braked = trace[(trace["phase"] == "rest") & (trace["setpoint_raw"] == 12000)]
    assert braked["brake_current_raw"].mean() > 0
    assert all(p["zero_source"] == "rest" for p in out["pushes"])
    # the fitted samples are marked "coast", and their mean is the coasting torque used
    for p in out["pushes"]:
        coast = trace[(trace["push"] == p["index"]) & (trace["phase"] == "coast")]
        assert len(coast) >= 6
        assert coast["torque_raw"].mean() - p["zero_raw"] == pytest.approx(p["delta_counts"],
                                                                          abs=1.0)
    assert json.loads((store.dir / "session.json").read_text())["label"] == "wheel 7"
    assert {c["name"] for c in out["health"]} >= {"Board identity", "Brake at rest"}


def test_a_push_during_the_rest_reading_is_retaken():
    from frictest import cli
    from frictest.acquisition import SampleLog
    from frictest.hardware import SimulatedWheel

    cfg = Config(stop_hold_s=0.2, characterize_rest_s=0.3)
    wheel = SimulatedWheel(coulomb=COULOMB, viscous=0.0, push_speed=1.0, inertia_kg_m2=J,
                           torque_noise_counts=1.0, torque_k_nm_per_count=K)
    with wheel:
        log = SampleLog(wheel)
        threading.Timer(0.05, wheel.push).start()        # pushed before the beep
        _, _, moved, tries = cli.take_rest(log, cfg)
    assert tries >= 2 and moved <= cfg.characterize_rest_max_move_ticks
    assert "wait" in {row[3] for row in log.rows}


def test_an_encoder_dithering_on_an_edge_is_not_movement():
    from frictest import cli
    dither = [(0, 0, 0, "rest", e, 2048, 0) for e in [5, 6] * 250 + [4]]
    assert cli._moved_ticks(dither) == 2                  # peak to peak, not 500 summed steps
    turned = [(0, 0, 0, "rest", e, 2048, 0) for e in range(0, 400, 4)]
    assert cli._moved_ticks(turned) == 396


def test_the_label_names_the_session_folder(tmp_path):
    from frictest.storage import CsvStore
    assert CsvStore(tmp_path, tag="rig3 wheel/A").dir.name.endswith("_rig3-wheel-A")
    assert "_" not in CsvStore(tmp_path / "x").dir.name.split("_", 1)[1]   # no tag: timestamp


def test_brake_off_only_never_drives_the_brake(tmp_path):
    ok, out, _, n = _run(tmp_path, setpoints=(), brake_off=3)
    assert ok and n == 3
    assert [lv["setpoint_raw"] for lv in out["levels"]] == [0]


def test_condition_adds_one_unrecorded_push_per_step(tmp_path):
    _, out, _, n = _run(tmp_path, condition=True)
    assert n == 3 + 4 + 2 * 2                   # 6000, 12000, 6000 conditioning first
    assert out["n_pushes"] == 8


def test_an_abort_keeps_the_pushes_taken(tmp_path, monkeypatch):
    from frictest import cli
    from frictest.acquisition import AcquisitionError

    real, calls = cli.record_spindown, []

    def flaky(*a, **k):
        calls.append(1)
        if len(calls) == 3:
            raise AcquisitionError("Torque reading 900 left the safety limit band")
        return real(*a, **k)
    monkeypatch.setattr(cli, "record_spindown", flaky)
    with pytest.raises(AcquisitionError):
        _run(tmp_path)
    out = json.loads(next(tmp_path.glob("*/characterization.json")).read_text())
    assert out["valid"] is False and "safety limit" in out["aborted"]
    assert len(out["records"]) == 2


def test_a_health_failure_is_recorded_not_just_printed(tmp_path, monkeypatch):
    from frictest import selftest
    monkeypatch.setattr(selftest, "check_brake_off",
                        lambda *_: selftest.Check("Brake at rest", selftest.FAIL, "driven"))
    ok, out, _, n = _run(tmp_path)
    assert not ok and out["valid"] is False and n == 0
    assert any("Brake at rest" in f for f in out["failures"])
