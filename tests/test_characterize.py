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


def test_end_to_end_through_the_recording_path(tmp_path):
    import json

    from frictest.cli import run_characterization
    from frictest.hardware import SimulatedWheel
    from frictest.storage import CsvStore

    cfg = Config(stop_hold_s=0.3, post_stop_s=0.3)
    wheel = SimulatedWheel(coulomb=2.0, viscous=0.0, push_speed=2.0, inertia_kg_m2=J,
                           torque_noise_counts=1.0)
    a = SimpleNamespace(trials=3, inertia=J, label="wheel 7", expect_mnm=None, with_brake=False)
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
