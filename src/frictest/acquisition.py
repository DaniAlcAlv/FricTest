"""Record one coast-down trial: wait for a push, record until the wheel stops."""
import time

import numpy as np

from .config import Config
from .hardware import WheelSensor
from .models import Sample, Trial, tick_delta


class AcquisitionError(RuntimeError):
    pass


def _stopped(samples: list[Sample], cfg: Config) -> bool:
    """True if the encoder moved <= stop_max_ticks over the last stop_hold_s.

    Windowed on purpose: at typical sample rates one tick is a large per-sample
    speed step, so a per-sample speed threshold is dominated by quantization.
    """
    last = samples[-1]
    if last.t - samples[0].t < cfg.stop_hold_s:
        return False
    ref = next(s for s in reversed(samples) if last.t - s.t >= cfg.stop_hold_s)
    return abs(tick_delta(ref.encoder, last.encoder)) <= cfg.stop_max_ticks


def _wait_for_push(sensor: WheelSensor, cfg: Config, period: float) -> Sample:
    prev = sensor.read_sample()
    t0 = prev.t
    while True:
        time.sleep(period)
        cur = sensor.read_sample()
        speed = abs(tick_delta(prev.encoder, cur.encoder)) / cfg.ticks_per_rev / max(cur.t - prev.t, 1e-9)
        if speed >= cfg.start_threshold_rev_s:
            return cur
        if cur.t - t0 > cfg.push_timeout_s:
            raise AcquisitionError("Timed out waiting for the wheel to be pushed.")
        prev = cur


def record_trial(sensor: WheelSensor, cfg: Config, index: int) -> Trial:
    period = 1.0 / cfg.sample_rate_hz
    samples = [_wait_for_push(sensor, cfg, period)]
    print("Push detected, recording until the wheel stops...")
    last_print = 0.0
    while not _stopped(samples, cfg):
        elapsed = samples[-1].t - samples[0].t
        if elapsed > cfg.max_trial_s:
            raise AcquisitionError("Wheel did not stop within max_trial_s.")
        if elapsed - last_print >= 0.5 and len(samples) > 1:
            last_print = elapsed
            rev = tick_delta(samples[0].encoder, samples[-1].encoder) / cfg.ticks_per_rev
            print(f"\r  {elapsed:5.1f} s  {rev:9.1f} rev", end="", flush=True)
        time.sleep(period)
        samples.append(sensor.read_sample())
    print()

    t = np.array([s.t for s in samples])
    torque = [s.torque_raw for s in samples]
    return Trial(
        index=index,
        t=t - t[0],
        encoder=np.array([s.encoder for s in samples], dtype=np.uint32),
        torque_raw=None if None in torque else np.array(torque, dtype=np.int16),
    )
