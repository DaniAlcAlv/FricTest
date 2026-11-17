"""Record one coast-down trial: wait for a push, record until the wheel stops."""
import time
from collections.abc import Callable

import numpy as np

from .config import Config
from .hardware import WheelSensor
from .models import Sample, Trial


class AcquisitionError(RuntimeError):
    pass


def _speed(prev: Sample, cur: Sample, ticks_per_rev: int) -> float:
    d = (cur.encoder - prev.encoder + 2**31) % 2**32 - 2**31   # wrap-safe delta
    return abs(d) / ticks_per_rev / max(cur.t - prev.t, 1e-9)


def _stopped(samples: list[Sample], cfg: Config) -> bool:
    """True if the encoder moved <= stop_max_ticks over the last stop_hold_s.

    Windowed on purpose: at typical sample rates one tick is a large per-sample
    speed step, so a per-sample speed threshold is dominated by quantization.
    """
    last = samples[-1]
    if last.t - samples[0].t < cfg.stop_hold_s:
        return False
    ref = next(s for s in reversed(samples) if last.t - s.t >= cfg.stop_hold_s)
    d = (last.encoder - ref.encoder + 2**31) % 2**32 - 2**31
    return abs(d) <= cfg.stop_max_ticks


def record_trial(sensor: WheelSensor, cfg: Config, index: int,
                 sleep: Callable[[float], None] = time.sleep) -> Trial:
    period = 1.0 / cfg.sample_rate_hz
    samples: list[Sample] = []
    prev = sensor.read_sample()
    t_wait = time.perf_counter()
    started = False

    while True:
        sleep(period)
        cur = sensor.read_sample()
        v = _speed(prev, cur, cfg.ticks_per_rev)
        prev = cur

        if not started:
            if v >= cfg.start_threshold_rev_s:
                started = True
                samples.append(cur)
            elif cur.t - t_wait > cfg.push_timeout_s:
                raise AcquisitionError("Timed out waiting for the wheel to be pushed.")
            continue

        samples.append(cur)
        if _stopped(samples, cfg):
            break
        if cur.t - samples[0].t > cfg.max_trial_s:
            raise AcquisitionError("Wheel did not stop within max_trial_s.")

    t = np.array([s.t for s in samples])
    return Trial(
        index=index,
        t=t - t[0],
        encoder=np.array([s.encoder for s in samples], dtype=np.uint32),
        torque_raw=(None if any(s.torque_raw is None for s in samples)
                    else np.array([s.torque_raw for s in samples], dtype=np.int16)),
    )
