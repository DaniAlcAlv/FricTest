"""Record one coast-down trial: wait for a push, record until the wheel stops,
then keep recording post_stop_s with the wheel at rest."""
import time

import numpy as np

from .config import Config
from .hardware import WheelSensor
from .models import Sample, Trial, tick_delta


class AcquisitionError(RuntimeError):
    pass


def _stop_index(samples: list[Sample], cfg: Config) -> int | None:
    """Index where the wheel stopped, or None if still moving.

    Stopped = encoder moved <= stop_max_ticks over the last stop_hold_s; the stop
    is placed at the start of that window. Windowed on purpose: at typical sample
    rates one tick is a large per-sample speed step, so a per-sample speed
    threshold is dominated by quantization.
    """
    last = samples[-1]
    if last.t - samples[0].t < cfg.stop_hold_s:
        return None
    i = next(i for i in range(len(samples) - 1, -1, -1) if last.t - samples[i].t >= cfg.stop_hold_s)
    return i if abs(tick_delta(samples[i].encoder, last.encoder)) <= cfg.stop_max_ticks else None


class _PacedReader:
    """Reads the sensor on a fixed sample_period_s grid (deadline-based, so no drift).
    If a read overruns its slot, the next one is rescheduled instead of bursting."""

    def __init__(self, sensor: WheelSensor, period: float):
        self._sensor, self._period = sensor, period
        self._next = time.perf_counter()

    def read(self) -> Sample:
        delay = self._next - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        self._next = max(self._next + self._period, time.perf_counter())
        return self._sensor.read_sample()


def _wait_for_push(sensor: _PacedReader, cfg: Config) -> Sample:
    prev = sensor.read()
    t0 = prev.t
    while True:
        cur = sensor.read()
        speed = abs(tick_delta(prev.encoder, cur.encoder)) / cfg.ticks_per_rev / max(cur.t - prev.t, 1e-9)
        if speed >= cfg.start_threshold_rev_s:
            return cur
        if cur.t - t0 > cfg.push_timeout_s:
            raise AcquisitionError("Timed out waiting for the wheel to be pushed.")
        prev = cur


def record_trial(sensor: WheelSensor, cfg: Config, index: int) -> Trial:
    reader = _PacedReader(sensor, cfg.sample_period_s)
    samples = [_wait_for_push(reader, cfg)]
    print("Push detected, recording until the wheel stops...")
    last_print = 0.0
    stop = None
    while stop is None:
        elapsed = samples[-1].t - samples[0].t
        if elapsed > cfg.max_trial_s:
            raise AcquisitionError("Wheel did not stop within max_trial_s.")
        if elapsed - last_print >= 0.5:
            last_print = elapsed
            rev = tick_delta(samples[0].encoder, samples[-1].encoder) / cfg.ticks_per_rev
            print(f"\r  {elapsed:5.1f} s  {rev:7.2f} rev", end="", flush=True)
        samples.append(reader.read())
        stop = _stop_index(samples, cfg)
    print()

    # Keep recording until post_stop_s of rest after the stop (part is already in the stop window).
    while samples[-1].t - samples[stop].t < cfg.post_stop_s:
        samples.append(reader.read())

    t = np.array([s.t for s in samples])
    torque = [s.torque_raw for s in samples]
    return Trial(
        index=index,
        t=t - t[0],
        encoder=np.array([s.encoder for s in samples], dtype=np.uint32),
        torque_raw=None if None in torque else np.array(torque, dtype=np.int16),
        stop_index=stop,
        brake_current_raw=np.array([s.brake_current_raw for s in samples], dtype=np.int16),
    )
