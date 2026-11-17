"""Simulated wheel for development and tests: push -> Coulomb + viscous decay."""
import time
from typing import Self

import numpy as np

from ..models import Sample

_U32 = 2**32


class SimulatedWheel:
    """Spins up to `push_speed` when `push()` is called, then decays.

    dv/dt = -coulomb - viscous * v  (rev/s^2), clamped at zero.
    Uses wall-clock time so it behaves like the real board when polled.
    """

    def __init__(self, ticks_per_rev=8192, coulomb=0.05, viscous=0.05,
                 push_speed=2.0, noise_ticks=0.0, seed=0, has_torque=True):
        self.ticks_per_rev = ticks_per_rev
        self.coulomb, self.viscous, self.push_speed = coulomb, viscous, push_speed
        self.noise_ticks = noise_ticks
        self.has_torque = has_torque
        self._rng = np.random.default_rng(seed)
        self._pos = 0.0      # rev
        self._v = 0.0        # rev/s
        self._last = time.perf_counter()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *args: object) -> None:
        pass

    def info(self) -> dict:
        return {"device_name": "SimulatedWheel", "torque_sensor": self.has_torque}

    def push(self) -> None:
        self._advance()
        self._v = self.push_speed

    def _advance(self) -> None:
        now = time.perf_counter()
        dt, self._last = now - self._last, now
        n = max(1, int(dt / 0.001))   # sub-step for accuracy when polled slowly
        h = dt / n
        for _ in range(n):
            if self._v > 0:
                self._v = max(0.0, self._v - (self.coulomb + self.viscous * self._v) * h)
            self._pos += self._v * h

    def read_sample(self) -> Sample:
        time.sleep(0.001)   # mimic the board's serial round-trip, which sets the real sample rate
        self._advance()
        ticks = self._pos * self.ticks_per_rev
        if self.noise_ticks:
            ticks += self._rng.normal(0, self.noise_ticks)
        return Sample(time.perf_counter(), int(round(ticks)) % _U32, 0 if self.has_torque else None, 0)
