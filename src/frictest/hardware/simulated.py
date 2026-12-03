"""Simulated wheel for development and tests: push -> Coulomb + viscous decay.

Models the real rig closely enough to exercise calibration end to end (see
docs/calibration.md): the torque sensor is a reaction sensor reading the total
retarding torque with a midscale offset, and the brake is a magnetic particle
brake whose torque is linear in coil current with a residual drag and saturation.

The ground-truth constants are attributes, so a test can fit a calibration and
compare it against the values that generated the data.
"""
import time
from typing import Self

import numpy as np

from ..config import Config
from ..models import Sample
from .base import ramp_brake

_U32 = 2**32
_TWO_PI = 2 * np.pi


class SimulatedWheel:
    """Spins up to `push_speed` when `push()` is called, then decays.

    dv/dt = -coulomb - viscous * v - brake_torque/(J*2pi)   (rev/s^2), clamped at zero.
    Uses wall-clock time so it behaves like the real board when polled.

    Brake defaults are inert (`brake_drag_nm=0`, `brake_k_b_nm_per_count=0`) so a plain
    friction run is unaffected; the calibration paths construct a wheel with real values.
    """

    def __init__(self, ticks_per_rev=8192, coulomb=0.05, viscous=0.05,
                 push_speed=2.0, noise_ticks=0.0, seed=0, has_torque=True,
                 inertia_kg_m2=2.0e-3,
                 # Ground truth for the simulator only: a round number, NOT the real amplifier's
                 # gain (docs/calibration.md section 1). Tests depend on this value.
                 torque_k_nm_per_count=3.45e-5, torque_zero_count=2048.0,
                 torque_noise_counts=0.0,
                 brake_current_per_setpoint=0.25, brake_current_offset_raw=0.0,
                 brake_k_b_nm_per_count=0.0, brake_drag_nm=0.0,
                 brake_saturation_nm=0.113, allow_brake=True,
                 max_setpoint_raw=Config().brake_max_setpoint_raw,
                 # No ramp by default, so unit tests stay fast; the CLI passes cfg.brake_ramp_s.
                 brake_ramp_s=0.0, brake_ramp_step_s=Config().brake_ramp_step_s):
        self.ticks_per_rev = ticks_per_rev
        self.coulomb, self.viscous, self.push_speed = coulomb, viscous, push_speed
        self.noise_ticks = noise_ticks
        self.has_torque = has_torque
        self.brake_capable = allow_brake
        # Ground truth, for tests to compare a fitted calibration against.
        self.inertia_kg_m2 = inertia_kg_m2
        self.torque_k_nm_per_count = torque_k_nm_per_count
        self.torque_zero_count = torque_zero_count
        self.torque_noise_counts = torque_noise_counts
        self.brake_current_per_setpoint = brake_current_per_setpoint
        self.brake_current_offset_raw = brake_current_offset_raw
        self.brake_k_b_nm_per_count = brake_k_b_nm_per_count
        self.brake_drag_nm = brake_drag_nm
        self.brake_saturation_nm = brake_saturation_nm
        # Mirrors HarpTreadmill's clamp, so the simulator models the safety behaviour too.
        self.max_setpoint_raw = max_setpoint_raw
        self.brake_ramp_s, self.brake_ramp_step_s = brake_ramp_s, brake_ramp_step_s
        self._rng = np.random.default_rng(seed)
        self._pos = 0.0        # rev
        self._v = 0.0          # rev/s
        self._setpoint = 0     # raw BrakeCurrentSetPoint
        self._static_nm = 0.0  # torque from a hanging calibration mass
        self._last = time.perf_counter()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *args: object) -> None:
        self._setpoint = 0

    def info(self) -> dict:
        return {"device_name": "SimulatedWheel", "torque_sensor": self.has_torque,
                "brake_allowed": self.brake_capable}

    # --- actuation -------------------------------------------------------------

    def _write_setpoint(self, value: int) -> None:
        self._advance()
        self._setpoint = value

    def set_brake(self, setpoint_raw: int, on_step=None) -> None:
        """Same clamp and ramp as HarpTreadmill.set_brake."""
        if not self.brake_capable:
            raise RuntimeError("Brake use was not enabled on this simulated wheel.")
        ramp_brake(self._write_setpoint, self._setpoint,
                   max(0, min(int(setpoint_raw), self.max_setpoint_raw)),
                   self.brake_ramp_s, self.brake_ramp_step_s, on_step)

    def apply_static_load(self, torque_nm: float) -> None:
        """Hang a calibration mass: applies a constant torque about the axis."""
        self._advance()
        self._static_nm = float(torque_nm)

    def push(self, speed: float | None = None) -> None:
        """Spin the wheel. A negative speed pushes it backwards."""
        self._advance()
        self._v = self.push_speed if speed is None else float(speed)

    # --- physics ---------------------------------------------------------------

    @property
    def brake_current_raw(self) -> float:
        return max(0.0, self.brake_current_per_setpoint * self._setpoint
                   + self.brake_current_offset_raw)

    @property
    def brake_torque_nm(self) -> float:
        """Magnetic particle brake: linear in coil current, plus residual drag, then saturating."""
        return min(self.brake_drag_nm + self.brake_k_b_nm_per_count * self.brake_current_raw,
                   self.brake_saturation_nm)

    def _retarding_torque_nm(self) -> float:
        """Total torque crossing the reaction sensor while the wheel turns."""
        bearing = self.inertia_kg_m2 * _TWO_PI * (self.coulomb + self.viscous * self._v)
        return bearing + self.brake_torque_nm

    def _advance(self) -> None:
        now = time.perf_counter()
        dt, self._last = now - self._last, now
        n = max(1, int(dt / 0.001))   # sub-step for accuracy when polled slowly
        h = dt / n
        brake_decel = self.brake_torque_nm / (self.inertia_kg_m2 * _TWO_PI)
        # A hanging mass accelerates the wheel unless the brake can hold it.
        if self._static_nm > 0 and self._static_nm <= self.brake_torque_nm:
            return                     # held: no motion, torque is reacted into the sensor
        static_accel = self._static_nm / (self.inertia_kg_m2 * _TWO_PI)
        for _ in range(n):
            if self._v:
                # Friction opposes motion whichever way the wheel turns, and never reverses it.
                step = (self.coulomb + self.viscous * abs(self._v) + brake_decel) * h
                self._v = (max(0.0, self._v - step) if self._v > 0
                           else min(0.0, self._v + step))
            self._v += static_accel * h
            self._pos += self._v * h

    def _torque_raw(self) -> int:
        if self._static_nm > 0 and self._static_nm <= self.brake_torque_nm:
            tau = self._static_nm         # static equilibrium: sensor reads the applied torque
        elif self._v > 0:
            tau = self._retarding_torque_nm()
        else:
            tau = 0.0                     # at rest, nothing is transmitted
        counts = self.torque_zero_count + tau / self.torque_k_nm_per_count
        if self.torque_noise_counts:
            counts += self._rng.normal(0, self.torque_noise_counts)
        return int(round(counts))

    def read_sample(self) -> Sample:
        time.sleep(0.001)   # mimic the board's serial round-trip, which sets the real sample rate
        self._advance()
        ticks = self._pos * self.ticks_per_rev
        if self.noise_ticks:
            ticks += self._rng.normal(0, self.noise_ticks)
        return Sample(time.perf_counter(), int(round(ticks)) % _U32,
                      self._torque_raw() if self.has_torque else None,
                      int(round(self.brake_current_raw)))
