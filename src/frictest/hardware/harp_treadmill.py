"""Real treadmill-driver board over Harp serial.

Registers come from device.yml (copied from the treadmill-driver repo), so the
register map is never hand-maintained here. Refresh it from upstream when the
firmware changes.
"""
import time
from importlib.resources import files
from typing import Self

import numpy as np
from harp.device.schema import create_device_module
from harp.serial import open_device

from ..config import Config
from ..models import Sample

treadmill = create_device_module((files(__package__) / "device.yml").read_text(encoding="utf-8"))

_INT16_RAIL = (-32768, 32767)


class BrakeActiveError(RuntimeError):
    pass


class HarpTreadmill:
    """`torque`: True/False to force, None to auto-detect a plugged-in sensor."""

    def __init__(self, cfg: Config, torque: bool | None = None):
        self._cfg = cfg
        self._forced_torque = torque
        self._dev = None
        self.has_torque = bool(torque)

    def __enter__(self) -> Self:
        # Passing the module makes Harp verify the board's WhoAmI against device.yml.
        self._dev = open_device(treadmill, port=self._cfg.port)
        try:
            self.ensure_brake_off()
            self.has_torque = (self._detect_torque() if self._forced_torque is None
                               else self._forced_torque)
        except Exception:
            self.__exit__()
            raise
        return self

    def __exit__(self, *args: object) -> None:
        if self._dev is not None:
            try:
                self._dev.write(treadmill.BrakeCurrentSetPoint, 0)
            finally:
                self._dev.close()
                self._dev = None

    def ensure_brake_off(self) -> None:
        """Zero the brake setpoint and verify no current flows in the load.

        This cannot prove the brake is physically disconnected, only that it is
        not being driven. The setpoint is write-only, so the measured load
        current is the check.
        """
        self._dev.write(treadmill.BrakeCurrentSetPoint, 0)
        time.sleep(0.05)
        current = int(self._dev.read(treadmill.TorqueLoadCurrent).payload)
        if abs(current) > self._cfg.brake_current_tolerance_raw:
            raise BrakeActiveError(
                f"Brake load current is {current} with a zero setpoint; "
                "the brake appears active. Disconnect it before measuring friction.")

    def _detect_torque(self) -> bool:
        """A plugged-in sensor is noisy and off the rails; a floating/absent one is not."""
        vals = []
        for _ in range(self._cfg.torque_probe_samples):
            vals.append(int(self._dev.read(treadmill.Torque).payload))
            time.sleep(0.01)
        v = np.array(vals)
        railed = bool(np.all(v <= _INT16_RAIL[0]) or np.all(v >= _INT16_RAIL[1]))
        return (not railed) and float(v.std()) >= self._cfg.torque_min_std_raw

    def reset_encoder(self) -> None:
        self._dev.write(treadmill.TareSensors, treadmill.Sensors.ENCODER)

    def read_sample(self) -> Sample:
        enc = int(self._dev.read(treadmill.Encoder).payload) & 0xFFFFFFFF  # S32 -> raw uint32 ticks
        torque = int(self._dev.read(treadmill.Torque).payload) if self.has_torque else None
        return Sample(time.perf_counter(), enc, torque)
