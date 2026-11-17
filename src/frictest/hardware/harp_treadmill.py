"""Real treadmill-driver board over Harp serial."""
import time
from typing import Self

from harp.serial import open_device

from ..models import Sample
from . import registers as reg


class HarpTreadmill:
    def __init__(self, port: str):
        self._port = port
        self._dev = None

    def __enter__(self) -> Self:
        self._dev = open_device(port=self._port)
        return self

    def __exit__(self, *args: object) -> None:
        if self._dev is not None:
            self._dev.close()
            self._dev = None

    def reset_encoder(self) -> None:
        self._dev.write(reg.SubsystemReset, 0b01)

    def read_sample(self) -> Sample:
        enc = int(self._dev.read(reg.EncoderMeasRaw).payload)
        torque = int(self._dev.read(reg.TorqueSensorRaw).payload)
        return Sample(time.perf_counter(), enc, torque)
