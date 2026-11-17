"""Hardware interface: anything that can report encoder + torque readings."""
from typing import Protocol, Self

from ..models import Sample


class WheelSensor(Protocol):
    has_torque: bool

    def __enter__(self) -> Self: ...
    def __exit__(self, *args: object) -> None: ...
    def read_sample(self) -> Sample: ...
