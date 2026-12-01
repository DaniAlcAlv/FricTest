"""Hardware interface: anything that can report encoder + torque readings."""
from typing import Protocol, Self

from ..models import Sample


class WheelSensor(Protocol):
    has_torque: bool
    brake_capable: bool   # True if set_brake() may be called (requires explicit opt-in)

    def __enter__(self) -> Self: ...
    def __exit__(self, *args: object) -> None: ...
    def info(self) -> dict: ...
    def read_sample(self) -> Sample: ...

    def set_brake(self, setpoint_raw: int) -> None:
        """Command the brake. Raises unless the backend was opened with brake use allowed."""
        ...
