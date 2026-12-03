"""Hardware interface: anything that can report encoder + torque readings."""
import math
import time
from collections.abc import Callable
from typing import Protocol, Self

from ..models import Sample


class WheelSensor(Protocol):
    has_torque: bool
    brake_capable: bool   # True if set_brake() may be called (requires explicit opt-in)

    def __enter__(self) -> Self: ...
    def __exit__(self, *args: object) -> None: ...
    def info(self) -> dict: ...
    def read_sample(self) -> Sample: ...

    def set_brake(self, setpoint_raw: int, on_step: Callable[[], object] | None = None) -> None:
        """Command the brake, ramping any increase (see ramp_brake).

        Raises unless the backend was opened with brake use allowed.
        """
        ...


def ramp_brake(write: Callable[[int], None], start: int, target: int, ramp_s: float,
               step_s: float, on_step: Callable[[], object] | None = None) -> None:
    """Move the brake setpoint from `start` to `target`, gradually if it is an increase.

    An increase is spread over `ramp_s` seconds in steps of about `step_s`, so the brake never
    steps up into a loaded or moving wheel. A decrease is written at once: releasing is the safe
    direction, and every safety cut depends on it being immediate.

    `on_step` runs after every intermediate write (a torque check, say). If it -- or a write --
    raises, the brake is released at once and the exception propagates.
    """
    if target <= start or ramp_s <= 0:
        write(target)
        return
    n = max(1, math.ceil(ramp_s / step_s))
    t0 = time.perf_counter()
    try:
        for k in range(1, n + 1):
            write(round(start + (target - start) * k / n))
            if k == n:
                break
            if on_step is not None:
                on_step()
            # Pace against the start, so slow writes or checks do not stretch the ramp.
            time.sleep(max(0.0, t0 + k * ramp_s / n - time.perf_counter()))
    except BaseException:
        try:
            write(0)
        except Exception:
            pass
        raise
