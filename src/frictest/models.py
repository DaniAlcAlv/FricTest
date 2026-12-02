"""Plain data containers shared across modules."""
from dataclasses import dataclass

import numpy as np


def tick_delta(a, b):
    """Wrap-safe encoder difference b - a for uint32 ticks (scalars or arrays)."""
    return (np.asarray(b, np.int64) - np.asarray(a, np.int64) + 2**31) % 2**32 - 2**31


@dataclass(frozen=True)
class Sample:
    t: float                # seconds, monotonic
    encoder: int            # raw encoder ticks (uint32)
    torque_raw: int | None  # raw torque sensor (int16); None if no sensor
    brake_current_raw: int  # raw TorqueLoadCurrent (int16)


@dataclass
class Trial:
    index: int
    t: np.ndarray                  # s, starting at 0
    encoder: np.ndarray            # raw ticks, uint32
    torque_raw: np.ndarray | None  # int16; None if no torque sensor
    stop_index: int                # first sample with the wheel stopped; [:stop] spin, [stop:] rest
    brake_current_raw: np.ndarray | None = None  # int16


@dataclass(frozen=True)
class TrialResult:
    index: int
    slope_rev_s2: float  # linear fit of velocity vs time (negative = decelerating)
    r2_linear: float
    peak_velocity_rev_s: float
    duration_s: float    # push to stop
    torque_spin_mean_raw: float
    torque_spin_std_raw: float
    torque_rest_mean_raw: float
    torque_rest_std_raw: float
    brake_current_mean_raw: float
    brake_current_std_raw: float
    # +1 / -1: which way the wheel turned. Every speed in this project is an absolute value, so
    # nothing downstream uses this -- it is recorded so assumption A5 can be tested at all.
    direction: int = 0
