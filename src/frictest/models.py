"""Plain data containers shared across modules."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Sample:
    t: float            # seconds, monotonic
    encoder: int        # raw encoder ticks (uint32)
    torque_raw: int | None  # raw torque sensor (int16); None if no sensor


@dataclass
class Trial:
    index: int
    t: np.ndarray          # s, starting at 0
    encoder: np.ndarray    # raw ticks, uint32
    torque_raw: np.ndarray | None    # int16; None if no torque sensor


@dataclass(frozen=True)
class TrialResult:
    index: int
    slope_rev_s2: float        # linear fit of velocity vs time (negative = decelerating)
    r2_linear: float
    peak_velocity_rev_s: float
    duration_s: float
    torque_mean_raw: float
    torque_std_raw: float
