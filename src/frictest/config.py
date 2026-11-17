"""All tunable parameters in one place."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Config:
    # Hardware
    port: str = "auto"                # "auto" = probe USB serial ports for the treadmill WhoAmI
    # CUI/Same Sky AMT10 encoder: 2048 PPR factory DIP setting, x4 quadrature = 8192 counts/rev.
    # If the DIP switches are changed, set this to 4 * PPR.
    ticks_per_rev: int = 8192
    brake_current_tolerance_raw: int = 15  # |TorqueLoadCurrent| above this at zero setpoint = brake active
    torque_probe_samples: int = 50        # readings used to detect a plugged-in torque sensor
    torque_min_std_raw: float = 0.5       # a connected sensor shows at least this much noise
    # Acquisition
    sample_period_s: float = 0.010       # fixed sampling period (10 ms = 100 Hz)
    n_trials: int = 3
    start_threshold_rev_s: float = 1   # speed that counts as "wheel was pushed"
    stop_hold_s: float = 0.5             # wheel counts as stopped if it moved
    stop_max_ticks: int = 3              #   at most this many ticks over this window
    post_stop_s: float = 2.0             # keep recording this long at rest after the stop (rest torque)
    push_timeout_s: float = 30.0
    max_trial_s: float = 60.0
    # Analysis
    fit_min_rev_s: float = 0.1           # ignore the noisy low-speed tail when fitting
    smooth_window_s: float = 0.1
    # Output
    output_dir: str = "data"
