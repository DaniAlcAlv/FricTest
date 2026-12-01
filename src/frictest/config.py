"""All tunable parameters in one place."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Config:
    # Hardware
    port: str = "auto"                # "auto" = probe USB serial ports for the treadmill WhoAmI
    # CUI/Same Sky AMT102-V encoder: 2048 PPR factory DIP setting, x4 quadrature = 8192 counts/rev.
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

    # --- Torque sensor calibration (see docs/calibration.md) ---
    # Radius at which the calibration string leaves the wheel. MEASURE THIS: run a tape around the
    # wheel where the string will sit, read circumference C, use R = C / (2*pi). Radius dominates
    # the error budget. Default from the BOM rubber surface (495 mm circumference), excluding
    # rubber thickness -- a cross-check, not a substitute for measuring.
    load_radius_m: float = 0.0788
    gravity_m_s2: float = 9.80665
    # Sensor full scale: Transducer Techniques RTS-10 = 10 in-oz (datasheet, docs/datasheets/).
    torque_full_scale_nm: float = 0.0706155   # 10 in-oz
    # Reading at zero torque. The ADC is 12-bit midscale-offset (0-4095, ~2048 unloaded) and
    # bipolar: counts move up or down with the sign of the torque. On this rig braking torque
    # drives them DOWN.
    #
    # This pins the ZERO ONLY. It says nothing about counts-per-N*m, which is set by the
    # amplifier gain and is documented nowhere -- 2048 counts is half the ADC range, NOT the
    # rated full scale. Do not divide torque_full_scale_nm by 2048 to get a scale factor; the
    # answer can be off by 3x. The scale comes from `calibrate-torque` with known masses, and
    # until that exists no raw reading can be converted to N*m at all.
    torque_zero_count: float = 2048.0    # assembly-doc nominal; r0 is fitted, never assumed
    # Assembly acceptance window for the unloaded reading (assembly doc p.9/p.11): 2000-2096 after
    # a good build, and never outside 1500-2500 -- outside that the mount is pre-stressed.
    torque_zero_accept: tuple[float, float] = (2000.0, 2096.0)
    torque_zero_abs: tuple[float, float] = (1500.0, 2500.0)
    # Hard gate applied at the START of a calibration, wider than the assembly window above.
    # Bolting the mount up always leaves some static torque on the sensor -- over-tightened
    # screws leave a lot -- and that torque is REAL: the RTS-10's rating is on the total torque
    # through it, so a pre-stressed mount has already spent part of the budget before the brake
    # does anything. Inside this band we derate the brake ceiling by the measured offset
    # (see calibration.safe_torque_limit_nm); outside it, the rig must be reassembled.
    torque_zero_max_deviation_raw: float = 500.0
    check_brake_setpoints_raw: tuple[int, ...] = (0, 2000, 4000, 6000)   # gentle self-test sweep
    check_spin_s: float = 5.0            # how long to watch a hand-spun wheel
    torque_safety_fraction_fs: float = 0.8   # refuse loads beyond this fraction of full scale
    torque_safe_overload_fs: float = 1.5     # datasheet "Safe Overload: 150% of R.O." -- destruction above
    cal_masses_kg: tuple[float, ...] = (0.005, 0.010, 0.020, 0.035, 0.050)
    cal_settle_s: float = 1.5            # wait after changing the load before averaging
    cal_average_s: float = 2.0           # averaging window per point
    cal_min_r2: float = 0.999
    cal_max_nonlinearity_pct: float = 1.0    # of full scale
    cal_max_hysteresis_pct: float = 2.0      # of full scale
    cal_hold_setpoint_raw: int = 20000   # brake setpoint used to hold the wheel during static points

    # --- Brake calibration (Placid Industries B1, 0.6-16 oz-in; see docs/datasheets/) ---
    brake_rated_torque_nm: float = 0.1130    # 16 oz-in at 100% rated coil current
    brake_setpoints_raw: tuple[int, ...] = (0, 4000, 8000, 12000, 16000, 20000)
    brake_max_setpoint_raw: int = 24000  # hard clamp on any BrakeCurrentSetPoint write
    brake_safety_fraction_fs: float = 0.7    # abort a sweep above this fraction of sensor full scale
    brake_settle_s: float = 0.3          # dwell after changing the setpoint (datasheet response: 8 ms)
    brake_cooldown_s: float = 1.0        # zero-current dwell between points (demagnetise, cool)
    brake_min_speed_rev_s: float = 0.3   # only average torque above this speed (running, not breakaway)
    brake_speed_residual_tol: float = 0.1    # torque swing vs speed, as a fraction of FS
    # The B1 datasheet publishes SEPARATE rising and falling torque-vs-current curves, so remanence
    # is large and expected -- far above the sensor's own 0.1% hysteresis. This threshold tests
    # that the zero-current dwell protocol is working, not that the brake is hysteresis-free.
    brake_max_hysteresis_pct: float = 8.0    # of sensor full scale
    brake_linear_tol_fraction_fs: float = 0.02   # residual band defining the usable linear region
    brake_max_heat_w: float = 3.5        # datasheet: 3.5 slip watts continuous, case max 160 F

    # --- Spin-down brake calibration (no masses, no torque sensor; docs/calibration.md section 9) ---
    # Brake torque from the change in coast-down deceleration: tau_b = J * 2pi * (alpha_u - alpha_0).
    # Absolute scale needs the wheel inertia J; curve shape, knee and hysteresis do not.
    # Measured on the bench, 2026-11-30: the wheel alone. The coast-down inertia belongs to the
    # whole rotating assembly (hub, shaft, encoder disc, brake rotor), so J from this is a floor.
    # Wheel properties from the CAD model, in SI units (converted from lb*mm^2: x 4.5359237e-7).
    wheel_mass_kg: float = 0.125
    wheel_volume_m3: float = 135228.18249e-9             # 135228.18249 mm^3
    # Mass moments of inertia about the CAD axes (kg*m^2). Lyy ~= Lzz, so X is the wheel's
    # symmetry (spin) axis and Lxx is the inertia the coast-down sees.
    wheel_inertia_kg_m2: float = 1412.65 * 4.5359237e-7      # spin-axis J used by spin-down (1 lb·mm² = 4.5359237×10⁻⁷ kg·m²)
    spindown_repeats: int = 2            # coast-downs averaged per setpoint
    spindown_min_r2: float = 0.98        # a coast-down that is not straight is not a clean decay
    # Assumption 10 says nothing but the brake changes between the paired coast-downs. On the
    # 2026-11-30 sweep it did: the brake-off baseline moved 1.13 mN*m over 116 s, which is ~108%
    # of the whole friction torque being measured. One baseline at each end cannot distinguish
    # drift from scatter, so re-run brake-off every N setpoints and fit the drift out.
    spindown_baseline_every: int = 2
    # Drift across the sweep, as a fraction of the brake-off decay itself. Above this the sweep
    # is not self-consistent and the fit cannot repair it (docs/calibration.md section 9).
    spindown_max_baseline_drift_frac: float = 0.10
    # Fit every coast-down over the SAME speed band, so direction and speed cannot be confounded.
    # On that same sweep the descending points ran 24% faster than the ascending ones, which makes
    # remanence hysteresis and speed dependence inseparable (assumptions 6 and 8).
    spindown_speed_window_rev_s: tuple[float, float] = (0.5, 2.0)
    spindown_max_speed_mismatch_rev_s: float = 0.25   # up-vs-down mean speed gap worth warning on
    # Assumption 12: the rig behaves the same whichever way the wheel turns. Every speed here is
    # an absolute value and the operator pushes by hand, so direction is neither controlled nor,
    # until now, recorded -- the assumption was invisible rather than tested. Bearing drag, brake
    # drag and the reaction sensor's sign can all differ by direction. Mixing directions within
    # one sweep silently averages the two.
    warn_on_mixed_direction: bool = True
    # --- compare-wheels: validate the CAD inertias dynamically (docs/calibration.md section 10)
    # Swapping in a wheel of known, different J and repeating the brake-difference measurement
    # tests J_b/J_a against CAD. It gives no absolute scale -- the sensor is not involved -- but
    # it is the only check that puts a number on "is the CAD model right about this wheel?".
    wheel_compare_setpoints_raw: tuple[int, ...] = (0, 8000, 12000, 16000)
    wheel_compare_tol_pct: float = 3.0   # simulation: ~1.1% resolvable at 10 repeats per point
    # Cross-check between the two methods (fit of sensor torque against measured deceleration).
    compare_min_shape_r2: float = 0.99   # scale-free: do both methods see the same curve?
    compare_max_inertia_ratio: float = 2.0   # beyond this, the geometric J estimate was way off
