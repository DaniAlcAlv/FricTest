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
    post_stop_s: float = 1.0             # keep recording this long at rest after the stop (rest torque)
    # Waiting for a push never gives up (the brake is safe on a still wheel); it only reminds the
    # operator, with a beep, every this many seconds. Ctrl+C stops the run.
    push_reminder_s: float = 30.0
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
    # Reading at zero torque. The ADC is 12-bit midscale-offset (0-4095) and bipolar: counts move
    # up or down with the sign of the torque. Braking's sign depends on which way the wheel turns;
    # a hanging mass's on which side it hangs.
    #
    # This pins the ZERO ONLY, not the scale: counts-per-N*m is set by the amplifier gain and
    # comes from `calibrate-torque` (docs/calibration.md section 1). Do not divide
    # torque_full_scale_nm by 2048.
    torque_zero_count: float = 2048.0    # assembly-doc nominal; r0 is fitted, never assumed
    # The ONLY overload limit, in raw counts, used everywhere the torque is watched (self-test,
    # torque and brake calibrations, wheel comparison): outside it the brake is released and the
    # run stops. About +/-100% of full scale at the measured k (~1500 counts per FS); the sensor
    # is destroyed at 150%. In counts, so it needs no calibration to be armed, and it counts the
    # assembly pre-stress with its sign. It is polled (~10 ms), so the backstop is the board's
    # firmware interlock (EnableTorqueLimit, on whenever the brake can be driven): it cuts the brake
    # when its filtered raw torque leaves 100-3995 counts (~+/-130% of FS), checked every 1 ms --
    # RAW_TORQUE_SENSOR_MIN/MAX in harp.device.treadmill-driver firmware/inc/config.h.
    torque_safe_interval: tuple[float, float] = (500.0, 3500.0)
    # Unloaded reading outside this window means the mount is pre-stressed (assembly doc p.9/p.11).
    torque_zero_abs: tuple[float, float] = (1500.0, 2500.0)
    # Hard gate applied at the START of a calibration: bolting the mount up leaves real static
    # torque on the sensor. Beyond this from torque_zero_count the rig must be reassembled.
    torque_zero_max_deviation_raw: float = 500.0
    check_brake_setpoints_raw: tuple[int, ...] = (0, 4000, 8000)   # gentle self-test sweep
    check_spin_s: float = 5.0            # how long to watch a hand-spun wheel
    check_countdown_s: float = 3.0       # time to get a hand on the wheel before recording starts
    # One self-overwriting line showing the live torque and wheel speed under every command
    # (live.py). False turns it off; prompts are then plain input().
    live_display: bool = True
    torque_safe_overload_fs: float = 1.5     # datasheet "Safe Overload: 150% of R.O." -- destruction above
    # The heaviest mass is set by what the brake can HOLD at cal_hold_setpoint_raw, not by the
    # sensor (docs/calibration.md section 7, "Mass limits"). 50 g would cover the whole brake
    # sweep; the default stops at 35 g until the 24000 hold is tested with 50 g.
    cal_masses_kg: tuple[float, ...] = (0.010, 0.020, 0.035)
    cal_settle_s: float = 1.5            # wait after changing the load before averaging
    cal_average_s: float = 2.0           # averaging window per point
    # Acceptance is set by what the MASSES can explain, not by what the sensor could do with
    # perfect masses (docs/calibration.md section 3). Lower cal_mass_tolerance_frac if the masses
    # are weighed; the nonlinearity limit scales with it.
    cal_mass_tolerance_frac: float = 0.05
    cal_sensor_nonlinearity_pct: float = 0.1   # RTS datasheet, of rated output
    cal_min_r2: float = 0.995
    cal_max_hysteresis_pct: float = 2.0      # of full scale
    # Brake driver setpoint -> coil current: electronics, no masses involved, so a strict threshold.
    driver_min_r2: float = 0.999
    # Brake setpoint that holds the wheel during static points. It sets only the brake's capacity:
    # a held mass loads the sensor with m*g*R whatever the setpoint. On the test rig this
    # extrapolates to ~54-57 mN*m, enough for 50 g. Clamped to brake_max_setpoint_raw.
    cal_hold_setpoint_raw: int = 24000
    # A loaded point whose deflection is off by more than this fraction of what the points so far
    # predict did not load the sensor -- e.g. a mass that slipped and came to rest on the floor,
    # leaving a still wheel that the encoder check cannot catch.
    cal_max_point_deviation_frac: float = 0.25
    cal_retakes: int = 1                 # times the operator is offered to redo a discarded point

    # --- Brake calibration (Placid Industries B1, 0.6-16 oz-in; see docs/datasheets/) ---
    brake_rated_torque_nm: float = 0.1130    # 16 oz-in at 100% rated coil current
    brake_setpoints_raw: tuple[int, ...] = (0, 4000, 8000, 12000, 16000)
    # Setpoint at the B1's 100% rated coil current (0.13 A, 12 V coil), from the driver board's
    # design (github.com/AllenNeuralDynamics/harp.device.treadmill-driver, HW 0.2.1 / FW 0.1.3):
    # a linear current sink, i = V_dac / 16 (0.08 ohm sense x INA180A4 gain 200), with the LTC2641
    # DAC spanning the full 16-bit register at ~3.3 V. So 65535 ~ 0.20 A and 0.13 A ~ 41,300-41,700.
    # The 2026-12-01 sweep confirms the scale: the board's own current read-back (12-bit ADS7049,
    # same sense chain) gave 0.0623 counts per setpoint count against 0.0625 predicted. Not
    # confirmed: the exact DAC/ADC reference (+/-1%), and that the fitted brake is the 12 V B1
    # (the board README names a B5ZD). The 12 V supply limits an 87 ohm coil to ~138 mA (~106% of
    # rated, setpoint ~43,800), so the hardware itself saturates near rated current.
    brake_rated_setpoint_raw: int = 41500
    # Safe coil current, as a fraction of rated. Every setpoint write is clamped to it (~24,900).
    # This is sized for the BRAKE, not the torque sensor: on the test rig a wheel driven to slip at
    # this setpoint puts ~106-121% of rated through it. That is past rated but under the 150% safe
    # overload, and under the firmware interlock's ~130%, so torque_safe_interval is what stops it
    # (docs/calibration.md section 7).
    brake_safe_current_fraction: float = 0.60
    # Every increase of the setpoint is ramped over this time, never stepped (hardware/base.py,
    # ramp_brake). Releases are immediate. 0 disables the ramp.
    brake_ramp_s: float = 0.5
    brake_ramp_step_s: float = 0.02      # one setpoint write per step: ~25 writes per ramp
    # A driven brake must draw at least this many current counts per setpoint count, or the sweep
    # stops. The board gives ~0.0623 (measured 2026-12-01); a third of that leaves wide margin.
    brake_min_current_per_setpoint: float = 0.02
    brake_settle_s: float = 0.3         # dwell after changing the setpoint (datasheet response: 8 ms)
    brake_cooldown_s: float = 1.0        # zero-current dwell between points (demagnetise, cool)
    # Before any brake sweep, take the brake once through the same setpoints, up and back, with one
    # unrecorded push each. Remanence makes the brake depend on its history: on 2026-12-02 the
    # first rising leg after a rest read 35% under the falling one at 8000, and the brake-off
    # decay rose 29% across the first sweep, then held. Conditioning puts every measured leg on the
    # same history. False skips it.
    brake_conditioning: bool = True
    brake_min_speed_rev_s: float = 0.3   # only average torque above this speed (running, not breakaway)
    brake_speed_residual_tol: float = 0.1    # torque swing vs speed, as a fraction of FS
    # The B1 datasheet publishes SEPARATE rising and falling torque-vs-current curves, so remanence
    # is large and expected -- far above the sensor's own 0.1% hysteresis. This threshold tests
    # that the zero-current dwell protocol is working, not that the brake is hysteresis-free.
    brake_max_hysteresis_pct: float = 8.0    # of sensor full scale
    brake_linear_tol_fraction_fs: float = 0.02   # residual band defining the usable linear region
    brake_max_heat_w: float = 3.5        # datasheet: 3.5 slip watts continuous, case max 160 F

    # --- Spin-down brake calibration (no masses, no torque sensor; docs/calibration.md section 5) ---
    # Brake torque from the change in coast-down deceleration: tau_b = J * 2pi * (alpha_u - alpha_0).
    # Absolute scale needs the wheel inertia J; curve shape, knee and hysteresis do not.
    # Wheel properties from the CAD model, in SI units (converted from lb*mm^2: x 4.5359237e-7).
    # The rest of the rotating assembly (shaft, brake rotor, encoder disc) adds ~0.02% and is
    # ignored (B1 datasheet).
    wheel_mass_kg: float = 0.125
    wheel_volume_m3: float = 135228.18249e-9             # 135228.18249 mm^3
    # Mass moments of inertia about the CAD axes (kg*m^2). Lyy ~= Lzz, so X is the wheel's
    # symmetry (spin) axis and Lxx is the inertia the coast-down sees.
    wheel_inertia_kg_m2: float = 1412.65 * 4.5359237e-7      # spin-axis J used by spin-down (1 lb·mm² = 4.5359237×10⁻⁷ kg·m²)
    # Second wheel for compare-wheels, same units. Default for --inertia-b; None means the flag
    # is required. The 1450 here is a placeholder: set it from the second wheel's CAD model.
    wheel_b_inertia_kg_m2: float | None = 1620 * 4.5359237e-7
    spindown_repeats: int = 2            # coast-downs averaged per setpoint
    spindown_min_r2: float = 0.98        # a coast-down that is not straight is not a clean decay
    # The brake-off baseline drifts during a sweep (finding F7), and a baseline at each end
    # cannot tell drift from scatter, so re-run brake-off every N setpoints and fit the drift out.
    spindown_baseline_every: int = 2
    # Drift across the sweep, as a fraction of the brake-off decay itself. Above this the sweep
    # is not self-consistent and the fit cannot repair it (docs/calibration.md section 5).
    spindown_max_baseline_drift_frac: float = 0.10
    # Fit every coast-down over the SAME speed band, so sweep direction and speed cannot be
    # confounded -- otherwise remanence and speed dependence are inseparable (finding F8).
    spindown_speed_window_rev_s: tuple[float, float] = (0.5, 2.0)
    spindown_max_speed_mismatch_rev_s: float = 0.25   # up-vs-down mean speed gap worth warning on
    # Assumption 12: the rig behaves the same whichever way the wheel turns. Speeds are absolute
    # values and pushes are by hand, so a sweep that mixes directions silently averages the two.
    warn_on_mixed_direction: bool = True
    # --- Nominal torque-sensor scale: no masses (docs/calibration.md section 1) ---
    # k = full scale / (rated output * chain gain * ADC counts). The rated output is the average
    # of RTS-10 calibration certificates at 10 in-oz; one unit differs from it by ~5%. The chain
    # gain is G * V_exc / V_ref of the board's amplifier and ADC. No document gives it: 256 is
    # inferred from the test rig, where k = 4.73e-5 (encoder-verified twice) and its certificate
    # (1.4252 mV/V) need 255.8. Change it here once the board's schematic confirms it.
    torque_rated_output_mv_per_v: float = 1.36
    torque_chain_gain: float = 256.0
    torque_adc_counts: int = 4096        # 12-bit

    # --- characterize: the ROUTINE per-wheel check (README "Characterize a wheel") ---
    # Pushes with the brake off, then at each setpoint, with brake-off pushes spread through the
    # sequence so drift is subtracted (F7). Each push gives its torque from the encoder,
    # tau = J * 2pi * |slope|, and, with a sensor, k_nominal * (coasting - rest reading).
    characterize_brake_off_pushes: int = 4
    characterize_setpoints_raw: tuple[int, ...] = (6000, 12000)   # () = brake-off only
    characterize_repeats: int = 3            # pushes per braked setpoint
    characterize_rest_s: float = 0.5         # still-wheel reading before each push: its zero
    # The rest reading is retaken if the wheel turns during it (a push before the beep): with the
    # brake on, a moving or held wheel loads the sensor and the zero lands near the coast level.
    characterize_rest_max_move_ticks: int = 2
    characterize_rest_retakes: int = 3
    # Second zero: the stopped wheel at the end of each push's own trace, after its stop has rung
    # out (braked stops ring at ~70 counts SD for ~0.2 s). Where it and the rest reading differ by
    # more than the tolerance, the tail is used (12-04 runs: good pushes agree within 4 counts; a
    # disturbed rest was off by 46-281).
    characterize_tail_skip_s: float = 0.2
    characterize_zero_tol_raw: float = 10.0
    characterize_min_r2: float = 0.98        # every decay straight = constant (Coulomb) friction
    characterize_max_cv_pct: float = 5.0     # brake-off scatter; a good wheel shows ~3%
    # Brake-only torque scatter per setpoint. The brake repeats less well than the bearing: ~3%
    # at 8000-12000 on the test rig, ~8% at 4000.
    characterize_brake_max_cv_pct: float = 10.0
    # Drift across the run is reported, not failed: with few pushes it is mostly noise. Drift that
    # repeats in the same direction means the bearing is still settling or warming.
    characterize_warn_trend_pct: float = 5.0
    # Expected friction for this wheel type [mN*m], or None. Set it once from a few good wheels;
    # it is what turns "the numbers look fine" into "this wheel is like the others".
    characterize_friction_range_mnm: tuple[float, float] | None = None

    # --- compare-wheels: validate the CAD inertias dynamically (docs/calibration.md section 6)
    # Swapping in a wheel of known, different J and repeating the brake-difference measurement
    # tests J_b/J_a against CAD. It gives no absolute scale -- the sensor is not involved -- but
    # it is the only check that puts a number on "is the CAD model right about this wheel?".
    wheel_compare_setpoints_raw: tuple[int, ...] = (8000, 12000, 16000)
    wheel_compare_tol_pct: float = 3.0   # simulation: ~1.1% resolvable at 10 repeats per point
    # Cross-check between the two methods (fit of sensor torque against measured deceleration).
    compare_min_shape_r2: float = 0.99   # scale-free: do both methods see the same curve?
    compare_max_inertia_ratio: float = 2.0   # beyond this, the geometric J estimate was way off

    @property
    def torque_k_nominal_nm_per_count(self) -> float:
        """Sensor scale from the datasheet: ~4.95e-5 N*m/count at the defaults."""
        return self.torque_full_scale_nm / (self.torque_rated_output_mv_per_v * 1e-3
                                            * self.torque_chain_gain * self.torque_adc_counts)

    @property
    def brake_max_setpoint_raw(self) -> int:
        """Hard clamp on every BrakeCurrentSetPoint write: the safe fraction of rated current."""
        return int(self.brake_rated_setpoint_raw * self.brake_safe_current_fraction)
