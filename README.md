# FricTest

Measure the friction of a wheel from the slope of its velocity decay, using the
[treadmill-driver](https://github.com/AllenNeuralDynamics/harp.device.treadmill-driver) Harp board.

## How it works

1. Connects to the treadmill board over Harp serial.
2. Beeps when ready; push the wheel once and let it coast to a stop.
3. Repeats for a configurable number of trials.
4. Fits the decay of each trial and reports the slope plus supporting data
   (slope change across trials, trial-to-trial variability, torque sensor drift).

Per trial: a linear fit of speed vs. time gives the slope (`slope_rev_s2`) and R2. Recording continues 2 s after the wheel stops, and torque is reported as mean +/- SD during the spin and at rest (`stopped` column in `trial_N.csv`).

## Setup

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -e ".[dev]"
```

## Usage

| Command | What it does | Needs |
| --- | --- | --- |
| `frictest run` | Friction measurement (the default; `frictest --trials 5` still works) | nothing |
| `frictest check` | Weight-free hardware self-test | nothing |
| `frictest calibrate-torque` | Raw counts -> N·m | known masses, `--allow-brake` |
| `frictest calibrate-brake` | Setpoint -> N·m curve | `--allow-brake`; a torque calibration *or* `--method spindown` |
| `frictest compare-wheels` | Validates the CAD inertia of two wheels against the rig's own dynamics | a second wheel with a known CAD `J`, `--allow-brake` |

```powershell
frictest --trials 5                    # real board, port auto-detected
frictest --port COM3                   # explicit port
frictest --simulate --trials 3         # no hardware needed
frictest --torque off                  # force "no torque sensor" (default: auto-detect)
frictest --help                        # or: frictest <subcommand> --help
```

> `--simulate` always writes under `<out>/sim`, never beside real data. Calibration commands save
> their result to the top of the output directory, where the next run picks it up 

**Recommended order on a new or reassembled rig:** `check` -> `calibrate-torque` ->
`calibrate-brake` -> `run`. `compare-wheels` is optional and independent: it needs no masses and
no torque calibration, so it can be run at any point to check the CAD inertia.

### Hardware self-test (no masses needed)

Checks everything that can be verified without calibration weights. Run it before trusting a
calibration, and after any reassembly.

```powershell
frictest check                   # read-only: identity, sensor zero, brake at rest, encoder
frictest check --allow-brake     # also tests brake drive, driver linearity, clamp and release
frictest check --simulate        # smoke test, no hardware
```

It verifies the unloaded torque reading against the **assembly acceptance window** (2000–2096
counts, never outside 1500–2500): a reading outside that means the structure was bolted up with
built-in torque, which biases every later measurement. It also confirms the sensor is actually
live — a real strain-gauge bridge is never perfectly still, so a silent reading means it is
unplugged. Exits non-zero if anything fails.

What it cannot check is the absolute torque scale; that needs a known mass.

### Calibration

Turns raw counts into newton-metres, and the brake setpoint into a known torque. The theory and
every assumption behind these are in [docs/calibration.md](docs/calibration.md) — **read section 7
before hanging any mass.**

```powershell
frictest calibrate-torque --allow-brake --radius-mm 78.8 --masses-g 5 10 20 35 50
frictest calibrate-brake  --allow-brake          # needs a torque calibration first
frictest calibrate-torque --simulate --allow-brake   # dry run, no hardware
```

Both commands drive the brake, which is why they require `--allow-brake`. Per the datasheets in
[docs/datasheets/](docs/datasheets/), the brake (Placid B1, 16 oz-in = 0.113 N·m at full current)
outranges the torque sensor (RTS-10, 10 in-oz = 0.0706 N·m) by 1.6×, and at full current exceeds
even the sensor's 150 % safe overload — so full-scale brake current would destroy the sensor.
The firmware `EnableTorqueLimit` interlock is kept on, sweeps abort at
`brake_safety_fraction_fs` of full scale **less the assembly pre-stress**, setpoints are clamped,
and the brake is released on exit including on error.

Every calibration begins by measuring the unloaded reading. Beyond
`torque_zero_max_deviation_raw` (±500 counts) it refuses to run and asks for the wheel to be
reassembled. Within it, that static torque is subtracted from the brake ceiling, because the
sensor is rated on the *total* torque crossing it — a pre-stressed mount has already spent part
of the budget before the brake does anything. The offset does **not** bias the measurements
themselves: every torque figure here is a difference, so a constant pedestal cancels.

> Converting counts to N·m needs the amplifier gain, which only `calibrate-torque` can supply.
> `torque_zero_count` (2048) fixes the *zero*, not the scale — see
> [docs/calibration.md](docs/calibration.md) §1. Without that calibration the abort threshold
> cannot be expressed in N·m and the sweep runs unguarded; it says so at the top of the run.

**The torque sensor is a *reaction* sensor in the brake's ground path.** A hanging mass only loads
it while the brake holds the wheel, so `calibrate-torque` energises the brake and rejects any point
where the encoder moved. The sequence is zero → ascending masses → zero → descending masses → zero,
which tests linearity, hysteresis and zero drift rather than just computing a slope. Each fit
returns an explicit PASS/FAIL verdict with the reasons.

`calibrate-brake` returns a **curve**, not just a constant. The B1's published torque-vs-current
response is convex across the whole range this rig can reach (the sensor's safety limit is hit at
~67% of rated current, below where the brake straightens out), so a single straight-line gain is
wrong by roughly 100%. The fit reports the lowest-degree curve that works, plus the local gain and
the setpoint window where that gain is valid. `torque_at()` and `setpoint_for_torque()` make the
brake usable as a commanded torque source; the latter refuses any torque that would overload the
sensor. It also checks remanence (avoided by dropping to zero current before every point, per the
datasheet's own advice) and slip power against the brake's 3.5 W continuous rating.

#### Two independent routes to the brake curve

`calibrate-brake` can measure brake torque two ways, and `--method both` runs each over the same
sweep and cross-checks them.

```powershell
frictest calibrate-brake --allow-brake --method static      # default: read off the torque sensor
frictest calibrate-brake --allow-brake --method spindown
frictest calibrate-brake --allow-brake --method both        # run both, and measure J
```

| | `static` | `spindown` |
| --- | --- | --- |
| Measures torque by | reading the reaction sensor while the brake slips | the change in coast-down deceleration, `τ_b = J·2π·Δslope` |
| Instruments used | strain gauge + ADC + mounting | encoder only |
| Needs | a torque calibration (so, masses) | the wheel inertia `J`, for absolute units only |
| Sees residual drag | yes, as the fit intercept | **no** — the brake-off run is subtracted, so it cancels |
| Fails if | the sensor zero drifted, the mount is pre-stressed, the gain is wrong | `J` is wrong, or something other than the brake changed between runs |

The spin-down route needs **no masses and no torque sensor**, so it is the one that works today.
Curve shape — convexity, the saturation knee, hysteresis, speed dependence — comes out of the
slope differences alone and does not depend on `J` at all; `J` only sets the absolute scale, and
the default is the CAD value in `config.py` (`wheel_inertia_kg_m2` = 6.408e-4 kg·m², from Lxx = 1412.648 lb·mm² about the spin axis; mass 125 g, volume 135228.18 mm³). Override with `--inertia`.

`--method both` is the interesting one: the sensor's torque and the measured deceleration are
related by a single unknown constant, so regressing one on the other **measures `J`** — no
estimate needed — and the intercept recovers the bearing drag the spin-down method discards. The
`R²` of that regression is scale-free, so it tests whether both methods agree on the shape of the
curve without either having to be right about its scale. Theory in
[docs/calibration.md](docs/calibration.md) section 9.

Results are written to `<name>_calibration.json` in the session folder and to
`data/<name>_calibration.json` as the current calibration.

### Checking the wheel inertia (no masses, no torque sensor)

```powershell
frictest compare-wheels --allow-brake --inertia-b 1.28e-3 `
                        --mass-b-g 260 --label-b "heavy aluminium rim"
```

Wheel A comes from the config block (`wheel_inertia_kg_m2`, `wheel_mass_kg`), overridable with
`--inertia-a`. Wheel B is given entirely on the command line, because it is a comparison target
rather than a property of the rig.

**`--inertia-b` cannot be derived from a weight.** `J` depends on how the mass is distributed,
not how much there is (§3), so it has to come from CAD or a direct measurement. `--mass-b-g` and
`--label-b` are optional and take no part in the arithmetic: they are recorded so the saved
result says *which* wheels were compared, and they let the run sanity-check the inertia through
`J/(m R²)` — between 0.5 (solid disc) and 1.0 (thin rim) for any real wheel. A decimal slip in
`--inertia-b` is then reported as a typo instead of being blamed on CAD. Add `--radius-b-mm` if
the second wheel is a different diameter; it too is only used for that check.

Everything physical this project reports depends on the wheel's moment of inertia `J`, which
currently comes from CAD and has never been measured. Fit a second wheel of known — and
preferably quite different — `J`, and the rig measures the ratio for itself. With the brake
torque the same for both wheels:

```
(J_a + J_fixed) · Δα_a(u)  =  τ_b(u)  =  (J_b + J_fixed) · Δα_b(u)
          ⇒   J_b / J_a  ≈  Δα_a(u) / Δα_b(u)
```

```
Wheel A (wheel A (config)):
  J (CAD):             0.00064077 kg*m^2   [125.0 g, J/(m R^2) = 0.83]
Wheel B (heavy aluminium rim):
  J (CAD):             0.00128 kg*m^2      [260.0 g, J/(m R^2) = 0.79]
Ratio J_b/J_a  CAD:      1.9976
Ratio J_b/J_a  measured: 1.9970 +/- 0.0033 (0.0% from CAD)
Verdict:                 PASS
```

Each wheel's own brake-off run is subtracted inside its own block, so **the friction term cancels
per wheel**. A heavier wheel loads the bearing harder and drags more; none of that reaches the
result. That is what makes comparing wheels of different mass legitimate.

Blocks run A, B, A, B… rather than all of A then all of B, because `τ_b(u)` being equal across
blocks is the method's load-bearing assumption — grouping would let brake drift pose as an
inertia difference, which is the very thing being measured. `--blocks` trades wheel swaps against
that risk.

**It measures a ratio, nothing absolute.** The torque sensor takes no part, so this does not
produce `k` and is no substitute for `calibrate-torque`. It resolves roughly **1 %** at 10
repeats per setpoint (`wheel_compare_tol_pct` defaults to 3 %), which is enough to catch a CAD
model that is wrong about a wheel. You need CAD for the second wheel to the same standard as the
first, or a disagreement will not tell you which of the two is at fault. See
[docs/calibration.md](docs/calibration.md) §10, including why the fixed rotating inertia
(brake rotor, shaft, encoder) is deliberately not fitted.

Torque sensor: auto-detected at start (noise and rail check); if absent, torque is not recorded (no CSV column, `n/a` in the summary). Register access is read-only. At start the brake load current is read; if it is non-zero the tool asks for permission before writing 0 to `BrakeCurrentSetPoint`, and aborts if the brake still appears active. Physical disconnection can't be detected.

Each session is saved under `data/<timestamp>/` (`session.json` with computer name and board
identification, `config.json`, `trial_N.csv` with encoder,
torque and brake current per sample, `results.csv`,
`summary.csv`, `decay.png`). Tests: `pytest`.

## Layout

| Module | Responsibility |
| --- | --- |
| `config.py` | All tunable parameters (`Config`) |
| `models.py` | Data containers (`Sample`, `Trial`, `TrialResult`) |
| `hardware/` | `WheelSensor` interface; `HarpTreadmill` (real; registers loaded from `device.yml`, synced from the treadmill-driver repo) and `SimulatedWheel` |
| `acquisition.py` | Waits for a push, records until the wheel stops |
| `analysis.py` | Pure functions: encoder -> velocity -> fits -> summary |
| `calibration.py` | Pure functions: calibration models, fits and validity checks |
| `selftest.py` | Weight-free hardware checks (`frictest check`) |
| `storage.py` | `Store` interface, `CsvStore` implementation |
| `report.py` | Console output and plots |
| `cli.py` | Wires everything together |

Extending: add a hardware backend by implementing `WheelSensor`; add a database by
implementing `Store`; add metrics in `analysis.py` only.

## Roadmap

- [ ] Improved data visualization
- [ ] Database storage (backend to be defined; implement `Store`)
- [ ] Validate on the real board: run `frictest check`, then tune the thresholds in `Config`
      (especially `torque_zero_accept` and `torque_min_std_raw`) to what the rig actually reads
- [ ] Spin-down brake calibration on the real rig (`--method spindown`) — possible **now**, no masses
- [ ] First real torque calibration (blocked on calibration masses; 5–50 g). The nominal ceiling
      is **73 g**, but the mount carries a confirmed ~292-count pre-stress, and the sensor is
      rated on the *total* torque crossing it — so the real ceiling is lower, and how much lower
      depends on `k`, which is what this calibration produces. The run bootstraps it: it fits a
      provisional `k` after two points and refuses any mass the measured pre-stress makes unsafe
- [ ] Re-seat the torque sensor mount. 292 counts is **6x outside the assembly acceptance window**
      (2000–2096). It biases nothing — every result here is a difference — but it spends sensor
      budget before the brake applies any, and re-torquing is the cheapest headroom available
- [ ] Confirm which way a hanging mass moves the reading. It must match the direction the brake
      drives it (down, on this rig), or `k` is fitted over a span of counts the rig never uses
- [ ] Set `brake_max_setpoint_raw` from `setpoint_for_torque(safe_torque_limit_nm)` once the first
      real brake calibration exists, so the clamp reflects the measured curve rather than a guess
- [ ] Report friction in N·m: take the wheel inertia from `--method both`
      (or `calibration.inertia_kg_m2`) and apply it in `analysis.py`
- [ ] Run `compare-wheels` against a second wheel to validate the CAD inertia to ~1%. Every
      physical number here scales with `J`, and `J` is currently CAD-only
