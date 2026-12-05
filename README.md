# FricTest

Measure the friction of a wheel from the slope of its velocity decay, using the
[treadmill-driver](https://github.com/AllenNeuralDynamics/harp.device.treadmill-driver) Harp board.

## How it works

Push the wheel and let it coast. With constant (Coulomb) friction the speed falls in a straight
line, and Newton's law for rotation turns its slope into a torque:

```
τ_friction = J · 2π · |slope|        J = the wheel's inertia (CAD), slope in rev/s²
```

So the routine measurement needs only the encoder and the wheel's CAD inertia: no masses, no
calibration. The tool beeps, you push, it records until the wheel stops, fits the decay from the
speed peak on, and repeats. `frictest characterize` takes a series of such pushes, brake-off and
braked, and turns each into a torque twice: from the encoder slope and `J`, and from the torque
sensor with a nominal `k` (the RTS-10 certificate average, 1.36 mV/V, through a gain chain of
256). It ends with a PASS/FAIL verdict.

The rig also has a reaction torque sensor (RTS-10) and a magnetic particle brake (Placid B1). The
sensor is used to validate the method and to calibrate the brake, for rigs that use the brake as
an experimental load.

### What has been proved, and what has not

Test runs on the real rig from 2026-11-30 to 2026-12-03 checked every assumption. In short:

| | |
| --- | --- |
| **Confirmed** | Friction is constant (decays straight, R² 0.988–0.998, independent of launch speed); the measurement repeats (CV 2.6–3.6 %, two runs within 2.8 %); the CAD `J` agrees with the rig's own dynamics to a few % (1.004× CAD on 2026-12-03, two wheels within 1.9 %); `k` ≈ 4.73 × 10⁻⁵ from the encoder twice and the sensor certificate; brake torque is speed-independent; the brake driver is linear |
| **Found wrong, fixed** | The push leaked into braked fits; the brake-off baseline drifted; the overload guard was one-sided; a mass on the floor was fitted as a valid point; 50 g exceeds the brake's hold; a rested brake reads low (F9); a setpoint can be accepted while the coil draws no current (F10) |
| **Open** | Why the sensor sees only 64–70 % of the friction (A1; so friction is taken from the encoder); the "35 g" mass is 12–14 % heavy (A10); rotation direction has never been varied; the mouse's own load is argued small, not measured |

The full list is [docs/calibration.md](docs/calibration.md) §8: each assumption with the
measurement that would falsify it, each finding with how the procedures account for it, and which
procedures are valid on this rig today.

## Setup

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -e ".[dev]"
```

## Usage

| Command | What it does | Needs |
| --- | --- | --- |
| **`frictest characterize`** | **Routine, per wheel:** health check, pushes brake-off and at two brake setpoints, torque in mN·m from the encoder and the sensor, PASS/FAIL | nothing (the wheel's CAD `J`, the sensor's nominal `k`) |
| `frictest run` | Raw coast-down trials in rev/s² (the default; `frictest --trials 5` still works) | nothing |
| `frictest check` | Weight-free hardware self-test, brake included (gentle setpoints) | nothing |
| `frictest calibrate-torque` | Raw counts -> N·m | known masses |
| `frictest calibrate-brake` | Setpoint -> N·m curve | a torque calibration *or* `--method spindown` |
| `frictest compare-wheels` | Validates the CAD inertia of two wheels against the rig's own dynamics | a second wheel with a known CAD `J` |

```powershell
frictest --trials 5                    # real board, port auto-detected
frictest --port COM3                   # explicit port
frictest --simulate --trials 3         # no hardware needed
frictest --torque off                  # force "no torque sensor" (default: auto-detect)
frictest --help                        # or: frictest <subcommand> --help
```

> `--simulate` always writes under `<out>/sim`, never beside real data. Calibration commands save
> their result to the top of the output directory, where the next run picks it up.

### Characterize a wheel (the routine)

This is all a regular calibration needs: about ten pushes, a few minutes, no masses.

```powershell
frictest characterize --label rig3-wheelA                     # 4 brake-off + 6000 and 12000 x 3
frictest characterize --label rig3-wheelA --condition         # condition the brake first (F9)
frictest characterize --setpoints none                        # brake-off only (4 pushes)
frictest characterize --inertia 9.1e-4 --expect-mnm 1.4 1.9   # another wheel type, with its band
```

**The sequence.** The default order is `0 0 | 6000 ×3 | 0 | 12000 ×3 | 0`:
- brake-off pushes open the sequence, and one follows each setpoint, so the bearing's drift is
  fitted and subtracted at each braked push's own time (F7);
- each level change drops the brake to zero for `brake_cooldown_s`, then ramps it up;
- `--brake-off-pushes`, `--setpoints` and `--repeats` change it.

`--condition` first takes the brake once through the setpoints, up and back, with one unrecorded
push each. It is off by default; use it on a brake that has rested, whose first rising leg reads
low (F9).

**Each push, in torque by two routes:**

| | Encoder | Torque sensor |
| --- | --- | --- |
| Formula | `J · 2π · \|slope\|` | `k · \|coasting − rest\|` |
| Measures | everything that retards the wheel | what crosses the sensor |
| Scale from | the wheel's CAD `J` | nominal `k` = 4.95 × 10⁻⁵ N·m/count |

- **The sensor's zero is each push's own rest reading:** `characterize_rest_s` with the wheel
  still, in that push's brake state, taken before the beep so no hand is on the wheel.
  - If the wheel moves more than `characterize_rest_max_move_ticks` (peak to peak) during it,
    the reading is retaken after the wheel settles, up to `characterize_rest_retakes` times.
  - **Fallback: the stopped tail.** Each push also gives a second zero: the still wheel at the end
    of its own trace, once its stop has rung out (`characterize_tail_skip_s`). If the rest
    reading was on a moving wheel, or is more than `characterize_zero_tol_raw` counts from the
    tail, the tail is used. The run says so, per push and in the notes.
- **Nominal `k` is 10 in·oz at 1.36 mV/V**, the average of RTS-10 certificates, through a gain
  chain of 256 (`torque_rated_output_mv_per_v`, `torque_chain_gain`). One sensor can differ from
  the average by about 5 %. A mass calibration, if the rig has a valid one, is printed alongside
  but not used (docs/calibration.md §1).
- **Braked pushes are also given brake-only**, minus the brake-off value at that time.

**The table.** One row per setpoint: coil current, the encoder and sensor totals, the brake-only
torques, sensor ÷ encoder, the CV and the worst R².
- **Brake-off, sensor ÷ encoder is the share of the friction the sensor sees.** It was about two
  thirds on the test rig (A1), so a low brake-off ratio is expected, not a fault.
- **Braked rows compare brake-only torque**, which crosses the sensor in full. They should sit
  near 1, within the ±5 % of the nominal `k`.

**The verdict fails only on what makes the encoder numbers wrong:**
- a decay that is not straight (`characterize_min_r2`);
- brake-off pushes that disagree (`characterize_max_cv_pct`, 5 %);
- brake-only torques that disagree at a setpoint (`characterize_brake_max_cv_pct`, 10 %);
- fewer than 3 brake-off pushes;
- friction outside `--expect-mnm`.

The sensor never fails it. Drift across the run and mixed push directions are reported, not
failed. Set `--expect-mnm` (or `characterize_friction_range_mnm`) once from a few good wheels of
a type. Without it, PASS means the measurement is sound, not that the wheel is like the others.

**Output** in the session folder, named `<date>_<time>_<label>` when `--label` is given (the
label is also in `session.json`, `characterization.json` and both plot titles):
- `characterization.json`: the levels, every push and the verdict;
- `characterization_pushes.csv`: one row per push;
- `characterization.png`: torque per push and per setpoint;
- `characterization_trace.csv`: every sample of the run, start to end, one file. Columns: time,
  push number (0 = conditioning), setpoint, phase, encoder, torque, coil current. Phases:
  `condition`, `zero`, `ramp`, `settle`, `rest`, `wait`, `push`, and `coast` for the samples
  behind the fit and the coasting mean;
- `characterization_trace.png`: the whole run, torque, wheel speed and coil current against
  time, with the phases shaded, each push's zero marked, and its coasting mean as an orange
  bar labelled with counts above the zero.

An aborted run still writes the trace CSV and plot up to where it stopped.

If the run is stopped, `characterization.json` keeps the pushes taken so far.

**Safety:** the brake is driven only when setpoints are given. The overload guard
(`torque_safe_interval`) is armed whenever a sensor is connected. 12000 is under half the
setpoint clamp (24,900).

---

### Validation (once per rig design, or when `characterize` looks wrong)

Everything below tests the *method* rather than a wheel. It is how the assumptions in
[docs/calibration.md](docs/calibration.md) were checked, and it only needs repeating after a
redesign, a reassembly of the sensor mount, or a result that `characterize` cannot explain.

**Order:** `check` -> `calibrate-torque` -> `calibrate-brake --method both`. `compare-wheels` is
independent: it needs no masses and no torque calibration.

### Hardware self-test (no masses needed)

Checks everything that can be verified without calibration weights. Run it before trusting a
calibration, and after any reassembly.

```powershell
frictest check                   # identity, sensor zero, brake at rest, encoder, and the brake:
                                 # drive, driver linearity, clamp and release (gentle setpoints)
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
frictest calibrate-torque --radius-mm 78.8   # 10, 20, 35 g; --masses-g for others
frictest calibrate-brake                 # needs a torque calibration first
frictest calibrate-torque --simulate          # dry run, no hardware
```

Both commands drive the brake. Per the datasheets in
[docs/datasheets/](docs/datasheets/), the brake (Placid B1, 16 oz-in = 0.113 N·m at full current)
outranges the torque sensor (RTS-10, 10 in-oz = 0.0706 N·m) by 1.6×, and at full current exceeds
even the sensor's 150 % safe overload. The brake only sets a capacity (the sensor sees the
applied torque, up to that capacity), so a stationary wheel is safe, but driving the wheel against
a full-current brake would destroy the sensor.
The firmware `EnableTorqueLimit` interlock is kept on. `check`, every calibration and
`compare-wheels` release the brake and stop when the reading leaves `torque_safe_interval`
(500–3500 counts, about ±100 % of full scale). Every setpoint is clamped to
`brake_safe_current_fraction` (60 %) of the B1's rated current (setpoint ≈ 41,500, from the
driver board's design), i.e. 24,900. That clamp protects the brake, not the sensor, which relies on
the interval and on the firmware interlock (100–3995 counts). Every setpoint increase is ramped
over `brake_ramp_s` (0.5 s), with the torque checked between steps; releases are immediate. The
brake is released on exit, including on error.

Every calibration begins by measuring the unloaded reading. Beyond
`torque_zero_max_deviation_raw` (±500 counts) it refuses to run and asks for the wheel to be
reassembled. The safe interval is in absolute counts, so it already counts that static torque
*with its sign*. The offset does not bias the brake measurements themselves: those are
differences, so a constant pedestal cancels.

> Converting counts to N·m needs the amplifier gain. A measured `k` comes only from
> `calibrate-torque`; `characterize` uses the nominal `k` (±5 % per sensor). `torque_zero_count`
> (2048) fixes the *zero*, not the scale — see [docs/calibration.md](docs/calibration.md) §1. The
> overload guard is in counts, so it works without any calibration; only its N·m equivalent is
> unknown.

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
frictest calibrate-brake --method static      # default: read off the torque sensor
frictest calibrate-brake --method spindown
frictest calibrate-brake --method both        # run both, and measure J
```

| | `static` | `spindown` |
| --- | --- | --- |
| Measures torque by | reading the reaction sensor while the brake slips | the change in coast-down deceleration, `τ_b = J·2π·Δslope` |
| Instruments used | strain gauge + ADC + mounting | encoder only |
| Needs | a torque calibration (so, masses) | the wheel inertia `J`, for absolute units only |
| Sees residual drag | yes, as the fit intercept | **no** — the brake-off run is subtracted, so it cancels |
| Fails if | the sensor zero drifted, the mount is pre-stressed, the gain is wrong | `J` is wrong, or something other than the brake changed between runs |

The spin-down route needs **no masses and no torque sensor**, which is why it is the one to
use for each brake rig. Curve shape — convexity, the saturation knee, hysteresis, speed dependence — comes out of the
slope differences alone and does not depend on `J` at all; `J` only sets the absolute scale, and
the default is the CAD value in `config.py` (`wheel_inertia_kg_m2` = 6.408e-4 kg·m², from Lxx = 1412.648 lb·mm² about the spin axis; mass 125 g, volume 135228.18 mm³). Override with `--inertia`.

`--method both` is the cross-check: the sensor's torque and the measured deceleration are related
by a single constant, so regressing one on the other gives `J` **in units of the sensor's `k`**.
Spin-down and sensor together can only ever fix the ratio `J / k`; one absolute has to come from
the masses or from CAD. The `R²` of that regression is scale-free, so it tests whether both
methods agree on the shape of the curve without either having to be right about its scale.
Theory in [docs/calibration.md](docs/calibration.md) §5.

Results are written to `<name>_calibration.json` in the session folder and to
`data/<name>_calibration.json` as the current calibration.

### Checking the wheel inertia (no masses, no torque sensor)

```powershell
frictest compare-wheels --inertia-b 1.28e-3 `
                        --mass-b-g 260 --label-b "heavy aluminium rim"
```

Wheel A comes from the config block (`wheel_inertia_kg_m2`, `wheel_mass_kg`), overridable with
`--inertia-a`. Wheel B's inertia defaults to `wheel_b_inertia_kg_m2` in `config.py`, overridable
with `--inertia-b`; if you set it to `None`, the flag is required. Its mass, radius and label stay
on the command line.

At each swap prompt the brake is off and you may unplug the wheel from the board to change the
rim. After Enter, the run checks that the sensor reads a sane zero again before going on. The
first mount is followed by five unrecorded conditioning pushes, which settle the brake's
remanence. Result on the test rig: docs/calibration.md §6.

**`--inertia-b` cannot be derived from a weight.** `J` depends on how the mass is distributed,
not how much there is (§3), so it has to come from CAD or a direct measurement. `--mass-b-g` and
`--label-b` are optional and take no part in the arithmetic: they are recorded so the saved
result says *which* wheels were compared, and they let the run sanity-check the inertia through
`J/(m R²)` — between 0.5 (solid disc) and 1.0 (thin rim) for any real wheel. A decimal slip in
`--inertia-b` is then reported as a typo instead of being blamed on CAD. Add `--radius-b-mm` if
the second wheel is a different diameter; it too is only used for that check.

Everything physical this project reports depends on the wheel's moment of inertia `J`, which
comes from CAD. The rig has checked it to a few % (1.004× CAD on 2026-12-03, and this two-wheel
comparison within 1.9 %). Fit a
second wheel of known — and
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
[docs/calibration.md](docs/calibration.md) §6, including why the fixed rotating inertia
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
| `analysis.py` | Pure functions: encoder -> velocity -> fits -> summary, and the `characterize` verdict |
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
- [x] Validate on the real board: two full test batteries, 2026-12-01; thresholds retuned to them
- [x] Confirm the push-phase fix on the rig: on 2026-12-03 spin-down ÷ static was 0.99–1.07 at
      setpoints 4000–16000, where it used to fall to 0.65 (finding F6)
- [x] First real torque calibration (2026-12-01): `k ≈ 4.73e-5 N·m/count` from 5–20 g, reproduced
      to 1.3 % in two runs. 50 g exceeded the brake's 38 mN·m hold at 20000 and slipped. The hold
      is now 24000; it held 35 g on 2026-12-03. 50 g can be added again with `--masses-g` (the
      default is 10–35 g); not yet run
- [ ] Optional, for better than ±5 % on `k`: weigh every calibration load as hung (hanger and
      string included), pass the measured values to `--masses-g`, and lower
      `cal_mass_tolerance_frac` to match. The "35 g" load acted like 36.7–39.5 g (12-01) and
      39.2–40.0 g (12-03)
- [ ] Settle why the sensor misses part of the friction (docs/calibration.md assumption A1). On
      2026-12-02 it saw 64 % (0.83 of 1.30 mN·m), a constant ≈ 0.5 mN·m shortfall, while brake
      torque matched the encoder within ±4 % (§6). Run five trials pushing one way and five the
      other: that tells a locked-in stiction from a bypass or dead band, and tests direction (A5).
      If a shortfall survives, free every cable on the live side and repeat
- [x] Cross-check the sensor against the encoder: on 2026-12-02, 72 coast-downs were linear
      (R² 0.998) with implied `k` 4.77–4.85 × 10⁻⁵, within 1–3 % of the mass-calibrated 4.73 ×
      10⁻⁵. So CAD `J` and `k` agree independently
- [ ] **Idea — single-mass "pendulum" torque calibration.** Hang one mass from a pin at a known
      CAD radius `r`; torque is `m·g·r·sin(θ − θ₀)` with θ from the encoder and θ₀ fitted.
      Pulsing the brake lets gravity step the wheel from horizontal toward the bottom on each
      side, so one run gives dense points in **both torque signs** with no re-hanging. Notes: it
      only produces the unloading branch; it stalls where the torque equals static friction
      (which measures breakaway friction for free); a mass-off pass is needed to subtract wheel
      imbalance; `m·g·r` must stay under the hold torque
- [x] Re-seat the torque sensor mount. It was ~320 counts off, **far outside the assembly
      acceptance window** (2000–2096); after re-seating on 2026-12-02 the zero sits at +16 to +50
      counts. The friction shortfall (A1) remained, so the old pre-stress alone does not explain it
- [x] Hang the masses on the side that loads the sensor in the same sign as the measurement. A
      mass's sign depends only on which side it hangs; braking's depends on which way the wheel
      turns. On 2026-12-01 both drove the counts **down** (masses on the usual side, every push
      in direction +1), so `k` was fitted over the counts the measurements use
- [ ] Calibrate the other sign too: hang the masses on the opposite side (counts go up) and
      compare `k`. Untested so far, and needed before pushing the wheel the other way, which
      puts braking on that side of zero (assumption A5). The single-mass idea above gives both
      signs in one run
- [x] Check `brake_max_setpoint_raw` against the measured brake curve: at the 24,900 clamp a
      driven wheel reaches ≈ 106–121 % of rated, over rated but under the 150 % safe overload, so
      the live torque guard is what stops it (docs/calibration.md §7, "Setting the setpoint
      ceiling")
- [ ] Measure the coil current at one setpoint to confirm `brake_rated_setpoint_raw` (41,500)
      and that the fitted brake is the 12 V B1
- [x] Report friction in N·m: `frictest characterize` (encoder with the CAD `J`, and the sensor
      with the nominal `k`)
- [ ] Set `characterize_friction_range_mnm` from a few good wheels of each type
- [x] Run `compare-wheels` against a second wheel: on 2026-12-02 J_B/J_A came out 1.1255 against
      CAD 1.1468 (−1.9 %, within the 3 % limit), so the two CAD models agree to ~2 %
      (docs/calibration.md §6). The absolute `J` came out 1.004× CAD on 2026-12-03 (§5)
