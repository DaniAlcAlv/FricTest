# Calibration: theory and assumptions

> **Not the routine.** Characterizing a wheel needs none of the calibrations here:
> `frictest characterize` takes torque from the encoder and the wheel's CAD inertia, and from the
> sensor with a nominal `k` (RTS-10 certificate average, §1), with no masses (README, §2). This document is the *validation* behind that shortcut.

How FricTest turns encoder counts into a friction torque, raw sensor counts into newton-metres, and
the brake setpoint into a known torque. Two kinds of statement run through it:

- **Assumptions (A1–A14)** are what a procedure takes for granted. Each comes with the measurement
  that would falsify it, and a status: confirmed, open, or safe by argument.
- **Findings (F1–F10)** are things the rig's data showed, usually by proving an earlier assumption
  false. A finding is no longer assumed; it is a fact the procedure must account for, and each
  says how it does.

Values measured on the one test rig are kept apart from the hardware constants, and each finding
says whether it is general or specific to that rig. §8 collects both and states which procedures
are valid today. `src/frictest/` implements these models and reports these checks. Mechanical details 
come from the assembly instructions (0326-AIND Wheel Assembly), capacities from `docs/datasheets/` 
(Transducer Techniques RTS, Placid Industries B1, CUI AMT10).

### Hardware constants

From the datasheets and the design: the same on every rig built from these parts.

| Quantity | Value | Source |
| --- | --- | --- |
| Torque sensor capacity (RTS-10) | **10 in-oz = 0.0706 N·m** | RTS sheet |
| Sensor safe overload | **150 % of rated** = 0.106 N·m | RTS sheet |
| Sensor rated output | 1.5 mV/V nominal at 10 VDC; one certified unit 1.4252 (CW) / 1.4023 (CCW) mV/V | RTS sheet; calibration certificate (§1) |
| Sensor nonlinearity / hysteresis | 0.1 % / 0.1 % of rated output (certified unit: ≤ 0.02 % / ≤ 0.03 % FS) | RTS sheet; certificate |
| Sensor temp. effect on zero | 0.005 % of R.O. per °F | RTS sheet |
| Sensor zero | ≈ 2048 counts (12-bit ADC midscale); assembly acceptance 2000–2096 | assembly doc |
| Brake rated torque (Placid B1) | **16 oz-in = 0.113 N·m** at 100 % rated current; convex response, separate rising and falling curves | B1 sheet |
| Brake coil (12 V version) | 87 Ω, 0.13 A at 100 % | B1 sheet |
| Brake continuous slip power | **3.5 W**, case max 160 °F | B1 sheet |
| Encoder | AMT102-V, 2048 PPR × 4 = 8192 counts/rev | AMT10 sheet |
| Wheel radius | ≈ 78.8 mm (495 mm circumference) | BOM; **measure it** |
| Wheel inertia `J` | **6.41 × 10⁻⁴ kg·m²** (1412.65 lb·mm²), mass 125 g | CAD, for this wheel design |

> **The brake outranges the sensor by 1.6×** (16 vs 10 oz-in). At 100 % current it exceeds even
> the sensor's 150 % safe overload. This drives every safety measure in §7.

### Measured on the test rig

One wheel assembly: a sweep on 2026-11-30, two test batteries on 2026-12-01, the `compare-wheels`
runs on 2026-12-02, and a mass calibration and `calibrate-brake --method both` on 2026-12-03. These can differ
between assemblies, or have not been checked on another, so **measure them on each rig rather
than reuse them.** Where they appear below they illustrate the method; the code measures its own.

| Quantity | Test rig | Varies with | Measured by |
| --- | --- | --- | --- |
| Sensor scale `k` | 4.3–4.75 × 10⁻⁵ N·m/count (the spread is one suspect mass, A10). Derived numbers below use 4.73. Against the encoder and CAD J on 2026-12-02: **4.77–4.85 × 10⁻⁵** (§6). A 2026-12-02 mass calibration gave 3.69 × 10⁻⁵; it failed on hysteresis and disagrees with that cross-check by 23 %, so it is not used. A 2026-12-03 mass calibration gave 4.17 × 10⁻⁵ from curved points (A10); the same day's static/spin-down comparison puts it at 4.73 × 10⁻⁵, and the sensor certificate with a gain of 256 gives 4.725 × 10⁻⁵ (§1), so it is not used either | sensor and amplifier | `calibrate-torque`; cross-checked by `compare-wheels` traces, `calibrate-brake --method both` and the certificate |
| Mount pre-stress | +311 to +326 counts ≈ 15 mN·m, outside the assembly band (F2). After re-seating on 2026-12-02: +16 to +50 counts | each assembly; changes on re-seating | `check` |
| Brake hold at setpoint 20000 | ≈ 38 mN·m (F4) | each brake unit | `calibrate-brake` |
| Setpoint for 100 % rated current | ≈ 41,500 from the driver board's design (16 V/A sense loop, full-scale ≈ 0.20 A), confirmed by its current read-back (§7) | driver board | coil current with a meter |
| Wheel friction, brake off | 1.60–1.64 mN·m (12-01, two runs), 1.30 (12-02), 1.88 (12-03): it varies by day | each wheel and bearing | `characterize` |

---

## 1. The rig: what each instrument measures

The **encoder** counts the wheel's rotation. It has no gain to drift, no zero to shift and no mount
to pre-stress, which is why the routine measurement uses it alone.

The **RTS-10** is a *reaction* torque sensor: it does not rotate, and measures the torque
transmitted between the two structures it is bolted between.

```
wheel  →  brake shaft  →  brake rotor
                            ‖  (magnetic particle coupling)
                          brake stator / body
                            ↓
          brake adapter → bearing support plate + encoder case
                            ↓
                         RTS-10  ←── measures the torque crossing here
                            ↓
          torque sensor rear support → base plate → ground
```

**A1 — Every retarding torque on the wheel crosses the sensor.** The shaft runs in the 35 mm
roller bearing on the sensor's *live* side, so the sensor should see brake drag plus bearing
friction. **Contradicted for friction:** the sensor sees 64–70 % of it, a constant ≈ 0.5 mN·m
missing (2026-12-02 and 12-03, §6, §5). It holds for brake torque, which crosses in full. The
cause is open (§8).

**A static load reaches the sensor only if the wheel is held.** The brake must be energised to hold
the weight, so that its torque crosses the sensor. The setpoint only supplies capacity: in
equilibrium the sensor reads `m·g·R` whatever it is set to.

### Signal conventions

The `Torque` register is **midscale-offset**: ≈ 2048 counts at zero torque. The ADC is 12-bit and
bipolar. On the test rig braking drives counts *down* in wheel direction +1, the way every push so
far has gone, and the masses hung on the side that does the same. The other torque sign has
never been calibrated (A5).

**F1 — 2048 fixes the zero, not the scale.** *General.* Counts-per-N·m is set by the amplifier
gain, which no document records, so `torque_full_scale_nm / 2048` is **not** a scale factor. On the
test rig it was 27 % wrong.
*Accounted for:* a measured `k` comes only from `calibrate-torque` (§3). `characterize` uses the
nominal `k` below (±5 % per sensor). The overload guard (§7) is in counts, so it needs no `k`.

**What the sensor's calibration certificate says about `k`.** The certificate in
`docs/datasheets/` (serial 460265, 2024-08-21; *not confirmed to be the test rig's unit*) gives the
bridge output at 10 in·oz = 0.07062 N·m:

| Direction | Output at 10 in·oz | S, per N·m | Nonlinearity / hysteresis |
| --- | --- | --- | --- |
| Clockwise | 1.4252 mV/V | 20.18 mV/V | 0.01 / −0.03 % FS |
| Counter-clockwise | −1.4023 mV/V | 19.86 mV/V | −0.02 / 0.01 % FS |

The counts follow from the board's analog chain:

```
k = V_ref / (4096 · S · V_exc · G)        [N·m/count]
```

Here V_exc is the bridge excitation, G the amplifier gain and V_ref the ADC reference. No document
records them (F1), so the certificate can't give `k` by itself. It can test the measured one:
- **The chain implies a round gain.** k = 4.73 × 10⁻⁵ with the clockwise S needs
  G · V_exc / V_ref = **255.8**, almost exactly 256. That is the kind of gain a designer picks:
  256 with a ratiometric reference (V_ref = V_exc), or 128 with twice the reference.
- **Taking it as 256 gives k = 4.725 × 10⁻⁵ clockwise and 4.80 × 10⁻⁵ counter-clockwise.** That
  matches the encoder routes: 4.77–4.85 × 10⁻⁵ against CAD J on 2026-12-02 (§6), and 4.73 × 10⁻⁵
  from the static/spin-down comparison on 2026-12-03. The latter's implied J was 0.89 × CAD with the
  day's mass calibration (4.17 × 10⁻⁵) and becomes 1.004 × CAD at 4.73 × 10⁻⁵.
- **The two directions differ by 1.6 %.** If this is the rig's unit, `k` differs by that much
  between the two torque signs (A5).
- **The sensor is far more linear than the mass calibrations.** The certificate's nonlinearity is
  0.01–0.02 % FS. The 2026-12-03 mass run bent by about 30 % in local slope, so that bend comes
  from the loads, not the sensor (A6, A10).

*Limits:* the datasheet's nominal output is 1.5 mV/V, and this unit is 5–6.5 % below it, so
another RTS-10 can differ by about 5 %. With the rig's own certificate (match the serial on the
label) and the board's gain, excitation and reference from its schematic or firmware, this would
give `k` with no masses at all.

**F2 — A mount can be pre-stressed well outside the assembly band.** *Test rig.* At rest its sensor
reads ≈ 2359–2374, so ≈ 15 mN·m is bolted in, against an acceptance band of 2000–2096. Pre-stress
spends sensor budget before the brake applies any, and makes the two rotation directions unequal:
one way braking opposes it, the other way it adds.
*Accounted for, on any rig:* `r₀` is always fitted. The overload guard `torque_safe_interval` is in
absolute counts, so pre-stress counts with its sign, and calibrations refuse a zero more than
`torque_zero_max_deviation_raw` (500 counts) from 2048. The safety margins in §7 are worked out for
that limit. *Remedy on the test rig:* re-seat the mount.

---

## 2. Friction: the routine measurement

```
τ_friction = J · 2π · |slope|        [N·m]        slope in rev/s²
```

`characterize` takes a series of pushes: 4 brake-off and 3 at each of setpoints 6000 and 12000,
in the order `0 0 | 6000 ×3 | 0 | 12000 ×3 | 0`, so brake-off runs span the sequence (F7).
Conditioning (F9) is optional, with `--condition`.
- **Fit band:** every coast-down is fitted over the same band as the spin-down calibration
  (`spindown_speed_window_rev_s`, 0.5–2 rev/s), from the speed peak on, so the push is never in
  the fit (F6, F8).
- **Encoder:** each push gives `J · 2π · |slope|`, the total retarding torque. A braked push is
  also given brake-only, minus the brake-off value fitted at that push's time.
- **Sensor:** each push also gives `k_nominal · |coasting − rest|`.
  - The zero is the still-wheel reading in the same brake state, taken just before the beep,
    which avoids F3's zero problem push by push.
  - `k_nominal` = 4.95 × 10⁻⁵: 10 in·oz at 1.36 mV/V (the average of RTS-10 certificates; the
    datasheet's nominal is 1.5), a gain chain of
    256, 4096 counts (§1). It is good to about ±5 % per sensor.

| Verdict | Threshold | Why |
| --- | --- | --- |
| Every decay straight | R² ≥ `characterize_min_r2` (0.98) | A curved decay means the torque is not constant, or the wheel was touched (A2) |
| Brake-off pushes agree | at least 3, CV ≤ `characterize_max_cv_pct` (5 %) | A good wheel shows ~3 %; more means intermittent rubbing or inconsistent pushes |
| Brake-only torques agree, per setpoint | CV ≤ `characterize_brake_max_cv_pct` (10 %) | The brake repeats to ~3 % at 8000–12000 and ~8 % at 4000 (2026-12-03) |
| Like the others of its type | within `--expect-mnm`, if set | Without a band, PASS says the measurement is sound, not that the wheel is normal |
| Sensor ÷ encoder | reported, never failed | Brake-off it is the friction share the sensor sees (A1: 64–70 % at `k` 4.73 × 10⁻⁵, so about 67–73 % at the nominal `k`); braked it should be near 1 within the nominal `k`'s ±5 % |
| Drift across the run | > 5 % is a **note** | With few pushes it is mostly noise; drift that repeats means the bearing is settling or warming, or brake drag (F9) |
| Mixed push directions | a **note** | See A5 |

### What the routine rests on

**A2 — Friction is constant (Coulomb), so a coast-down is a straight line.** **Confirmed:** decays
straight at R² 0.988–0.998, and the slope changes under 5 % across launch speeds within a run
(0.8 % over 1.2× in run 1, 4.3 % over 1.4× in run 2), with no consistent sign. That is one wheel;
`characterize` re-checks straightness on every push of every wheel.

**A3 — The CAD inertia is right.** `J` sets the scale, so friction is only as right as `J`.
**Confirmed to a few %:** the mass-anchored `J` was 0.99× and 1.06× CAD at brake setpoints 4000
and 8000 on 2026-12-01 (9 % lower at the low end of `k`), and `--method both` gave 1.004× CAD at
`k` 4.73 × 10⁻⁵ on 2026-12-03 (§5). A falling-mass measurement of `J` is **rejected**: the
string snatching taut at the end of the drop shock-loads the sensor. `compare-wheels` (§6) is the
optional finer test.

> **Spin-down plus the sensor can only ever fix the ratio `J / k`,** because `k · Δcounts = J · Δα`.
> One absolute must come from outside: the masses, or CAD. Routine use takes `J` from CAD.

**A4 — The mouse adds no meaningful friction.** **Open, argued:** head-fixed and 21–25 g, so the
bearing load is small. Not measured. Test: load the wheel and repeat.

**A5 — The rig behaves the same whichever way the wheel turns.** **Open.** Every speed in the code is
an absolute value, and the wheel is pushed by hand, so direction was never controlled or recorded.
It need not hold: bearing drag can differ by direction, and F2 puts the two directions on opposite
sides of the pre-stress, only one of which was calibrated. A sweep mixing directions averages two
rigs into one curve. `rotation_direction()` now records ±1 on every trial and spin-down point. No
fit uses it, but `characterize` notes mixed pushes, `calibrate-brake` warns, and `compare-wheels`
fails a run whose blocks turned different ways.
*Test:* a block of coast-downs each way, comparing the brake-off slopes. A difference beyond the
2.4–3.6 % trial scatter makes direction part of the procedure.

### Why the sensor can't check the friction (A1, F3)

The sensor should read the same friction during a brake-off coast-down (A1), and since the two
routes share no instrument, agreement would validate both.

**F3 — The sensor's zero is uncertain by about the friction signal.** *Test rig.* The encoder's
1.60 ± 0.06 and 1.64 ± 0.04 mN·m are only **~20 counts** on the sensor, so its share depends on
which reading is taken as zero:

| Zero taken as | Run 1 | Run 2 |
| --- | --- | --- |
| The reading after each trial stops (what `run` reports) | 55–60 % | 57–63 % |
| The static zeros of the torque calibration, minutes earlier | 71–94 % | 96–122 % |

Each range spans `k` = 4.30–4.73 and, for the static zeros, the start and end of that calibration.
The after-stop readings alone spread 13 and 19 counts within a run.
*Accounted for:* friction is measured by the encoder only. The sensor is used for brake torques,
which are hundreds of counts and taken as differences between spinning readings, so 20 counts of
zero barely matters. The brake curve's zero-current intercept is not used as a friction value.

Whether A1 holds is therefore still open. Three candidate explanations, none confirmed:

- **Stiction locks torque in when the wheel stops,** leaving the after-stop reading between the true
  zero and the spinning reading. Every after-stop mean was below the static zero, which fits, and
  on this reading A1 holds. Caveat: the static zeros were taken with the brake holding, minutes
  apart.
- **A parallel load path.** Something on the live side (encoder cable, brake leads, encoder case,
  bearing plate) touches ground and carries torque around the sensor.
- **A dead band in the mount.** Friction in the bolted joint absorbs small torques before the
  element strains.

The 5 g static points read as 4.3–5.1 g, inside the mass tolerance, so they support none of these.
*Test:* the A5 run settles this too. Locked-in stiction flips sign with direction, so the
after-stop readings straddle the true zero and their mean finds it, while a bypass or a dead band
would leave a shortfall both ways. If one survives, free every cable on the live side and repeat.

**Evidence from 2026-12-02: the sensor misses a constant ≈ 0.5 mN·m.** In the `compare-wheels`
traces (§6, "Sensor against encoder"), the encoder gives 1.30 mN·m of brake-off friction on both
wheels and the sensor reads 0.83 mN·m (17.4 counts), a **64 %** share. Brake torques of 5–20
mN·m lie on one line with it. Regressing all 72 coast-downs leaves an intercept of +0.52 mN·m:
torque the encoder sees and the sensor does not, the same at every setpoint.
- **Stiction looks unlikely here.** The zero was the brake-off after-stop reading
  (2079–2083 counts per block), and it matched the session's first zero, 2082, which was taken
  before any spin.
- **That leaves a parallel load path or a dead band.** Both give a constant shortfall, and this
  data cannot tell them apart. The A5 test is still the way to decide.

---

## 3. Torque sensor calibration (`calibrate-torque`)

```
τ = k · (r − r₀)          τ = m · g · R
```

`r` raw reading, `r₀` reading at zero torque, `k` sensitivity. Hanging a known mass at radius `R`
with the brake holding gives a known torque. Finding `k` takes any two points; the calibration's
work is **showing the straight line is justified**.

`g` never matters: 9.80665 m/s² is within 0.3 % anywhere on Earth. **The wheel's own mass creates no
torque**, since its centre of mass sits on the axis; a mass gives a known *force*, which becomes a
torque only at a distance, hence the string at `R`. Wheel mass matters only through `J` (§2).

### Error budget

```
στ/τ = √( (σm/m)² + (σR/R)² )
```

**Today the masses dominate:** unweighed at ±5 %, which sets `k` to ±5 %. Weighed on a 0.1 g scale
a 20 g mass is good to 0.5 %, and `R` takes over at 0.6 % (±0.5 mm on 78.8 mm). Measure `R` with a
tape around the wheel *where the string will sit*, as `R = C / 2π`: circumference is far more
accurate, because 2π divides the error down. The BOM's 495 mm gives ≈ 78.8 mm before the rubber's
thickness, a cross-check rather than a substitute.

### Procedure

1. Energise the brake at `cal_hold_setpoint_raw` (24000) and record a zero.
2. For each mass ascending (default 10, 20, 35 g; add 5 and 50 g with `--masses-g`): hang it, wait `cal_settle_s`, average
   `cal_average_s`, and **verify the encoder did not move**.
3. Repeat descending, recording a zero at the turnaround and at the end.

### Assumptions

**A6 — The sensor is linear.** A bonded strain-gauge bridge is linear to well under 0.1 % while the
material stays elastic, so any nonlinearity is amplifier or ADC. *Test:* the largest single
residual of a least-squares fit; curvature shows as a systematic sign pattern rather than scatter.
**Confirmed within mass tolerance:** 1.88 % FS against a 2.02 % limit (5–35 g run). Smaller bends
cannot be told apart from mass error. The sensor's certificate puts the bridge at ≤ 0.02 % FS
(§1), and the sensor tracks the encoder linearly over the brake's range (R² 0.998), so any bend a
mass run shows is the loads, not the sensor.

**A7 — `r₀` is stable within a session.** Bridges drift with temperature, but there is little heat
and little sensitivity. The 12 V coil takes 1.5 W at rated current, so even a hold at rated current
is small, and on the test rig setpoint 20000 is about 48 % of rated (F5), ≈ 0.35 W; a held mass doesn't slip, so there is no slip heat. At
0.005 % of rated output per °F, a 10 °F rise moves the zero 0.75 count. *Test:* the three zeros.
**Confirmed on the test rig:** they spread 5.7 counts (run 2) and 9.4 (run 1), inside the
acceptance floor. That is not heat: heat would need ≈ 75 °F for 5.7, and run 1's zeros went down
then up, which heating can't do. The cause is unknown.

**A8 — No hysteresis in the load path.** The source would be the bearing, not the transducer:
stiction inside the load path can react part of the applied torque, by an amount that depends on
loading history. *Test:* the largest up/down difference at the same mass. **Confirmed:** 0.97 % FS
against a 2 % limit. This is the most informative diagnostic of the procedure: it bounds how far any
*static* torque measurement on that rig can be trusted.

**A9 — The string is tangential and vertical.** A misalignment θ multiplies torque by `cos θ`:
0.015 % at 1°, 0.4 % at 5°. **Safe by argument:** second order. Align by eye and no further.

**A10 — Each nominal mass is the load actually hung.** **Open beyond ±5 %:** against the 5–20 g
scale, "35 g" acted like 36.7–39.5 g in its four loadings, while `k` from 5–20 g agreed to 1.3 %
across runs. The acceptance criteria tolerate it; weighing the loads as hung (hanger and string
included) is the remedy.

The 2026-12-03 run (0, 10, 20, 35 g, up and down) shows the same thing. Its counts per gram rose
with load: 15.8 for 0–10 g, 17.5 for 10–20 g and 20.6 for 20–35 g, the same on both legs. That
pulled the fit to 4.17 × 10⁻⁵ (R² 0.996, 14.8 counts residual RMS against ±0.9 per point).
Converted at the encoder- and certificate-backed 4.73 × 10⁻⁵ (16.34 counts per g at R = 78.8 mm),
the loads acted like:

| Nominal | Up leg | Down leg |
| --- | --- | --- |
| 10 g | 9.7 g | 9.9 g |
| 20 g | 20.3 g | 21.0 g |
| 35 g | 39.2 g | 40.0 g |

So "35 g" is again 12–14 % heavy, more than the earlier 36.7–39.5 g. Weigh it before the next mass
calibration.

### Findings

**F4 — The brake's hold is finite, and a slip can look like a valid point.** *General; the number
is the test rig's.* At the old 20000 hold the test rig's B1 slipped at ≈ 38 mN·m, so 50 g
(38.6 mN·m) slipped every time. Once it slipped, landed on the floor, and was fitted at the zero
reading (R² 0.31).
*Accounted for:* the encoder check counts motion from the start of settling, so a slip is caught. A
deflection check against the earlier points catches a mass resting on the floor (a still wheel the
encoder can't flag), and offers a retake. A slip ends the climb, since heavier masses would only
slip harder. The hold is now 24000, which extrapolates to ≈ 54–57 mN·m on the test rig and should
hold 50 g with ~40 % margin. *Not yet run.* A mass that takes the reading outside
`torque_safe_interval` stops the run (§7).

### Acceptance

The code returns an explicit `valid` flag plus the list of failures. The thresholds are set by the
**masses**, not by what a perfect sensor could do.

| Criterion | Threshold | Why this number |
| --- | --- | --- |
| Fit `R²` | ≥ 0.995 | With ±5 % masses and ~1 % hanging scatter, a fault-free fit lands at 0.996–0.997 (simulation, 0.1–1st percentile); the old 0.999 failed ~30 % of good runs. 0.995 still fails every simulated 20 % rub (≈ 0.991) and every mass on the floor (≈ 0.4) |
| Max nonlinearity | ≤ `cal_mass_tolerance_frac × τ_max / FS` + 0.1 % (≈ 2.8 % FS for 5–50 g; 2.0 % for 5–35 g) | The largest residual one off-tolerance mass can cause, plus the RTS's 0.1 %. Scales with the heaviest mass, and tightens if the masses are weighed (3 % → ≈ 1.7 % FS). `R²` is what catches a rub |
| Hysteresis (up vs down) | ≤ 2 % FS | The sensor's own is 0.1 %, so anything near 2 % is bearing stiction (A8) |
| Zero return | within max(2 × residual RMS, point noise) | Beyond both floors, `r₀` moved (A7). Both are needed, or very clean residuals would flag ordinary noise as drift |
| Encoder movement | within `stop_max_ticks`, from the start of settling | Creep means the point measured slip torque (F4) |
| Deflection per point | within `cal_max_point_deviation_frac` (25 %) of what earlier points predict | A load that never reached the sensor (F4) |
| `k` uncertainty | ≈ ±`cal_mass_tolerance_frac` | Not pass/fail: passing with 5 % masses gives `k` to ±5 % (simulation, 95 %), no better |

---

## 4. Static brake calibration (`calibrate-brake`)

The commanded quantity is `BrakeCurrentSetPoint` (register 37). Two links reach torque, fitted
separately because they fail differently:

```
i = a · u + b                          (driver: setpoint u to coil current i)
τ_b = curve(i)                         (brake: current to torque, read off the sensor)
```

**The driver** is a current loop reporting its own output, so it should be near perfect (R²
0.99999 measured, `driver_min_r2` 0.999). A deviation means the driver is saturating, the supply
is sagging or the coil is open. Fitting it separately keeps a brake nonlinearity out of the
driver's gain.

**F5 — The brake is convex; it has no single gain.** *General.* The B1 sheet calls torque "proportional to
input current", but its own lower curve is convex at low current (1 oz-in at 20 % of rated, not the
3.2 proportionality predicts) and flattens near 100 %. No 4-point window of it is straight:

| Window (% rated current) | 0–30 % | 20–50 % | 40–70 % | 70–100 % |
| --- | --- | --- | --- | --- |
| Worst deviation from a line (% of span) | 8.8 % | 4.5 % | 4.2 % | 2.4 % |

The straightest part is unreachable: the sensor's safety limit (7 oz-in) is hit at ≈ 67 % of rated
current. One line through the whole response is wrong by roughly 100 % in gain.

The test rig's sweep (setpoints 0–20000) has the lower curve's convex shape, so the convexity is
the part's real law, not an artefact. It is **stronger than the curve, though**. The driver board
puts 100 % rated current at setpoint ≈ 41,500 (§7), so the sweep's top is only ≈ 48 % of rated,
where the datasheet gives ≈ 27 mN·m; the sensor measured ≈ 38.5 mN·m. The curve's shape only lines
up if 100 % is placed at ≈ 32,900. Either this unit gives ≈ 40 % more torque per amp than the
typical curve, or the sensor's `k` reads high. Unresolved. Either way, take the brake's torque from
its calibration, never from the datasheet's current axis.
*Accounted for:* the calibration returns a **curve**, the lowest-degree polynomial (1 → 2 → 3) that
fits within tolerance. `torque_at()` evaluates it and `setpoint_for_torque()` inverts it. A single
gain `k_b` is still reported with the window it is valid over (the longest contiguous straight run;
both ends bend, so searching for a saturation knee alone would fit through the low-current toe).
Nonlinearity is a note, not a failure.

The curve's intercept, the zero-current drag (typically 1–3 % of rated), should be brake plus bearing
drag, but it carries F3's zero uncertainty, so it is not used as a friction value. The saturation
knee is the first setpoint above the linear window, and the gain is never extrapolated past it.

### Assumptions

**A11 — The running torque is what matters, not breakaway.** A held brake reports breakaway torque:
higher, history-dependent, and not what retards a spinning wheel. *By procedure:* every point is
measured during a coast-down, averaged above `brake_min_speed_rev_s`. This is why §3's static
method is valid for the *sensor* and useless for the *brake*.

**A12 — Brake torque is independent of slip speed.** The B1 sheet says so outright: torque comes
from magnetised particle chains, not a velocity-dependent film. The limit is thermal: slip power
`RPM × TORQUE (oz-in) / 1356` against a 3.5 W rating, beyond which the curve shifts. *Test:*
regress torque on speed **within** each coast-down, where current is constant while speed sweeps
the window. (Comparing mean speeds across points fails: every push reaches about the same peak, so
mean speeds differ by a few percent while torques differ several-fold.) **Confirmed:** torque flat
with speed; slip power 0.28 W peak.

**A13 — Remanence is avoided by always approaching from zero current.** Particles keep their
magnetisation, so torque depends on current history: the B1 sheet prints two curves, the lower
approaching from 0 A and the upper from 100 %, 10–20 % of the sensor's full scale apart mid-range.
The procedure drops to zero and dwells before every point, so every measurement sits on the lower
curve. *Test:* with both legs approaching from zero, the up/down gap measures whether the dwell
resets the particles; thermal drift shows instead as a trend with elapsed time. **Confirmed:**
0.64 % FS against an 8 % limit.
**Contradicted on 2026-12-02** (`compare-wheels`, wheel A, first sweep after a rest, 1 s dwell): the
rising leg read 35 % under the falling one at 8000 and 13 % at 12000, and the brake-off decay rose
29 % across the sweep, mostly straight after the 16000 point, then held. A 1 s dwell does not reset
the brake from a rested state. *Mitigation:* every brake sweep now starts with an unrecorded
conditioning pass through the same setpoints, up and back (`brake_conditioning`), so every
measured leg follows the same history. *Test:* the brake-off decays of a conditioned sweep should
not climb.

**F9 — A rested brake reads low on its first rising leg, and leaves drag after high current.**
*General: B1 remanence.* These are the 2026-12-02 numbers above.
*Accounted for:* one unrecorded conditioning pass, up and back, before every calibration sweep
(`brake_conditioning`). In `characterize` it is optional (`--condition`).
*Confirmed:* after conditioning, up/down fell from 35 % to ≤ 3.4 % and the baseline climb from 29 %
to ≤ 4.5 % (2026-12-02). Hysteresis was 0.87 % FS (static) and 0.33 % FS (spin-down) on 2026-12-03.

**F10 — The board can accept setpoints while the brake draws no current.** *Test rig, once.* On
2026-12-02 the brake's supply was off: setpoint 8000 gave 2.4 current counts instead of ≈ 500, and
the braked points recorded only friction.
*Accounted for:* every braked point first checks the coil current against
`brake_min_current_per_setpoint` (0.02 counts per setpoint count) and stops if it is lower.
`check` fails "Brake responds".

### Acceptance

| Criterion | Threshold | Why this number |
| --- | --- | --- |
| Curve fit | RMS within tolerance at degree ≤ 3 | Above it the brake is not repeating |
| Brake hysteresis | ≤ 8 % FS | Tests the dwell (A13). Intrinsic remanence is 10–20 % FS and would fail the sensor's 2 % every time |
| Speed dependence | torque swing ≤ `brake_speed_residual_tol` | Above it, confine the measurement to a narrower speed band (A12) |
| Slip power | ≤ 3.5 W | The brake's continuous rating |
| Driver | R² ≥ `driver_min_r2` (0.999) | Electronics, no masses, so strict |

The static method inherits the sensor's `k` (±5 %), its zero and its mount, and it needs a valid
torque calibration first.

---

## 5. Spin-down brake calibration (`calibrate-brake --method spindown`)

Instead of reading brake torque off the sensor, let the wheel coast and watch how much faster it
stops:

```
J · α(u) = τ_friction + τ_b(u)          ⇒          τ_b(u) = J · 2π · ( |slope(u)| − |slope(0)| )
```

Differencing against a brake-off coast-down cancels friction. No masses and no sensor: only the
encoder and the CAD `J` (A3). It works before any masses exist, and since it shares no instrument
with the static method, running both is a genuine cross-check. The curve's *shape* is independent
of `J`, which enters only as a scale factor. What is lost: the zero-current drag, removed with the
friction by construction, and absolute accuracy beyond `J`'s.

### Findings

**F6 — The hand's push contaminated braked coast-downs.** *General: a property of the method.* The
fit used to include samples taken while the hand was still pushing. The push lasts 40–100 ms: ~5 of ~300 samples brake-off (≈ 2 %
bias), but a braked coast through 0.5–2 rev/s is only ~15–25 samples, so the push flattened the fit
(simulation: 0.63× the true deceleration at 4 rev/s², 0.47× at 6.7). On the test rig the
spin-down/sensor ratio fell with braking, as predicted: 1.01 at setpoint 4000, 0.95 at 8000, 0.77
at 12000, 0.65 at 16000 and 0.68 at 20000 (`k` = 4.73; 11 % higher at 4.30, same fall). The same
bias inflated the repeat scatter (12000: 10.0–14.4 mN·m), which failed the curve fit.
*Accounted for:* the fit now starts at the speed peak (`release_index`, 3-sample mean), which
simulation puts at 0.99×, and every raw trace is saved. **Confirmed on hardware (2026-12-03):**
spin-down and static agree within 7 % at every setpoint from 4000 to 16000 (see the result below).

**F7 — The brake-off baseline can drift during a sweep.** *Seen once, on the test rig; cause
unknown.* On 2026-11-30 it moved 1.127 mN·m over 116 s, both start runs low and both end runs
high, so systematic: small against the brake's torques but larger than the friction itself. Two
baselines, one at each end, detect drift but cannot correct it.
*Accounted for:* brake-off runs are **interleaved** every `spindown_baseline_every` setpoints, and
`baseline_drift` fits the brake-off decay against time, so each point is referenced to the baseline
*at its own timestamp*. The correction is linear only: above `spindown_max_baseline_drift_frac`
(10 %) the run says so and asks for a settled rig.

**F8 — Push strength moved the fit band.** *General: a property of the method.* Fitting everything
above a floor let a harder push be fitted over faster speeds: on 2026-11-30 the ascending and
descending legs' mean speeds differed 24 %. That confounds remanence (A13) with speed dependence (A12), and lets viscous bearing drag pose
as a speed-dependent brake.
*Accounted for:* every coast-down is fitted over the same closed band, `spindown_speed_window_rev_s`
(0.5–2 rev/s), and the speed test subtracts the brake-off run's own fast/slow tilt.

### Running both methods: the comparison measures J

```
τ_static(u) = J · ( α(u) − α(0) ) + τ_offset
```

Regressing one on the other measures `J`, which neither gets alone, with the intercept holding what
the spin-down discards (bearing plus residual drag). Its `R²` is the cross-check worth trusting,
because it is **scale-free**: it asks only whether both methods see the same curve shape.

| Criterion | Threshold | Why this number |
| --- | --- | --- |
| Shape agreement `R²` | ≥ 0.99 | Independent of `J`, `k` and `r₀`. Below it, one method is measuring something that is not brake torque |
| Coast-down `R²` | ≥ 0.98 | A curved decay means the brake is grabbing, the push was too soft, or the wheel was touched |
| Implied / CAD `J` | within 2× | A note: the implied `J` carries the sensor's `k` (±5 %), so it tests CAD to ~10 % at best |

### Result on the test rig (2026-12-03, `data/20261203_105407`)

`calibrate-brake --method both`, conditioned (F9), wheel A. The run used the same day's mass
calibration, `k` = 4.17 × 10⁻⁵, which reads about 12 % low (A10, §1).
- **Static:**
  - 9 points at setpoints 0–16000 and back;
  - degree-2 curve, RMS 0.19 mN·m;
  - hysteresis 0.87 % FS, against 35 % on a rested brake (A13, F9);
  - PASS.
- **Spin-down:**
  - 24 coast-downs, 10 of them brake-off; 3 had R² of 0.96–0.98;
  - degree-2 curve, RMS 0.24 mN·m;
  - hysteresis 0.33 % FS;
  - baseline drift 1.5 % of the brake-off decay (F7);
  - mean speeds 1.00 rising against 0.94 rev/s falling (F8);
  - peak slip power 0.17 W;
  - PASS.
- **Comparison:** shape R² **0.998** (limit 0.99). The implied `J` was 0.89 × CAD at the run's
  `k`, and is **1.004 × CAD** at 4.73 × 10⁻⁵. PASS.

**F6's fix holds on hardware.** Spin-down against static, with the static torques taken at
`k` = 4.73 × 10⁻⁵ and the brake-off reading subtracted:

| Setpoint | Static (mN·m) | Spin-down (mN·m) | Spin-down ÷ static | Before the fix (F6) |
| --- | --- | --- | --- | --- |
| 4000 | 2.31 | 2.35 | 1.02 | 1.01 |
| 8000 | 7.04 | 7.54 | 1.07 | 0.95 |
| 12000 | 14.41 | 14.78 | 1.03 | 0.77 |
| 16000 | 24.96 | 24.59 | 0.99 | 0.65 |

The fall with braking is gone, and the ratio stays within 1.00 ± 0.07.

**Brake-off, the sensor sees 70 % of the friction** at 4.73 × 10⁻⁵: 1.32 mN·m, against 1.88 mN·m
from the brake-off decays (0.467 rev/s² × 2π × J). On 2026-12-02 the same comparison gave 64 % (A1).

**Two report lines are misleading.**
- **Static "Zero-current drag" 0.024 mN·m:** it isn't the measured brake-off reading, which was
  1.1–1.2 mN·m at the run's `k`.
- **Spin-down "zero by construction" −0.25 mN·m:** this is the fitted curve's intercept, not a
  measurement.

Neither enters `torque_at()`.

---

## 6. Comparing two wheels (`compare-wheels`)

Swaps between two wheels of known CAD inertia under the same brake torque:

```
(J_a + J_fixed) · Δα_a(u)  =  τ_b(u)  =  (J_b + J_fixed) · Δα_b(u)       ⇒       J_b / J_a ≈ Δα_a / Δα_b
```

Each wheel's own brake-off run is subtracted inside its own block, so **friction cancels per
wheel**, and a heavier wheel's extra bearing drag never reaches the result. The sensor takes no
part, so `k` is untouched. It tests one thing: whether the two CAD models agree with how the rig
decelerates. At the test rig's 2.4 % trial scatter, simulation puts the resolution at **≈ 1.1 %
with 10 repeats per setpoint**, so `wheel_compare_tol_pct` is 3 %.

It **cannot measure `J_fixed`** (brake rotor, shaft, encoder): solving for it is catastrophic
cancellation, with a 1σ spread of 265–539× its own value. The B1 sheet (11 × 10⁻⁷ lb·in·s², ~0.02 %
of the wheel) already bounds it as negligible, so the code ignores it.

Blocks run A, B, A, B rather than grouped. Equal brake torque across blocks is the method's
load-bearing assumption, and the brake failed its own repeatability on 2026-11-30, so grouped blocks
would let brake drift pose as an inertia difference. `--blocks` trades wheel swaps against that
risk. A run whose blocks turned different ways fails (A5).

**Procedure details.** The first mount of wheel A is followed by one unrecorded conditioning pass
through the setpoints (A13, F9), so the first measured block starts from the same brake history
as every later one. For each swap the brake is released and the torque guard is off, because the
rim is changed with the wheel unplugged and an unplugged sensor reads ~0 counts. After the swap the
zero is re-checked against the assembly window, with a new prompt until it passes, and the firmware
interlock that the unplugged sensor tripped is cleared. Every braked point checks that the coil
draws current (F10).

### Result on the test rig (2026-12-02, `data/20261202_173833`)

Wheel A is the config wheel (1412.65 lb·mm²) and wheel B is CAD 1620 lb·mm². The run used the
default setpoints 8000, 12000 and 16000, 2 blocks and 2 repeats, with conditioning on.

| | J_B / J_A | vs CAD 1.1468 |
| --- | --- | --- |
| **Both blocks (the result)** | **1.1255 ± 0.0225** (SD over 3 setpoints) | **−1.9 %, valid** (limit 3 %) |
| Block 1 alone | 1.118 (1.148, 1.126, 1.079) | −2.5 % |
| Block 2 alone | 1.134 (1.082, 1.177, 1.143) | −1.1 % |
| Per setpoint, both blocks | 1.114, 1.151, 1.111 | |
| Cross-check: brake-off decay ratio, A / B | 1.13 | −1.5 % |

- **What it says.** The two CAD models agree with the rig's dynamics to within about 2 %. The
  shortfall is about one standard error (≈ 1.3 % from 6 pairs), so it is not evidence against CAD.
  This is a ratio: it cannot catch an error common to both models, such as a wrong material
  density.
- **Scatter is per pair, not per setpoint.** One A/B pair scatters by about ±4 %, and no setpoint
  stays high or low in both blocks: 8000 gives 1.148, then 1.082. To tighten the ratio, add repeats
  or blocks rather than setpoints.
- **Conditioning worked.** The brake-off decay drifted only +2 to +4.5 % per block (+29 % on the
  unconditioned first sweep). Up and down legs agree within 3.4 % (35 % before).
- **The cross-check is independent of the brake.** With the same bearing and leftover brake drag
  on both rims, the brake-off decays alone give J_B/J_A = 0.322 / 0.285 = 1.13.
- **Many coast-downs are slightly curved.** Twenty of the 72 fall below R² 0.98, most of them
  brake-off runs at 0.95–0.98. The worst are a 16000 run at 0.91 and two 12000 runs on wheel B at
  0.91–0.94. They are kept, because the ratio barely depends on them.

### Sensor against encoder (same run)

Every trace also recorded the torque sensor, so the two instruments can be compared coast-down by
coast-down. They share no part of the measurement. Encoder: J × 2π × |slope| over the fit window.
Sensor: the brake-off after-stop reading of that wheel and block minus the mean reading over the
same window. Braked and unbraked after-stop readings agree (2074–2081 counts), so the brake holds
no wind-up into the zero.

| Setpoint | Encoder, A | Sensor, A | Encoder, B | Sensor, B |
| --- | --- | --- | --- | --- |
| 8000 | 5.64 mN·m | 112 counts | 5.80 mN·m | 115 counts |
| 12000 | 11.98 mN·m | 246 counts | 11.93 mN·m | 246 counts |
| 16000 | 19.83 mN·m | 409 counts | 20.47 mN·m | 422 counts |

These are brake torques: braked minus brake-off in the same wheel and block, so friction and zero
cancel.

| Result | Value |
| --- | --- |
| Linearity, all 72 coast-downs (0.6–21 mN·m) | R² **0.998**; residual RMS 0.30 mN·m |
| Implied `k` (needs CAD J) | **4.77 × 10⁻⁵** from brake torques (R² 0.995); 4.85 × 10⁻⁵ from totals |
| Implied `k`, wheel A vs B | 4.858 vs 4.848 × 10⁻⁵ (0.2 % apart) |
| Sensor ÷ encoder at `k` = 4.73 × 10⁻⁵ | **0.96 ± 0.04** per coast-down |
| Same at `k` = 4.30 × 10⁻⁵, and at 3.69 × 10⁻⁵ | 0.87 ± 0.04, and 0.75 ± 0.03 |
| Brake-off friction, encoder vs sensor | 1.30 vs 0.83 mN·m: the sensor sees **64 %** (A1, §2) |

- **`k` and J agree independently.** The masses give `k`, and CAD gives J. The two routes meet
  within 1–3 % at `k` = 4.73 × 10⁻⁵, so both are right to a few %. Spin-down and the sensor alone
  could only fix J/k. What closes the loop is that the masses and CAD are independent.
- **One more inertia check.** Each wheel's encoder torque uses its own CAD J, and both give the
  same `k` to 0.2 %.
- **The sensor is good for brake torque, not for friction.** It is linear, and within ±4 % of
  the encoder per reading. But it misses a constant ≈ 0.5 mN·m, about a third of the friction.

---

## 7. Safety

| Quantity | Value |
| --- | --- |
| Sensor capacity (RTS-10) | 10 in-oz = **0.0706 N·m** |
| Sensor **safe overload** (150 %) | 15 in-oz = **0.106 N·m** |
| Brake rated torque (B1, 100 % current) | 16 oz-in = **0.113 N·m** |
| Ratio | **brake = 1.6 × sensor rated** |

> **The brake sets a capacity, not a torque.** It transmits only what something else applies to the
> wheel, up to that capacity, so the torque through the sensor is
> `min(applied torque, brake capacity)`. An energised brake on a stationary, untouched wheel loads
> the sensor with nothing but the mount's pre-stress. Applied torque comes from a hanging mass, a
> hand, or the spinning wheel's own inertia decelerating against the brake, which is exactly what
> the brake sweeps do. A hand needs only ≈ 1.4 N at the rim for 113 mN·m.
>
> **The brake can therefore destroy the sensor whenever the wheel is driven.** The capacity at rated
> current exceeds the sensor's safe overload, and so does the capacity at the setpoint clamp (table
> below). The guard is therefore on the *measured* torque.

**A14 — The sensor is never overloaded.** **Confirmed on the test rig in one direction:** its peak
total torque was ~32–35 % of rated. The guard is two-sided, which covers the other.

### Mitigations

- **Firmware interlock.** `EnableTorqueLimit` (register 40) clears the setpoint when the board's
  low-pass-filtered raw torque leaves **100–3995 counts** (≈ ±130 % of rated), checked every 1 ms
  (`RAW_TORQUE_SENSOR_MIN/MAX` in the driver's `firmware/inc/config.h`). `TorqueLimitState` must
  then be cleared before the brake responds. Every sweep and `check` read it, and on a trip reset it
  and abort rather than record unbraked coast-downs under braked setpoints.
- **Live guard.** `check`, every sweep, every static point and `compare-wheels` release the brake
  and stop once the reading leaves `torque_safe_interval` (**500–3500 counts**). That is ≈ 104 %
  of rated below 2048 and ≈ 97 % above it at `k` = 4.73 × 10⁻⁵ (94 % / 88 % at 4.3 × 10⁻⁵). It is
  in absolute counts, so it needs no torque calibration to be armed and counts pre-stress with its
  sign (F2).
- **Clamp, ramp and release.** Setpoint writes are clamped to `brake_max_setpoint_raw`, and
  increases are ramped over `brake_ramp_s`. The setpoint returns to 0 at once on exit, including on
  exception.

### Setting the setpoint ceiling

`brake_max_setpoint_raw` clamps every write in software. It protects the **brake**, not the sensor:
`brake_safe_current_fraction` (**60 %**) of `brake_rated_setpoint_raw`, the setpoint at the B1's
rated 0.13 A, which gives **24,900**.

**Where 41,500 comes from (the driver board).** The
[treadmill-driver](https://github.com/AllenNeuralDynamics/harp.device.treadmill-driver) (HW 0.2.1,
FW 0.1.3) is a linear current sink: `i = V_dac / 16` (0.08 Ω sense, INA180A4 gain 200), with an
LTC2641 DAC spanning the full 16-bit register at ≈ 3.3 V. So 65535 ≈ 0.20 A and 0.13 A ≈
41,300–41,700. The board's own current read-back confirms the scale: on 2026-12-01 it gave 0.0623
counts per setpoint count, where the design predicts 0.0625. A 12 V supply limits an 87 Ω coil to
≈ 138 mA (≈ 106 % of rated, setpoint ≈ 43,800), so the hardware saturates near rated current by
itself. *Not confirmed:* the exact DAC/ADC reference (±1 %), and that the fitted brake is the 12 V
B1 (the board's README names a B5ZD).

**What the sensor would see.** The table is the worst case: the wheel driven hard enough to slip,
so the sensor carries the full capacity. A stationary wheel sees none of it. It uses the test rig's
brake curve and `k` = 4.73. Above the sweep's top (20000) it is extrapolated, bracketed by the
quadratic fit and the datasheet curve's shape fitted to the measured points. The worst allowed rig
is the one the zero gate lets through: a zero 500 counts from 2048 (≈ 24 mN·m of pre-stress).

| Setpoint | Total through the sensor, pre-stress **adding** | | Pre-stress **opposing** |
| --- | --- | --- | --- |
| | *test rig (≈ 15 mN·m)* | *worst allowed (500 counts)* | *worst allowed* |
| 20000 (top of the sweep) | 78 % of rated | 90 % | 23 % |
| 24000 (the hold) | 100–103 % | 112–115 % | 45–48 % |
| **24,900 (the clamp)** | **106–109 %** | **118–121 %** | 51–54 % |
| 31,125 (75 % of rated, the earlier clamp) | 150–163 % | 162–175 % | 95–108 % |
| Destruction (150 %) reached at | ≈ 29,800–31,100 | ≈ 28,400–29,500 | — |

**At the clamp, a driven wheel overloads the sensor but should not destroy it.** It can push the
sensor past rated (up to ≈ 121 %), but it stays below the 150 % safe overload, a margin of about
5,000 setpoint counts on the extrapolated curve. It also stays below the firmware interlock
(≈ 130 %), so that interlock would not trip. The live guard (≈ 100 % of rated, polled every
≈ 10 ms) is what stops it, and a sharp enough shock can outrun a polled guard. No setpoint the code
uses goes above 24000. The self-test commands the clamp only for its clamp check, on a wheel that
must be left alone.

**Ramped engagement.** Every setpoint increase is ramped over `brake_ramp_s` (0.5 s) rather than
stepped, with the torque checked between steps. Any breach releases the brake at once, and releases
are never ramped.

Recheck `brake_rated_setpoint_raw` if a different brake, coil voltage or driver is fitted. A
stronger brake unit, or a smaller `k`, shifts every number in the table (at `k` = 4.3 × 10⁻⁵,
~9 % lower).

### Mass limits

| Mass at rim (R ≈ 78.8 mm) | Torque | % of rated |
| --- | --- | --- |
| 5 g | 0.0039 N·m | 5 % |
| 10 g | 0.0077 N·m | 11 % |
| 20 g | 0.0155 N·m | 22 % |
| 35 g | 0.0270 N·m | 38 % |
| 50 g (heaviest in the full set; the default stops at 35 g) | 0.0386 N·m | 55 % |
| **91 g** | **0.0706 N·m** | **100 % — rated capacity, do not reach** |
| 137 g | 0.106 N·m | **150 % — safe overload, destruction above** |

**The hold setpoint does not load the sensor:** a held mass puts `m·g·R` through it whatever the
setpoint, because the brake transmits only the applied torque. It matters only if the wheel is
forced by hand beyond the hold, which is bounded by the brake's capacity (the 24000 row above).

**The masses are limited live, not in advance.** No mass ceiling is computed before the run. Every
reading of every point, settling included, is checked against `torque_safe_interval`. A mass that
takes it outside releases the brake and stops the calibration (points so far are saved); drop it
and anything heavier from `cal_masses_kg`. On the test rig 50 g with pre-stress adding is ≈ 76 % of
rated, and ≈ 88 % at the 500-count worst case, so 5–50 g stays inside. The brake's hold (F4) is the
other limit.

> The sensor is destroyed somewhere above **137 g**. 

### Shear, overhung load and handling

The RTS-10 also limits **shear to 40 oz (1.13 kg)** and **overhung moment to 60 oz-in**. A hanging
mass's weight is radial load, carried by the 35 mm bearing (3 % of the shear limit at 35 g). This is
why the string hangs from the **wheel**, never from anything mounted to the sensor. From the
assembly document:

- Rotating either side plate **more than one degree** relative to the sensor body causes
  **permanent damage**.
- Never hold the sensor body while applying torque; support the bearing plate or encoder case.
- Add and remove masses **gently**: a dropped mass shock-loads far above its static value.
- Watch the live reading while loading.

---

## 8. Status: what holds, what was found, and which procedures are valid

All evidence comes from **one rig**: two batteries on 2026-12-01, one sweep on 2026-11-30 and the
`compare-wheels` runs on 2026-12-02, and a mass calibration and a `calibrate-brake --method both`
on 2026-12-03. A
status of "confirmed" means confirmed there. Of the routine's checks, `characterize` repeats A2 on
every wheel; the others would need repeating on a second rig before being called general.

### Assumptions

| # | Assumption | Used by | Status | Evidence |
| --- | --- | --- | --- | --- |
| A1 | Every retarding torque crosses the sensor | sensor-based friction | **Contradicted** for friction; holds for brake torque | 12-01: share 55–122 % depending on its zero (F3). 12-02: 64 %, a constant ≈ 0.5 mN·m missing; brake torque linear (R² 0.998). 12-03: 70 % brake-off; static and spin-down brake torques agree within 7 % (§5) |
| A2 | Friction is constant (Coulomb) | `characterize` | **Confirmed** | R² 0.988–0.998; slope within 5 % across launch speeds |
| A3 | The CAD inertia is right | `characterize`, spin-down | **Confirmed to a few %** absolute; **to ~2 %** relative between two wheels | Mass-anchored 0.99× and 1.06× CAD; implied by `--method both` 1.004× CAD at `k` 4.73 × 10⁻⁵ (12-03); `compare-wheels` J_B/J_A 1.1255 vs CAD 1.1468 (−1.9 %); encoder vs mass-calibrated sensor 0.96 ± 0.04 |
| A4 | The mouse adds no meaningful friction | `characterize` | **Open** (argued) | 21–25 g, head-fixed; not measured |
| A5 | Rotation direction doesn't matter | everything | **Open** | Every push so far went one way |
| A6 | The sensor is linear | `calibrate-torque` | **Confirmed** within mass tolerance | Nonlinearity 1.88 % FS (limit 2.02 %); certificate ≤ 0.02 % FS; linear against the encoder (R² 0.998) |
| A7 | `r₀` is stable within a session | `calibrate-torque` | **Confirmed** | Zero return 5.7 counts; heat < 1 count |
| A8 | No hysteresis in the load path | `calibrate-torque` | **Confirmed** | Up/down 0.97 % FS (limit 2 %) |
| A9 | String tangential and vertical | `calibrate-torque` | By argument | Second order; negligible below ~5° |
| A10 | Each nominal mass is the load hung | `calibrate-torque` | **Contradicted** for "35 g" | It acts like 36.7–39.5 g (12-01) and 39.2–40.0 g (12-03, at the certificate-backed `k`); 10 g and 20 g within ±5 % |
| A11 | Running torque, not breakaway, is measured | brake, both methods | By procedure | Always measured while slipping |
| A12 | Brake torque is speed-independent | brake, both methods | **Confirmed** | Flat within each coast-down; ≤ 0.3 W |
| A13 | Remanence is avoided by approaching from zero | brake, both methods | **Contradicted** for a rested brake | Up/down 0.64 % FS on 12-01; 35 % at 8000 on the first 12-02 sweep. Conditioning pass added: 0.87 % (static) and 0.33 % (spin-down) FS on 12-03 |
| A14 | The sensor is never overloaded | everything that drives the brake | **Confirmed** (one direction) | Peak ~32–35 % of rated; guard two-sided |

### Findings, and how each is handled

*General* findings hold on every rig: they are properties of the parts or the method. *Test rig*
findings describe that one assembly; the procedure handles them on any rig, but their size will
differ.

| # | Finding (was assumed otherwise) | Scope | How the procedure accounts for it | Verified |
| --- | --- | --- | --- | --- |
| F1 | 2048 fixes the zero, not the scale | General | Measured `k` from masses; nominal `k` (certificate average × gain 256) for `characterize`. The certificate checks it: a gain of 256 gives 4.725 × 10⁻⁵ (§1) | Yes |
| F2 | A mount can be pre-stressed outside the assembly band | Test rig | `r₀` fitted; guard in absolute counts (500–3500), two-sided; zero gate 500 counts; safety margins worked for that limit | Yes. Remedy: re-seat |
| F3 | The sensor's zero is uncertain by about the friction signal | Test rig | Friction from the encoder only; brake torques taken as differences; drag intercept unused | By design |
| F4 | The brake's hold is finite, and a slip can pass as a point | General | Slip from settling, deflection check, retake, slip ends the climb; hold raised to 24000 | Checks in tests. The 24000 hold held 35 g on 2026-12-03; **50 g not yet run** |
| F5 | The brake is convex, with no single gain | General | Curve of degree ≤ 3, inverted numerically; nonlinearity a note | Yes |
| F6 | The push contaminated braked coast-downs | General | Fit from the speed peak; raw traces saved | Yes: spin-down ÷ static 0.99–1.07 at 4000–16000 on 2026-12-03, was 1.01 → 0.65 (§5) |
| F7 | The brake-off baseline can drift | Test rig, once | Interleaved baselines fitted against time; per block in `compare-wheels`; rejected above 10 % | In use since 2026-12-01. Mostly brake remanence (F9): +2 to +4.5 % per block once conditioned |
| F8 | Push strength moved the fit band | General | Closed 0.5–2 rev/s band; speed test removes the brake-off tilt | Yes |
| F9 | A rested brake reads low on its first rising leg, and leaves drag after high current | General (B1 remanence) | One unrecorded conditioning pass up and back before every brake sweep (`brake_conditioning`) | Yes: up/down 35 % → ≤ 3.4 %, baseline climb 29 % → ≤ 4.5 % (2026-12-02) |
| F10 | The board can accept setpoints while the brake draws no current | Test rig, once (brake unpowered) | Each braked point checks the coil current (`brake_min_current_per_setpoint`); `check` fails "Brake responds" | Yes: 2.4 counts at 8000 on 2026-12-02 |

### Which procedures are valid on the test rig

| Procedure | Rests on | Status today |
| --- | --- | --- |
| `characterize` (routine) | A2–A5, F6–F9; nominal `k` (§1) for the sensor columns | **Valid, but the new push sequence is not yet run on hardware.** The old brake-off-only version agreed within 3 % across two runs (CV 2.6–3.6 %). The new one fits the same 0.5–2 rev/s band as the validated spin-down calibration. Push the same way every time until A5 is tested |
| `calibrate-torque` | A6–A10, F1, F2, F4 | **Valid to ±5 % in `k`, one torque sign.** The 2nd 2026-12-01 run is accepted, and the encoder cross-check (§6) agrees with it to 1–3 %. The 2026-12-02 run (`k` 3.69 × 10⁻⁵) failed on hysteresis and is 23 % off the cross-check: repeat it on the re-seated mount. The 2026-12-03 run (`k` 4.17 × 10⁻⁵) passed but is 12 % low from the heavy "35 g" (A10); don't use it |
| `calibrate-brake` (static) | A11–A13, F5, a valid `k` | **Method valid; the saved 2026-12-03 result is 12 % low.** Its shape and hysteresis are sound, but it was converted with that day's 4.17 × 10⁻⁵ (A10). Multiply its torques by 1.134, or re-run with a sound `k`. The 2026-12-01 result is 35 % low for the same reason: it used run 1's failed torque calibration (`k` 3.06 × 10⁻⁵, R² 0.31) |
| `calibrate-brake --method spindown` | A3, A11–A13, F6–F8 | **Valid.** The 2026-12-03 result passed with F6 fixed and the brake conditioned, and it agrees with the static method within 7 % (§5) |
| `--method both` | both of the above | **Valid.** On 2026-12-03 the shape R² was 0.998, and the implied `J` is 1.004 × CAD at `k` 4.73 × 10⁻⁵ (0.89 at the run's `k`) |
| `compare-wheels` | A3, A5, F7, F9 | **Valid.** On 2026-12-02 it gave J_B/J_A within 1.9 % of CAD (2 blocks, conditioned). Each pair scatters by ±4 %, so use more repeats for a tighter ratio |
| Overload guard | F1, F2, a near-valid `k` | **Valid**, two-sided |

### What to run next

1. Weigh the calibration loads as hung, the "35 g" first, then repeat `calibrate-torque` at the
   24000 hold with 5–50 g: closes A10, tests 50 g against F4's fix, and should land near 4.73 × 10⁻⁵.
2. The new `characterize` on the test rig. Its braked sensor ÷ encoder should be about 1.05: the
   nominal `k` (4.95 × 10⁻⁵) is 4.7 % above the rig's encoder-verified 4.73 × 10⁻⁵ (as expected
   if certificate 460265, 1.4252 mV/V, is the rig's unit). Its brake-off share should be about 67–73 %.
3. Five `run` trials pushed one way and five the other: tests A5, and tells apart the causes of
   A1's constant ≈ 0.5 mN·m shortfall.
4. Find the rig sensor's own certificate (by serial) and the board's amplifier gain: with them,
   `k` follows without masses (§1).
5. If A1 still shows a shortfall, free every cable on the live side and repeat step 3.
