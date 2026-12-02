# Calibration: theory and assumptions

> **Not the routine.** Characterizing a wheel needs none of this: `frictest characterize` takes
> friction from the encoder and the wheel's CAD inertia, with no masses (README). This document is
> the *validation* behind that shortcut.

How FricTest turns raw ADC counts into newton-metres, and the brake setpoint into a known torque.
Every assumption is paired with the measurement that would falsify it;
`src/frictest/calibration.py` implements these models and reports these checks. Mechanical details
come from the assembly instructions (0326-AIND Wheel Assembly), capacities from `docs/datasheets/`
(Transducer Techniques RTS, Placid Industries B1, CUI AMT10).

### Key numbers at a glance

| Quantity | Value | Source |
| --- | --- | --- |
| Torque sensor capacity (RTS-10) | **10 in-oz = 0.0706 N·m** | RTS sheet |
| Sensor safe overload | **150 % of rated** = 0.106 N·m | RTS sheet |
| Sensor nonlinearity / hysteresis | 0.1 % / 0.1 % of rated output | RTS sheet |
| Sensor temp. effect on zero | 0.005 % of R.O. per °F | RTS sheet |
| Brake rated torque (Placid B1) | **16 oz-in = 0.113 N·m** at 100 % rated current | B1 sheet |
| Brake coil (12 V version) | 87 Ω, 0.13 A at 100 % | B1 sheet |
| Brake continuous slip power | **3.5 W**, case max 160 °F | B1 sheet |
| Brake response (unforced) | 8 ms | B1 sheet |
| Encoder | AMT102-V, 2048 PPR × 4 = 8192 counts/rev | AMT10 sheet |
| Wheel radius | ≈ 78.8 mm (495 mm circumference) | BOM; **measure it** |
| Wheel inertia `J` | **6.41 × 10⁻⁴ kg·m²** (1412.65 lb·mm²), mass 125 g | CAD; within ~10 % of the mass-anchored value (§9) |
| Torque sensor scale `k` | **4.3–4.75 × 10⁻⁵ N·m/count**. All points give 4.30, the 5–20 g points alone 4.70 and 4.76; the spread is the "35 g" load. Rated FS ≈ 1490–1640 counts, ADC rails at 125–137 % FS | masses, 2026-12-01. Numbers below use 4.73 and scale with `k` (§8, 9b) |
| Brake hold at `cal_hold_setpoint_raw` | **≈ 38 mN·m at 20000** (measured: 50 g, 38.6, slipped). **≈ 54–57 at 24000**, the current hold (extrapolated): 50 g holds with ~40 % margin | sensor, 2026-12-01; §4 |
| Brake current scale | setpoint ≈ **32 900 = 100 % rated current**, so 20000 ≈ 61 % and 65535 ≈ 2× rated | measured curve vs datasheet, 0.08 oz-in RMS (§4) |
| Wheel friction (brake off) | ≈ 1.60–1.64 mN·m by encoder. The sensor's share is **unresolved**: 55–63 % against the after-stop reading, 71–122 % against the static zero | two runs, 2026-12-01 (assumption 14) |

> **The brake outranges the sensor by 1.6×** (16 vs 10 oz-in). At 100 % current it exceeds even
> the sensor's 150 % safe overload. This drives every safety measure in §7.

---

## 1. The load path: what the sensor actually measures

The RTS-10 is a *reaction* sensor: it does not rotate, and measures the torque transmitted between
the two structures it is bolted between.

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

The wheel shaft runs in the 35 mm roller bearing, on the sensor's *live* side, so the RTS-10 should
see the **total retarding torque on the wheel**: brake drag plus bearing friction.

> **Not confirmed on 2026-12-01.** Friction is only ~20 counts, and the sensor's two candidate
> zeros differ by about that much, so its share of the encoder's friction comes out anywhere from
> 55 % to 122 % (assumption 14). **The encoder, not the sensor, is the instrument for friction.**

**A static load reaches the sensor only if the wheel is held.** The brake must be energised to hold
the weight, so that its torque crosses the sensor. The setpoint only supplies capacity: in
equilibrium the sensor reads `m·g·R` whatever it is set to, and the code checks that the encoder
does not move while averaging.

### Signal conventions

The `Torque` register is **midscale-offset**: ≈ 2048 counts at zero torque, assembly acceptance
band 2000–2096, never-exceed handling range 1500–2500. That band specifies *mounting pre-stress*,
not measurement range, and `r₀` is always **fitted, never assumed**.

The ADC is 12-bit and bipolar. Braking drives counts *down* in wheel direction +1, the way every
push so far has gone. A hanging mass's sign is set by which side it hangs on, and on 2026-12-01 the
masses also drove counts down, so `k` was fitted over the sign in use. The other sign has never
been calibrated (assumption 12).

> **2048 fixes the zero, not the scale.** Counts-per-N·m is set by the amplifier gain, which no
> document here records, so `torque_full_scale_nm / 2048` is **not** a valid scale factor. `k`
> comes from §3 with known masses and nowhere else. Measured: **4.73 × 10⁻⁵ N·m/count** from the
> 5–20 g points, reproducing to 1.3 % across two runs, which makes `FS / 2048` 27 % wrong.

**Until a torque calibration exists, no raw reading converts to N·m.** A reading far from the rails
proves only that the ADC is not clipping; it says nothing about strain in the element.

---

## 2. Torque sensor model

```
τ = k · (r − r₀)
```

`τ` torque crossing the sensor (N·m), `r` raw reading (counts), `r₀` reading at zero torque, `k`
sensitivity (N·m/count). Finding `k` takes any two points; the calibration's work is
**demonstrating the straight line is justified**.

### Assumption 1 — Linearity

A bonded strain-gauge bridge is linear in torque to well under 0.1 % while the material stays
elastic, so any nonlinearity is amplifier or ADC, not transducer.

*Test:* least-squares fit reporting residual RMS and **maximum nonlinearity** (largest single
residual, % FS); curvature shows as a systematic sign pattern rather than scatter. Threshold
**≈ 2.8 % FS**, what the mass tolerance can explain for 5–50 g at ±5 % (§5). Smaller bends cannot
be told apart from mass error.

### Assumption 2 — `r₀` is stable within a session

Strain-gauge bridges drift with temperature, but here there is little heat and little sensitivity:

- **Heat.** The 12 V coil takes 1.5 W at rated current; setpoint 20000 is ≈ 61 % of rated (§4), so
  the hold costs ≈ 0.5 W. A held mass does not slip, so there is no slip heat.
- **Sensitivity.** 0.005 % of rated output per °F. With FS ≈ 1500 counts, a 10 °F rise moves the
  zero **0.75 count**. The encoder is optical, so warming cannot shift it at all.
- **Measured.** The three zeros spread 5.7 counts (run 2) and 9.4 (run 1). Heat would need ≈ 75 °F
  for 5.7, and run 1's zeros went down then up, which heating cannot do, so the spread is the mount
  settling.

*Test:* zeros at the start, the turnaround and the end, which is free because the masses come off
at the turnaround anyway. The fit is drift-limited if their spread exceeds **both** twice the
residual RMS **and** the per-point reading noise.

### Assumption 3 — No hysteresis in the load path

The source is the bearing, not the transducer: stiction lies *inside* the load path, so some
applied torque is reacted there rather than reaching the sensor, by an amount that depends on
loading history.

*Test:* walk the masses up then down; report the largest up/down difference at the same mass.
Threshold **≤ 2 % FS**.

> The most informative diagnostic here: the dominant systematic error, and the bound on how far any
> *static* torque measurement on this rig can be trusted.

### Assumption 4 — Geometry

Misalignment by θ multiplies torque by `cos θ`: 0.015 % at 1°, 0.4 % at 5°. Second order, so
negligible against the mass and radius uncertainties. Align by eye and no further.

### Assumption 5 — The sensor is not overloaded

Rated capacity is reached at ≈ 91 g hung at the rim, the 150 % safe overload at ≈ 137 g. The code
refuses masses beyond `Config.torque_safety_fraction_fs` of capacity. See §7.

---

## 3. Generating a known torque

```
τ = m · g · R
```

`g` never matters: the standard 9.80665 m/s² is within 0.3 % anywhere on Earth.

**Wheel mass creates no torque.** Its centre of mass sits on the rotation axis, so the moment arm
is zero. A mass gives a known *force*, which becomes a torque only at a distance from the axis,
hence the string at radius `R`. Wheel mass matters only through `J`, which lengthens the coast-down
and converts its slope into friction torque (§6).

### Error budget

```
στ/τ = √( (σm/m)² + (σR/R)² )
```

**Today the masses dominate:** unweighed at ±5 %, which sets `k` to ±5 % (§5). Weighed on a 0.1 g
scale a 20 g mass is good to 0.5 %, and `R` takes over at 0.6 % (±0.5 mm on 78.8 mm).

> Measure `R` with a tape around the wheel *where the string will sit*, as `R = C / 2π`. Measuring
> circumference is far more accurate, because 2π divides the error down. The BOM's 495 mm rubber
> surface gives ≈ 78.8 mm before the rubber's thickness: a cross-check, not a substitute.

### Procedure

1. Energise the brake to a setpoint able to hold the largest planned mass.
2. Record a zero and let it settle.
3. For each mass ascending: hang, wait `cal_settle_s`, average `cal_average_s`, and **verify the
   encoder did not move**.
4. Repeat descending, then record a final zero.

---

## 4. Brake model

The commanded quantity is `BrakeCurrentSetPoint` (register 37, U16, write-only). Two links reach
physical torque, fitted separately because they fail differently.

### Link 1 — Driver: setpoint to coil current

```
i = a · u + b
```

A current-control loop reporting its own measured output, so near perfect (R² 0.99999 measured).
A deviation is diagnostic rather than something to model: the driver is saturating, the supply is
sagging, or the coil is open. Fitting it separately keeps a brake nonlinearity out of the driver's
gain.

### Link 2 — Brake: coil current to torque

```
τ_b = τ_drag + k_b · i          (valid only between linear_from and linear_to)
```

**The linear model is a local approximation.** The B1 sheet calls torque "proportional to input
current", but its own graph is **convex at low current** (at 20 % of rated, 1 oz-in rather than the
3.2 proportionality predicts) and **flattens near 100 %**. Fitting its lower curve over candidate
4-point windows:

| Window (% rated current) | torque span | worst deviation from a straight line |
| --- | --- | --- |
| 0–30 % | 1.6 oz-in | 8.8 % of span |
| 20–50 % | 2.9 oz-in | 4.5 % |
| 40–70 % | 4.8 oz-in | 4.2 % |
| 70–100 % | 8.4 oz-in | 2.4 % |

**No window is straight,** and the near-linear part is unreachable: the sensor's safety limit
(7 oz-in) is hit at ≈ 67 % of rated current. A single line through the whole response is wrong by
roughly 100 % in gain.

So the calibration returns a **curve**, the lowest-degree polynomial (1 → 2 → 3) that fits within
tolerance, with `torque_at()` evaluating it and `setpoint_for_torque()` inverting it numerically.
The linear window is the longest contiguous straight run: both ends bend, so searching for a
saturation knee alone would fit a line through the low-current toe. `k_b` is still reported with
its window, and a nonlinear response is a **note, not a failure**. Two further deviations are
fitted, not ignored:

- **Zero-current drag `τ_drag`** (the intercept), typically 1–3 % of rated. It should be brake drag
  **plus bearing drag**, but at ~20 counts it is within the zero's uncertainty (assumption 14), so
  it is not used to measure friction.
- **Saturation.** The **knee** is the first setpoint above the linear window; the gain is never
  extrapolated past it.

### The measured curve is the datasheet's lower curve

The setpoint is a raw number and the current register has no stated units. But the 2026-12-01 sweep
lies on the B1 lower curve to **0.08 oz-in RMS** over 0–20000 if setpoint **≈ 32 900 = 100 % rated
current** (assuming the 12 V coil), and the driver is linear, so that scale holds throughout. It
settles three things: the convex shape is the part's real law, not an artefact; coil power is
≈ 0.5 W at 20000 (assumption 2); and 65535 is ≈ 2× rated current, deliverable into 87 Ω from 24 V.
**Nothing in the hardware stops the brake at rated torque.** Hence the clamp.

### Setting the setpoint ceiling

`Config.brake_max_setpoint_raw` (**24000**) clamps every setpoint write in software; the register
itself accepts 65535.

**Where 24000 comes from:** nothing measured. It was a placeholder with headroom above the sweep's
top, with no derivation recorded, but against the measured curve it sits in a sensible place. The
table uses `k` = 4.73 × 10⁻⁵ and adds the ≈ 1.3 mN·m read at setpoint 0; above 20000 it spans two
extrapolations, the quadratic fit (RMS 0.34 mN·m) and the datasheet curve.

| Setpoint | Brake torque | Through the sensor, pre-stress (≈ 15 mN·m) **adding** | …**opposing** (the usual push) |
| --- | --- | --- | --- |
| 20000 (top of the sweep) | 38.5 mN·m (measured) | 77 % of rated | 35 % |
| **24000 (the clamp)** | ≈ 54–57 mN·m | **≈ 100–103 %** | 58–61 % |
| ≈ 29800–31100 | ≈ 90 mN·m | 150 %: destruction | — |

**The clamp is a backstop, not the safety limit.** Even with no guard armed and the wheel turned
the adverse way it stops near rated torque, well short of destruction. The ±70 % policy limit is
enforced by the live guard (§7), which is also what would stop an adverse-direction sweep at 20000.

**Why not derive it from the curve.** `setpoint_for_torque(safe_torque_limit_nm)` must assume the
pre-stress adds, giving ≈ 18500, below the 20000 the sweep needs. That trades a working sweep for
protection the live guard already provides. Keep 24000, and recheck it if the mount is re-seated, a
different brake or driver is fitted, or `k` moves. At `k` = 4.3 × 10⁻⁵ every torque above is ~9 %
lower, so the table is the conservative case.

### Assumption 6 — Brake torque is independent of slip speed

The B1 sheet states it outright ("independent of RPM"): torque comes from magnetised particle
chains, not a velocity-dependent shear film. The limit is thermal. Slip power is
`RPM × TORQUE (oz-in) / 1356` against a **3.5 W continuous** rating (296 RPM at rated torque);
beyond it the case heats and the curve shifts. The calibration computes it per point and fails
above the rating, but at ~100 RPM and a few oz-in this is a guard, not a live constraint (0.28 W
peak measured). It is still tested because particles can stick-slip at very low speed.

*Test:* regress torque on speed **within** each coast-down, where current is constant while speed
sweeps the window. Comparing *mean* speeds *across* points fails: every push reaches roughly the
same peak, so mean speeds differ by a few percent while torques differ several-fold. Above
`brake_speed_residual_tol` the measurement must be confined to a narrower speed band.

### Assumption 7 — Running torque, not breakaway

A held brake reports **breakaway** torque: higher, history-dependent, and not what retards a
spinning wheel. Brake calibration therefore uses a coast-down, averaging above
`brake_min_speed_rev_s`. This is why §3's static procedure is valid for the *sensor* and useless
for the *brake*.

### Assumption 8 — Remanence is avoided, not corrected

Particles retain magnetisation, so torque at a given current depends on current history. The B1
sheet prints **two curves**, the lower for approaching from 0 A and the upper from 100 %, differing
by **10–20 % of the sensor's full scale** mid-range. Hence the brake's much looser threshold
(`brake_max_hysteresis_pct`), and the datasheet's own mitigation: **always approach from the same
direction.** The procedure drops to zero and dwells before every point, so every measurement sits
on the lower curve.

*Test:* with both legs approaching from zero, the up/down gap measures **whether the dwell is
working**, not remanence. Thermal drift is separated from it by correlating with *elapsed time*
rather than sweep direction.

---

## 5. Validity criteria

The code returns an explicit `valid` flag plus the list of failures, not a number the caller may
use blindly.

| Criterion | Threshold | Why this number |
| --- | --- | --- |
| Fit `R²` | ≥ 0.995 | Set by the **masses**, not the sensor. With ±5 % masses and ~1 % hanging scatter a fault-free fit lands at 0.996–0.997 (simulation, 0.1–1st percentile); the old 0.999 failed ~30 % of fault-free runs. 0.995 still fails every simulated 20 % rub (≈ 0.991) and every mass resting on the floor (≈ 0.4). |
| Max nonlinearity | ≤ `cal_mass_tolerance_frac × τ_max / FS` + 0.1 % (≈ 2.8 % FS for 5–50 g at 5 %; 2.0 % for 5–35 g) | The largest residual one off-tolerance mass can cause, which sits on the heaviest point, plus the RTS's 0.1 %. It scales with the heaviest mass, so it stays equally strict if the masses change and tightens if they are weighed (3 % → ≈ 1.7 % FS with 50 g). The simulations used 5–35 g, where a 20 % rub gave ≈ 2.8 % FS; `R²` is what catches a rub. |
| `k` uncertainty | ≈ ±`cal_mass_tolerance_frac` | Not pass/fail but the price of the two above: passing with 5 % masses gives `k` to ±5 % (simulation, 95 %). Passing does not make it better than its masses. |
| Hysteresis (up vs down) | ≤ 2 % FS | The sensor's own is 0.1 %, so anything near 2 % is the *rig*: bearing stiction in the load path. Above it, static readings cannot be trusted. |
| Brake hysteresis | ≤ 8 % FS | Looser, and measuring something else: whether the zero-current dwell resets the particles (assumption 8). Intrinsic remanence is 10–20 % FS and would fail the sensor's threshold every time. |
| Brake linear region | ≥ 2 % FS residual band | The B1 curve bends at both ends, so the fit reports the window it is valid over. |
| Slip power | ≤ 3.5 W | The brake's continuous rating. Beyond it the torque–current curve shifts under you. |
| Zero return | within max(2 × residual RMS, point noise) | Beyond both floors, `r₀` moved and the fit is drift-limited. Both are needed: with very clean residuals, scatter alone would flag ordinary noise as drift. |
| Encoder movement per point | within `stop_max_ticks`, from the start of settling | Creep means the brake slipped and the point measured slip torque. The point is rejected and every heavier mass skipped. |
| Deflection per point | within `cal_max_point_deviation_frac` (25 %) of what earlier points predict | Catches a load that never reached the sensor, e.g. a mass resting on the floor. The point is rejected and offered for a retake. |

Set against the two 2026-12-01 batteries, and kept in `Config` so another rig or mass set can
retune them.

---

## 6. Derived quantities: inertia and friction in newton-metres

With `J · α = τ_friction + τ_brake`, subtracting a brake-off run from a braked one removes friction
entirely, and once `J` is known the headline slope becomes physical:

```
J = Δτ_brake / Δα          τ_friction = J · 2π · slope_rev_s2        (α = 2π · slope_rev_s2)
```

`Δτ_brake` comes through `k`, so the first inherits the sensor's scale. In fact spin-down plus
sensor can only ever fix the **ratio** `J / k`, because `k · Δcounts = J · Δα`; one absolute must
come from outside, the masses or CAD. **In routine use `J` is the CAD value** and this is the
cross-check (0.99–1.06× CAD on 2026-12-01, good to ~10 %).

**Consistency check.** The same friction should appear on the sensor during a brake-off coast-down,
and since the two routes share no instrument, agreement validates both calibrations while
disagreement localises the fault. **On this rig it is inconclusive for friction:** the sensor reads
55–122 % of the encoder's value depending on the zero (assumption 14). For brake torques, where the
zero matters far less, the two agree within 1–5 % at setpoints 4000–8000 with `k` = 4.73, and
within 11 % across `k`'s whole range. That is the range the push bias barely touches
(assumption 13).

---

## 7. Safety

| Quantity | Value |
| --- | --- |
| Sensor capacity (RTS-10) | 10 in-oz = **0.0706 N·m** |
| Sensor **safe overload** (150 %) | 15 in-oz = **0.106 N·m** |
| Brake rated torque (B1, 100 % current) | 16 oz-in = **0.113 N·m** |
| Ratio | **brake = 1.6 × sensor rated** |

> **The brake can destroy the torque sensor.** The margin is not thin, it is negative: at 100 %
> rated current the brake exceeds not just the sensor's rating but its safe overload. No setpoint
> ceiling is safe by arithmetic alone, so the guard must be on the *measured* torque.

The setpoint → current scale is now known here (§4), but it is a firmware and driver detail and the
pre-stress is a property of each assembly, so the sweep still starts low, climbs, and aborts on the
live reading. Mitigations, all implemented:

- **Firmware interlock.** `EnableTorqueLimit` (register 40) clears the setpoint when the sensor
  hits maximum, and `TorqueLimitState` must then be cleared before the brake responds again. Every
  sweep checks it after each point, and on a trip resets it and aborts rather than record unbraked
  coast-downs under braked setpoints.
- **Live guard.** Every sweep aborts once the reading leaves ±`brake_safety_fraction_fs` of FS
  around the **true zero** (`torque_zero_count`), not the fitted `r₀`, so pre-stress counts *with
  its sign*. **Until 2026-12-01 this never armed:** it tested `abs(raw) > r₀ + limit`, which only
  fires on counts going up, while braking here drives them down (they reached 1524).
- **Calibration gating.** A failed torque calibration never converts counts, and arms the guard
  only above `torque_guard_min_r2` (0.99): a ±70 % band needs `k` only to a few percent, and
  refusing a near miss would leave the sweep with no guard at all.
- Setpoint writes are clamped to `brake_max_setpoint_raw`, and the setpoint returns to 0 on exit,
  **including on exception**.

### Mass limits

At `R ≈ 78.8 mm` against 0.0706 N·m full scale:

| Mass at rim | Torque | % of full scale |
| --- | --- | --- |
| 5 g | 0.0039 N·m | 5 % |
| 10 g | 0.0077 N·m | 11 % |
| 20 g | 0.0155 N·m | 22 % |
| 35 g | 0.0270 N·m | 38 % |
| 50 g (heaviest default) | 0.0386 N·m | 55 % |
| **91 g** | **0.0706 N·m** | **100 % — rated capacity, do not reach** |
| 137 g | 0.106 N·m | **150 % — safe overload, destruction above** |

**The brake's hold limits the masses, not the sensor.** At the old 20000 hold the B1 slips at
≈ 38 mN·m, so 50 g (38.6) slipped every time; at 24000 it holds ≈ 54–57 mN·m, giving 50 g a ~40 %
margin and fitting `k` across the whole brake sweep instead of extrapolating from 27 mN·m. That
capacity is extrapolated past the highest measured setpoint, but if it falls short the slip check
ends the climb.

**The hold setpoint does not load the sensor.** A held mass puts `m·g·R` through it whatever the
setpoint, which only sets how much the brake *could* resist. It matters in one case, the wheel
forced by hand against the hold, bounded by the brake's capacity at ≈ 100–103 % of rated (§4).

**Which side the mass hangs on matters at 50 g.** On the usual side it opposes the ≈ 15 mN·m
pre-stress and the sensor carries ≈ 34 % of rated; on the other side the two add to ≈ 76 %, above
the 70 % policy, so keep 35 g as the heaviest there (for example when testing assumption 12). The
code also refuses anything above `torque_safety_fraction_fs` (80 % → 73 g, derated for pre-stress
to ≈ 54 g here), and the CLI prints the implied limit before the first point.

> The sensor is destroyed somewhere above **137 g**. A 500 g weight, an unremarkable thing to have
> on a bench, is 5.5× rated and 3.6× the destruction point.

### Shear, overhung load and handling

The RTS-10 also limits **shear to 40 oz (1.13 kg)** and **overhung moment to 60 oz-in**. The
hanging mass's weight is radial load, carried by the 35 mm roller bearing, which exists to keep it
off the sensor (3 % of the shear limit at 35 g). This is why the string hangs from the **wheel**,
never from anything mounted directly to the sensor. From the assembly document:

- Rotating either side plate **more than one degree** relative to the sensor body causes
  **permanent damage**.
- Never hold the sensor body while applying torque; support the bearing plate or encoder case.
- Add and remove masses **gently**: a dropped mass shock-loads far above its static value.
- Watch the live reading while loading.

---

## 8. Summary of assumptions

After the two batteries of 2026-12-01 and one sweep on 2026-11-30. **Confirmed**: the data supports
it. **Fixed**: the data showed it false and the code corrects or avoids it. **Open**: untested, or
false with the cause unknown. **By argument**: safe from first principles, not measured.

### The routine friction measurement

`frictest characterize` rests on these three alone, which is why it needs no masses.

| # | Assumption | Status | Evidence, or what would falsify it |
| --- | --- | --- | --- |
| F1 | Friction is constant (Coulomb), so a coast-down is a straight line | **Confirmed** | Decays straight, R² 0.988–0.998. Slope changes under 5 % across launch speeds within a run (0.8 % over 1.2× in run 1, 4.3 % over 1.4× in run 2), and falls slightly with speed, the opposite of viscous drag. Fails `characterize` below `characterize_min_r2` |
| F2 | The CAD inertia `J` is right | **Confirmed to ~10 %**; CAD by decision | Mass-anchored `J` = 0.99× and 1.06× CAD at setpoints 4000 and 8000 (§9; 9 % lower at the low end of `k`). A `J` error cannot explain a sensor shortfall: it would scale friction and brake torques alike, and would need `J` *below* CAD, where every unmodelled part adds inertia. A falling-mass measurement is **rejected**: the string snatching taut shock-loads the sensor. `compare-wheels` remains the optional finer test |
| F3 | The mouse adds no meaningful friction | **Open** (argued) | Head-fixed, 21–25 g, so bearing load is small; not measured. Test: load the wheel and repeat |

### Calibration (validation only)

| # | Assumption | Status | Evidence, or what would falsify it |
| --- | --- | --- | --- |
| 1 | Sensor response is linear | **Confirmed** within mass tolerance | Nonlinearity 1.88 % FS against a 2.02 % limit (§5). Smaller bends are hidden by ±5 % masses |
| 2 | Zero is stable within a session | **Confirmed** | Zero return 5.7 counts, inside the noise and scatter floor; heat accounts for < 1 count |
| 3 | No hysteresis in the load path | **Confirmed** | Up/down gap 0.97 % FS (limit 2 %) |
| 4 | String tangential and vertical | By argument | Second order; negligible below ~5° |
| 5 | Sensor is never overloaded | **Confirmed** (one direction) | Peak total torque ~32–35 % of rated. Guard now two-sided (§7) |
| 6 | Brake torque is speed-independent | **Confirmed** | Torque flat with speed within each coast-down; slip power ≤ 0.3 W |
| 7 | Running torque, not breakaway, is measured | By procedure | Always measured while slipping |
| 8 | Remanence is avoided by always approaching from zero current | **Confirmed** | Brake up/down gap 0.64 % FS (limit 8 %) |
| 8b | ~~The brake has one usable gain~~ | **False for the B1**; handled | Convex across the reachable range, so a degree 2–3 curve is returned |
| 9 | Wheel does not slip during a static point | **Fixed** | 50 g exceeded the ~38 mN·m hold at setpoint 20000; one slipped, landed, and was fitted at the zero reading (R² 0.31). Now: slip counted from settling, a deflection check against earlier points, a retake, and a slip ends the climb |
| 9b | Each nominal mass is the load actually hung | **Open** beyond ±5 % | Against the 5–20 g scale, "35 g" acted like 36.7–39.5 g in its four loadings. `k` from 5–20 g agreed to 1.3 % across runs. Weigh the loads as hung to do better |
| 10 | Nothing but the brake changes between paired coast-downs (§9) | **Fixed** | Brake-off decay drifted 108 % of the friction signal across one sweep (2026-11-30). Now interleaved and fitted out |
| 11 | Every coast-down is fitted over the same speed band | **Fixed** | Ascending/descending speeds differed 24 % (2026-11-30). Now a closed speed band |
| 12 | The rig behaves the same whichever way the wheel turns | **Open** | Every push so far went one way; the other torque sign was never calibrated. Direction is recorded and a mixed sweep warns |
| 13 | A fitted coast-down contains only free decay | **Fixed**, not yet confirmed on the rig | Spin-down/sensor fell from 1.01 (4000) to 0.65 (16000): the push flattened the braked coast-downs. Now fitted from the speed peak |
| 14 | All of the wheel's retarding torque crosses the sensor | **Open**, unresolved | The sensor's share is 55–122 % depending on which reading is the zero. Friction is taken from the encoder |

### Assumption 12 — Rotation direction

Every speed here is an absolute value, and the wheel is pushed by hand, so direction was never
constrained or recorded: the assumption was invisible rather than tested. It is not obviously true.
Bearing drag can differ by direction, and with a pre-stressed mount the two directions sit on
opposite sides of the pre-stress, different parts of the sensor's curve, only one of which was
calibrated. A sweep mixing directions averages two rigs into one curve.

`rotation_direction()` now records ±1 on every `TrialResult` and `SpindownPoint`. Nothing consumes
it, so no result changes; it exists so the assumption can be checked and a mixed sweep says so.

**Falsified by:** a block of coast-downs each way, then comparing the brake-off slopes. A difference
beyond run-to-run scatter makes direction part of the procedure.

### Assumption 13 — The coast-down fit sees only free decay

`record_spindown` used to fit every sample in the speed band, including those taken while the hand
was still pushing. The push lasts 40–100 ms: ~5 of ~300 samples with the brake off, biasing the
slope ~2 %, but the braked coast through 0.5–2 rev/s is only ~15–25 samples, so the push flattens
the fit. Simulation predicts 0.63× of the true deceleration at 4 rev/s² and 0.47× at 6.7 rev/s².

On 2026-12-01 the spin-down/sensor ratio was 1.01 at setpoint 4000, 0.95 at 8000, 0.77 at 12000,
0.65 at 16000 and 0.68 at 20000: lower with more braking, as predicted. (These use `k` = 4.73 and
are 11 % higher at 4.30; the fall of about a third is the same either way.) The same bias inflated
the scatter between repeats (12000: 10.0–14.4 mN·m), which failed the curve fit and the shape
comparison (R² 0.989).

The fit now starts at the speed peak (`release_index`, 3-sample mean), which simulation puts at
0.99×, and every raw trace is saved so this can be checked on real data.

**Falsified by:** spin-down torques still falling below the sensor's as the setpoint rises, after
re-running with the fix.

### Assumption 14 — The sensor sees all of the wheel's friction

Two runs put the friction at 1.60 ± 0.06 and 1.64 ± 0.04 mN·m by encoder. On the sensor that is
**~20 counts**, so the answer depends on which reading is the zero:

| Zero taken as | Run 1 | Run 2 |
| --- | --- | --- |
| The reading after each trial stops (what `run` reports) | 55–60 % | 57–63 % |
| The static zeros of the torque calibration, minutes earlier | 71–94 % | 96–122 % |

Each range spans `k` = 4.30–4.73 and, for the static zeros, the start and end of that calibration.
**The zero is not known to better than the signal:** the after-stop readings alone spread 13 and 19
counts within a run. Three candidate explanations, none confirmed:

- **Stiction locks torque in when the wheel stops,** putting the after-stop reading between the
  true zero and the spinning reading. Every after-stop mean was below the static zero, which fits,
  and on this reading the shortfall is not real. Caveat: the static zeros were taken with the brake
  holding, minutes apart.
- **A parallel load path.** Something on the live side (encoder cable, brake leads, encoder case,
  bearing plate) touches ground and carries torque around the sensor.
- **A dead band in the mount.** Friction in a bolted joint absorbs small torques before the element
  strains.

The 5 g static points read as 4.3–5.1 g, inside the mass tolerance, so they support none of these.

**Test it:** push **one way for five trials, then the other way for five**. Locked-in stiction flips
sign with direction, so the after-stop readings straddle the true zero and their mean finds it,
while a bypass or dead band would leave the shortfall in both directions. The same run tests
assumption 12. If a shortfall survives, free every cable on the live side and repeat.

---

## 9. The spin-down brake calibration: no masses, no torque sensor

Instead of *reading* brake torque off the sensor, let the wheel coast and watch how much faster it
stops. This works before any calibration masses exist, and since it shares no instrument with the
static method, running both is a genuine cross-check.

```
J · α(u) = τ_friction(v) + τ_b(u)

τ_b(u) = J · 2π · ( |slope(u)| − |slope(0)| )        [N·m]
```

Differencing against a brake-off run cancels friction exactly. The only instrument is the encoder:
a counter, with no gain to drift, no zero to shift and no mount to pre-stress. The response's
*shape* (convexity, knee, remanence, speed dependence, driver linearity) falls out of the slope
differences alone and is **independent of `J`**, which enters only as a scale multiplier. Two
things are lost:

- **Residual drag is invisible.** Subtracting the brake-off run removes zero-current drag along
  with bearing friction, so the intercept is zero by construction. `fit_brake_calibration` takes
  points from either method, so the printed "zero-current drag" line is labelled differently.
- **Absolute accuracy is only as good as `J`.** The code uses CAD (6.41 × 10⁻⁴ kg·m²,
  `f = J / mR² = 0.83`). The setpoints the push bias barely touches gave a mass-anchored `J` of
  0.99× CAD at 4000 and 1.06× at 8000. That is noisy, since the 4000 point carries only 46 counts,
  and due a repeat with the assumption 13 fix.

### Assumption 10 — The friction term is unchanged between runs

Bearing friction is speed dependent, so the comparison uses the same speed window, and the
speed-dependence test subtracts the brake-off run's *own* fast/slow tilt before attributing
curvature to the brake. Without that, viscous bearing drag would be reported as a speed-dependent
brake: a false failure of assumption 6.

**This failed on the 2026-11-30 sweep.** The brake-off baseline moved 1.127 mN·m over 116 s, both
start runs negative and both end runs positive, so systematic rather than scatter. Against that
sweep's 0–80 mN·m brake range it is 1.4 % and tolerable; against the **friction torque the
instrument exists to measure** (1.045 mN·m) it is **108 %**. The drift was larger than the signal.

Two baselines, one at each end, detect that but cannot correct it. So the sweep now **interleaves**
brake-off runs every `spindown_baseline_every` setpoints, and `baseline_drift` fits the brake-off
decay against time, referencing each point to the baseline *at its own timestamp*. This makes drift
a correction rather than a confound, but only a linear one: above
`spindown_max_baseline_drift_frac` the run says so and asks for a settled rig.

**Falsified by:** a changed brake-off slope between the start and end of a sweep, meaning the
bearing warmed, the wheel was touched, or something is rubbing.

### Running both: the comparison measures J

```
τ_static(u) = J · ( α(u) − α(0) ) + τ_offset
```

Regressing one method on the other **measures `J`**, which neither gets alone, with the intercept
capturing what the spin-down subtraction discards: bearing plus residual brake drag. That
regression's `R²` is the cross-validation worth trusting because it is **scale-free**: it asks
whether both methods see the same curve *shape*, which neither `J` nor the sensor's gain can
influence.

| Criterion | Threshold | Why this number |
| --- | --- | --- |
| Shape agreement `R²` | ≥ 0.99 | Scale-free, so it tests the one thing both methods must agree on regardless of `J`, `k` or `r₀`. Below it, one is measuring something that is not brake torque. |
| Coast-down `R²` | ≥ 0.98 | A clean decay is near-linear in speed. A curved one means the brake is grabbing, the push was too soft, or the wheel was touched. |
| Implied / CAD `J` | within 2× | A note, not a failure, and a gross check: the implied `J` carries the sensor's `k` (±5 %), so it tests CAD to ~10 %, no better. `compare-wheels` is the finer test. |

---

## 10. Comparing two wheels: validating the CAD inertias

`frictest compare-wheels` swaps between two wheels of known CAD inertia and measures the ratio
dynamically. With the brake torque equal for both:

```
(J_a + J_fixed) · Δα_a(u)  =  τ_b(u)  =  (J_b + J_fixed) · Δα_b(u)
          ⇒   J_b / J_a  ≈  Δα_a(u) / Δα_b(u)
```

Each wheel's own brake-off run is subtracted inside its own block, so **the friction term cancels
per wheel**. A heavier wheel drags more, and that drag never reaches the result, which is what
makes comparing wheels of different mass legitimate.

**It measures a ratio, nothing absolute.** The torque sensor takes no part, so `k` is untouched. It
tests one thing: are the two CAD models consistent with how the rig decelerates? At the rig's
measured 2.4 % trial scatter, simulation puts the resolution at **≈ 1.1 % with 10 repeats per
setpoint**, so `wheel_compare_tol_pct` defaults to 3 %.

**It cannot measure `J_fixed`** (brake rotor, shaft, encoder). Solving the same pair for it is
catastrophic cancellation: `J_fixed` is ~0.02 % of the wheel, and simulation puts the 1σ spread at
**265–539× the value itself**. The B1 datasheet (11 × 10⁻⁷ lb·in·s²) already bounds it as
negligible, so the code ignores it rather than fitting it.

**Blocks interleave** A, B, A, B rather than grouping. `τ_b(u)` being equal across blocks is the
method's load-bearing assumption, and the brake failed its own repeatability check on 2026-11-30,
so grouping would let brake drift pose as an inertia difference: exactly the quantity being
measured. `--blocks` trades wheel swaps against that risk.
