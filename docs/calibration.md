# Calibration: theory and assumptions

How FricTest turns raw ADC counts into newton-metres, and the commanded brake setpoint into a
known torque. This document states the physics and — more importantly — every assumption the
methods rest on, together with the measurement that would falsify it. The code in
`src/frictest/calibration.py` implements exactly these models and reports exactly these checks.

**Sources.** Mechanical arrangement and part numbers come from the assembly instructions
(0326-AIND Wheel Assembly). Transducer specifications come from `docs/datasheets/`:
the Transducer Techniques RTS series sheet, the Placid Industries B1 sheet, and the CUI AMT10
encoder sheet. Every capacity quoted here is taken from those sheets, not assumed.

### Key numbers at a glance

| Quantity | Value | Source |
| --- | --- | --- |
| Torque sensor capacity (RTS-10) | **10 in-oz = 0.0706 N·m** | RTS sheet, capacity table |
| Sensor safe overload | **150 % of rated** = 0.106 N·m | RTS sheet |
| Sensor nonlinearity / hysteresis | 0.1 % / 0.1 % of rated output | RTS sheet |
| Sensor temp. effect on zero | 0.005 % of R.O. per °F | RTS sheet |
| Brake rated torque (Placid B1) | **16 oz-in = 0.113 N·m** at 100 % rated current | B1 sheet |
| Brake torque range | 0.6 to 16 oz-in | B1 sheet |
| Brake coil (12 V version) | 87 Ω, 0.13 A at 100 % | B1 sheet |
| Brake continuous slip power | **3.5 W**, case max 160 °F | B1 sheet |
| Brake response (unforced) | 8 ms | B1 sheet |
| Encoder | AMT102-V, 2048 PPR × 4 = 8192 counts/rev | AMT10 sheet |
| Wheel radius | ≈ 78.8 mm (495 mm circumference) | BOM; **measure it** |

> **The brake outranges the sensor by 1.6×** (16 oz-in vs 10 oz-in), and at 100 % current it
> exceeds even the sensor's 150 % safe overload. This single fact drives every safety measure
> in §7.

---

## 1. The load path: what the sensor actually measures

The torque sensor is a **Transducer Techniques RTS-10 reaction torque sensor**. A
*reaction* sensor does not rotate. It is bolted between two structures and measures the torque
transmitted from one to the other. Following the assembly order, the mechanical chain from the 
wheel to ground is:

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

The wheel shaft is carried by the 35 mm roller bearing in the bearing support mount,
which is itself on the sensor's *live* side. Therefore:

> **The RTS-10 measures the total retarding torque acting on the wheel** — magnetic brake drag
> plus shaft bearing friction — reacted into ground.

Two consequences dominate the design of both calibration procedures:

**(a) The sensor reads what we want.** The quantity the whole project is trying to measure, the
friction torque opposing the wheel, is exactly the quantity crossing the sensor. No inertial
correction, no subtraction of a drive torque.

**(b) A static load reaches the sensor only if the wheel is held.** Hang a mass from a string at
the wheel rim with the brake de-energised, and the wheel simply accelerates downward; the only
torque crossing the sensor is the small residual drag. The applied torque appears at the sensor
**only when the wheel is stationary and the brake is transmitting it**. So:

> Static torque-sensor calibration **requires the brake energised** hard enough to hold the mass.

This is not a compromise — it is exact. In static equilibrium the torque transmitted through the
brake equals the applied torque, whatever the brake's setpoint, because the brake is not slipping.
The setpoint only has to supply enough *capacity*. The sensor therefore reads `m·g·R` and nothing
else. The code verifies the no-slip condition directly by requiring the encoder not to move during
the averaging window.

### Signal conventions

The `Torque` register is **midscale-offset**, not zero-centred. The assembly document (p. 9, 11)
specifies a reading of **≈ 2048 counts at zero torque**, an acceptance band of 2000–2096 after
assembly, and an absolute never-exceed range of 1500–2500 during handling. That band is a
*mounting pre-stress* specification, not the measurement range: it says the structure must not be
bolted up with built-in torque. The zero point is a property of each assembly and of the
amplifier, so `r₀` is always **fitted, never assumed**, even though 2048 is a good starting guess
and a useful sanity check.

The ADC is 12-bit (0–4095) and the signal is bipolar: counts move up or down with the sign of the
torque. On this rig, braking torque drives them *down*.

> **2048 fixes the zero, not the scale.** These are independent numbers, and conflating them is
> the easiest mistake to make here. The counts-per-N·m is set by the **amplifier gain**, which no
> document in this repository records. 2048 counts is half the ADC range — it is *not* the rated
> full scale, and `torque_full_scale_nm / 2048` is **not** a valid scale factor. Plausible gains
> span at least a 3× range: if the amplifier were set so rated full scale used the whole
> 2048-count half-range, a legitimate 150 % overload (which the RTS sheet permits) would clip at
> the rail before it could be measured, so the gain is probably lower than that — but how much
> lower is unknown. `k` comes from §3 with known masses and from nowhere else.

A corollary worth stating plainly: **until a torque calibration exists, no raw reading can be
converted to N·m at all.** A reading far from the rails proves only that the ADC is not clipping.
It says nothing about whether the sensor is within its *mechanical* rating, which is a property of
strain in the element, not of the number the ADC happens to report.

---

## 2. Torque sensor model

### Model

```
τ = k · (r − r₀)
```

| Symbol | Meaning | Units |
| --- | --- | --- |
| `τ` | torque crossing the sensor | N·m |
| `r` | raw `Torque` register reading | counts |
| `r₀` | reading at zero torque | counts |
| `k` | sensitivity | N·m / count |

This is the whole model: a straight line. The calibration's real work is not finding `k` — any two
points do that — but **demonstrating that the straight line is justified**. Every assumption below
is paired with the number that tests it.

### Assumption 1 — Linearity

*Claim:* the sensor and its amplifier are linear over the working range.

*Why it is reasonable:* the RTS-10 is a bonded strain-gauge bridge. Strain is linear in applied
torque to well under 0.1 % as long as the material stays elastic, and the bridge output is linear
in strain. Nonlinearity in such a chain almost always comes from the amplifier or from the ADC, not
the transducer.

*Test:* fit all points by least squares, then report

- **residual RMS**, in counts and in % of full scale;
- **maximum nonlinearity** = largest single residual, as % FS.

A curved response shows up as residuals with a systematic sign pattern (negative at the ends,
positive in the middle, or vice versa) rather than scattered ones. Pass threshold: **≤ 1 % FS**
(§5).

### Assumption 2 — Time invariance within a session

*Claim:* `r₀` does not move appreciably during the calibration.

*Why it needs testing:* strain-gauge bridges drift with temperature, and this assembly is bolted
to aluminium that warms whenever the brake is energised. The brake is energised throughout this
procedure, so thermal zero drift is a live risk, not a theoretical one.

*How much to expect:* the RTS datasheet gives **0.005 % of rated output per °F** for the zero.
Full scale is about 2000 counts, so a 10 °F rise moves the zero by roughly **1 count** — small,
but the same order as the fit residuals on a clean sweep, which is exactly why the drift check
has to clear the noise floor as well as the residual scatter.

*Test:* record a **zero point at the start, at the turnaround between the two legs, and at the
end**. (The turnaround is free: the masses must come off anyway to restart the sweep.) The spread
across those zeros is reported directly. If it exceeds both twice the fit residual RMS *and* the
per-point reading noise, the fit is drift-limited and the procedure must be shortened or the brake
duty reduced. Both floors matter: a zero return inside the noise is not evidence of drift, however
small the fit residuals happen to be.

### Assumption 3 — No hysteresis

*Claim:* the reading at a given torque does not depend on whether that torque was reached from
above or below.

*Why it needs testing:* the dominant source here is **not** the transducer but the **bearing and
the brake particles**. Static friction in the 35 mm roller bearing lies *inside* the load path:
when a mass is hung, some of the applied torque can be reacted by bearing stiction rather than
transmitted onward to the sensor. That fraction depends on the loading history.

*Test:* walk the mass sequence **ascending then descending** and report the largest difference
between the up-leg and down-leg readings at the same mass, as % FS. Pass threshold: **≤ 2 % FS**.

> This hysteresis number is the single most informative diagnostic in the whole procedure. It is
> the dominant systematic error, and it also bounds how well any *static* torque measurement on
> this rig can ever be trusted.

### Assumption 4 — Geometry

*Claim:* the string leaves the wheel tangentially and hangs vertically, so the torque is exactly
`m·g·R`.

*Why it is safe:* a misalignment of angle θ multiplies the torque by `cos θ`. At θ = 1° that is an
error of 0.015 %; at 5°, still only 0.4 %. The error is **second order** — it vanishes to first
order in θ — so it is negligible compared with the mass and radius uncertainties below. Do not
spend effort aligning the string beyond "looks vertical by eye".

### Assumption 5 — The sensor is not overloaded

See §7. The RTS-10's **10 in-oz = 0.0706 N·m** capacity (datasheet) is reached with about **91 g**
hung at the rim, and its 150 % safe overload at about 137 g. The code takes the capacity from
`Config.torque_full_scale_nm` and refuses masses beyond `Config.torque_safety_fraction_fs` of it.

---

## 3. Generating a known torque

```
τ = m · g · R
```

with `m` the hanging mass, `g` the local gravitational acceleration (9.80665 m/s² is fine to
0.03 % anywhere on Earth; Seattle is 9.8073) and `R` the radius at which the string leaves the
wheel.

### Why the wheel's own mass does not appear

A frequent and reasonable question is whether a heavier wheel would help, or whether the wheel's
weight can serve as the known load. It cannot:

> **The wheel's weight produces no torque about its own axis.** Its centre of mass sits on the
> rotation axis, so the moment arm is zero. A wheel ten times heavier applies exactly the same
> torque to the sensor at rest: none.

What a known mass gives you is a known **force**, and a force only becomes a torque when it acts
at a **distance** from the axis. Hence the string at radius `R`.

### Where wheel mass *does* matter

Wheel mass enters through its **moment of inertia** `J`, and there it matters twice:

1. **Signal quality in the friction measurement.** The coast-down duration scales with `J`: a
   larger `J` means a longer decay, more samples, and a better-conditioned slope fit. If the
   existing trials look short and noisy, more rim mass is a legitimate fix.
2. **Converting the result to physical units.** `J` is precisely the constant that turns the
   project's headline `slope_rev_s2` into a friction torque (§6).

`J` is *measured*, not weighed — see §6 — because what matters is mass distribution, not total
mass.

### Error budget

The uncertainties combine in quadrature:

```
στ/τ = √( (σm/m)² + (σR/R)² )
```

`g` contributes nothing at this precision. With a 0.1 g jeweller's scale and a 20 g mass,
`σm/m = 0.5 %`. With `R ≈ 78.8 mm` known to ±0.5 mm, `σR/R = 0.6 %`. **Radius dominates**, so:

> Measure `R` properly: run a tape around the wheel *where the string will actually sit*, read the
> circumference `C`, and use `R = C / 2π`. Measuring a circumference is far more accurate than
> measuring a radius, because the 2π divides your error down.

The BOM gives the rubber surface as 40 × 495 mm, so `R ≈ 495 / 2π ≈ 78.8 mm` before the rubber's
own thickness — a good cross-check on your tape measurement, not a substitute for it.

### Procedure

1. Energise the brake to a setpoint comfortably able to hold the largest planned mass.
2. Record a zero (no mass) and let it settle.
3. For each mass, ascending: hang it, wait `cal_settle_s`, average for `cal_average_s`, and
   **verify the encoder did not move** (no slip → the equilibrium assumption holds).
4. Repeat descending.
5. Record a final zero.

---

## 4. Brake model

The commanded quantity is `BrakeCurrentSetPoint` (register 37, U16, write-only). There are two
links in the chain to physical torque, and they are fitted separately because they fail
differently.

### Link 1 — Driver: setpoint to coil current

```
i = a · u + b
```

with `u` the raw setpoint and `i` the raw `TorqueLoadCurrent` reading (register 34). This should be
very nearly perfect — it is a current-control loop, and the firmware reports its own measured
output current. A deviation is diagnostic rather than something to model around: it means the
driver is saturating, or the 24 V supply is sagging, or the coil is open. Fitting it separately
means a brake-torque nonlinearity can be attributed to the *brake* rather than silently absorbed
into the driver's gain.

### Link 2 — Brake: coil current to torque

```
τ_b = τ_drag + k_b · i          (below saturation)
```

**This linear model is a local approximation, not the brake's actual law.** The B1 datasheet's
prose says "torque is proportional to input current (see torque graph)" — but its own graph
contradicts the word *proportional*. The published curve is **convex at low current** (a toe:
at 20 % of rated current the torque is only ~1 of 16 oz-in, not the ~3.2 proportionality would
give) and **flattens toward saturation** near 100 %. It is straight only through the middle.

So there is no single constant relating setpoint to torque across the whole range. What there is,
and what the calibration finds, is a **gain plus the window over which that gain is valid**:

```
τ_b = τ_drag + k_b · i          (valid only between linear_from and linear_to)
```

The code locates that window as the longest contiguous run of points that stays straight within
tolerance. Searching for a *saturation knee alone would be wrong*: it would fit a line straight
through the low-current toe, producing a gain that is wrong everywhere and a knee in the wrong
place. The curve bends at **both** ends and both must be excluded.

### How bad is it, and why the calibration returns a curve

Reading the datasheet's lower curve off the graph and fitting it:

| Candidate 4-point window | torque span | worst deviation from a straight line |
| --- | --- | --- |
| 0–30 % rated current | 1.6 oz-in | 8.8 % of span |
| 20–50 % | 2.9 oz-in | 4.5 % of span |
| 40–70 % | 4.8 oz-in | 4.2 % of span |
| 70–100 % | 8.4 oz-in | 2.4 % of span |

**No window is straight.** The response only approaches linearity near rated current — and that
part is unreachable here, because the sensor's safety limit (7 oz-in) is hit at about **67 % of
rated current**. Over the range this rig can actually use, the brake is convex throughout.

A single straight line through the whole response is wrong by roughly **100 %** in gain. So the
calibration fits and reports a **curve**: the lowest-degree polynomial (1 → 2 → 3) that fits
within tolerance. Degree 1 is tried first, so a genuinely linear brake still reports a straight
line rather than a fitted wiggle. `torque_at()` evaluates the curve, and `setpoint_for_torque()`
inverts it numerically — which is what makes the brake usable as a *commanded torque source*
rather than just a characterised one.

The single gain `k_b` is still reported, because it is what "the constant relating the command to
the force" means when one is wanted, but it comes with the window it is valid over, and a
nonlinear response is recorded as a **note rather than a failure**: it is the expected behaviour
of this part, fully modelled, not a fault.

### Setting the setpoint ceiling

`Config.brake_max_setpoint_raw` ships as a conservative guess, because the raw setpoint → coil
current scaling is unknown before calibration. **After a successful brake calibration, set it
from the measurement**: `setpoint_for_torque(safe_torque_limit_nm)` gives the highest setpoint
that keeps the sensor inside its safety fraction. That method refuses any torque above the limit
outright — the brake can deliver more than the sensor survives, so a reachable setpoint is not
the same as a safe one.

Two further deviations are expected and are fitted, not ignored:

- **Zero-current drag `τ_drag`** — the intercept. The particles exert some drag even at zero
  current, typically 1–3 % of rated torque. But note what the intercept actually contains: because
  the RTS-10 sits in the *whole* retarding path (§1), it reads brake drag **plus shaft bearing
  drag**. So
  > `τ_drag` is not the brake's residual alone — it is the total friction the wheel feels with the
  > brake off.

  That is a feature, not a contamination: it is precisely the quantity the friction measurement is
  after, obtained here as a by-product and in newton-metres.
- **Saturation** — above some current the magnetic circuit saturates and torque stops rising. The
  **saturation knee** is reported as the first setpoint above the linear window, and the gain must
  never be extrapolated past it.

### Assumption 6 — Torque is independent of slip speed

*Claim:* `τ_b` does not depend on how fast the wheel is turning.

*Why it is reasonable:* the B1 datasheet states it outright — torque is "independent of RPM" —
and this is the headline property of a magnetic particle brake. Torque is set by the magnetised
particle chains, not by a velocity-dependent shear film.

*Where it stops holding:* the same sheet gives the limit, and it is thermal rather than
mechanical. Slip power is `HEAT (W) = RPM × TORQUE (oz-in) / 1356`, and the brake can dissipate
only **3.5 W continuously** (at rated torque that is 296 RPM). Beyond that the case heats, the
coil resistance rises, and the torque–current curve shifts. The calibration computes this power
for every point and fails if any exceeds the rating. At this rig's speeds — ~100 RPM at a few
oz-in — slip power is well under 1 W, so this is a guard rather than a live constraint.

*Why it is still tested:* at very low speed the particles can stick-slip, and at high speed and
sustained load, viscous and thermal effects appear. The claim is verified rather than assumed.

*Test:* **within** each coast-down, regress torque on speed. This is the well-conditioned form of
the test, and the reason matters: at a fixed setpoint the coil current is constant while the speed
sweeps across the whole window, so the regression isolates speed with everything else held still.
Comparing *mean* speeds *across* points does not work — every point is a push to roughly the same
peak, so their mean speeds differ by a few percent while their torques differ by a factor of
several, and the resulting slope is dominated by noise.

The per-point slopes are combined into one number: the torque swing attributable to speed over the
sampled range, as a fraction of full scale. A value above `brake_speed_residual_tol` means the
assumption has failed and the measurement must be confined to a narrower speed band.

### Assumption 7 — Measure while slipping, not while held

*Claim:* the number we want is the **running** torque.

A stationary, held brake reports its **breakaway** torque, which is higher, history-dependent, and
not what retards a spinning wheel. Brake calibration therefore uses a coast-down: push the wheel,
and average the torque over the window where speed exceeds `brake_min_speed_rev_s`. This is also
why §3's static procedure is valid for the *sensor* but useless for the *brake*: holding a mass
tells you about the sensor's scale, not about the brake's characteristic.

### Assumption 8 — Hysteresis and thermal drift are separable

*Claim:* magnetic remanence and heating can be told apart.

Magnetic particle brakes show **remanence**: torque at a given current depends on the current
history, because the particles retain magnetisation. Independently, coil heating raises resistance
and shifts the torque–current curve, and heating accumulates monotonically with time.

**How large is the remanence here?** Large enough that the manufacturer does not treat it as an
error term at all. The B1 datasheet prints **two separate torque curves** and instructs:

> "Use the lower curve when approaching a current value from 0 amps. Use the upper curve when
> approaching a current value from 100 % rated current."

Read off that graph, the two curves differ by several oz-in in the mid-range — on the order of
**10–20 % of the torque sensor's full scale**. This has a direct consequence for the code:

> Applying the torque sensor's own hysteresis threshold (2 % FS, §5) to the *brake* would fail
> every honest calibration. The brake gets its own, much looser threshold
> (`brake_max_hysteresis_pct`), and it tests something different — see below.

*The mitigation is procedural, and it is the datasheet's own advice:* **always approach the
setpoint from the same direction.** The procedure drops the setpoint to zero and dwells there
before every point, so every measurement is taken on the *lower* curve. Remanence is then not
corrected for — it is avoided.

*Test:* with that protocol in place, the ascending and descending legs should agree, because both
approach from zero. So the up/down gap no longer measures the brake's remanence; it measures
**whether the zero-current dwell is actually working**. A large gap means the dwell is too short
to reset the particles. Thermal drift is distinguished from it by correlating with *elapsed time*
rather than sweep direction, which the recorded timestamps make possible.

---

## 5. Validity criteria

A calibration that is merely *computed* is worthless; it must be *accepted*. The code returns an
explicit `valid` flag plus the list of failures, rather than a number the caller may use blindly.

| Criterion | Threshold | Why this number |
| --- | --- | --- |
| Fit `R²` | ≥ 0.999 | A strain-gauge bridge on a dead-weight load is an exceptionally clean measurement. Anything below this means a mechanical problem — a rubbing string, a slipping wheel, a loose bolt — not sensor noise. |
| Max nonlinearity | ≤ 1 % FS | The RTS datasheet specifies 0.1 % of rated output, so the transducer has a 10× margin. The remaining 0.9 % is the budget for the amplifier, the ADC and the rig, and the threshold still catches a genuinely bent response. |
| Hysteresis (up vs down) | ≤ 2 % FS | The sensor's own hysteresis is specified at 0.1 %, so anything approaching 2 % is the *rig*, not the transducer — bearing stiction in the load path. Above 2 % the bearing is binding and static readings cannot be trusted. |
| Brake hysteresis | ≤ 8 % FS | Deliberately much looser, and measuring something else: with the zero-current dwell protocol every point sits on the datasheet's lower curve, so this tests whether that dwell is resetting the particles (§4, assumption 8). The brake's intrinsic remanence is 10–20 % FS and would fail the sensor's threshold every time. |
| Brake linear region | ≥ 2 % FS residual band | The B1 curve bends at both ends, so the fit reports the window it is valid over rather than a single global gain. |
| Slip power | ≤ 3.5 W | The brake's continuous dissipation rating. Beyond it the case heats and the torque–current curve shifts under you. |
| Zero return | within max(2 × residual RMS, point noise) | If the zeros disagree by more than both the fit scatter and the reading noise, `r₀` is not constant over the session and the fit is drift-limited. Both floors are needed: with very clean residuals, the scatter alone would flag ordinary noise as drift. |
| Encoder movement per point | 0 ticks (within `stop_max_ticks`) | Any creep means the brake slipped and that point measured slip torque, not applied torque. The point is rejected, not averaged in. |

These are **starting values**. The hardware is untested (see the README), so expect to tune them on
the bench; they live in `Config` for that reason.

---

## 6. Derived quantities: inertia and friction in newton-metres

The two calibrations combine to give the project the physical units it currently lacks.

### Wheel moment of inertia

Run coast-downs with the brake off and with the brake at a known setpoint. The rotational equation
of motion is

```
J · α = τ_friction + τ_brake
```

Subtracting the two runs removes the unknown friction term entirely:

```
J = Δτ_brake / Δα
```

where `Δτ_brake` is the calibrated brake torque (§4) and `Δα` is the change in angular
deceleration, in rad/s², between the two coast-downs. Note `α = 2π · slope_rev_s2`, since the
project's slope is in rev/s².

This is a far better route to `J` than weighing or CAD estimation, because it is a direct
dynamic measurement of the quantity that actually matters, and because it reuses the measurement
the instrument already makes well.

### Friction torque

With `J` known, the headline result becomes physical:

```
τ_friction = J · 2π · slope_rev_s2        [N·m]
```

This is what makes results comparable across wheels, across rigs and over time — which is the
point of calibrating at all.

### Consistency check

The friction torque computed this way should agree with the torque the sensor reads directly
during a brake-off coast-down (§1a says the sensor measures exactly this quantity). The two
routes are independent — one through `J` and the encoder, one through `k` and the strain gauge —
so their agreement validates both calibrations at once. A disagreement localises the fault.

---

## 7. Safety

The assembly document devotes a full-page warning to this sensor. The numbers below explain why.

### Overload arithmetic

All four figures are from the datasheets in `docs/datasheets/`.

| Quantity | Value |
| --- | --- |
| Sensor capacity (RTS-10) | 10 in-oz = **0.0706 N·m** |
| Sensor **safe overload** (150 % of rated) | 15 in-oz = **0.106 N·m** |
| Brake rated torque (Placid B1, 100 % current) | 16 oz-in = **0.113 N·m** |
| Ratio | **brake = 1.6 × sensor rated** |

> **The brake can overload and destroy the torque sensor.** This is not a hypothetical, and the
> margin is not merely thin — it is negative. At 100 % rated coil current the brake delivers
> 16 oz-in, which exceeds not just the sensor's 10 oz-in rating but its **15 oz-in safe overload**.
> There is no setpoint ceiling that is safe by arithmetic alone, so the guard has to be on the
> *measured* torque.

Because the raw setpoint → coil current scaling is a firmware detail and is not known until it has
been measured, the safe setpoint ceiling cannot be computed in advance. That is precisely why the
sweep starts low, climbs, and aborts on the live reading rather than trusting a precomputed limit.

Mitigations, all implemented:

- The firmware interlock `EnableTorqueLimit` (register 40) clears the brake setpoint when the
  torque sensor hits maximum. It is enabled by default and **the code keeps it enabled**. When it
  trips, `TorqueLimitState` must be cleared before the brake will respond again — a path the sweep
  handles explicitly.
- Every brake sweep aborts as soon as the reading exceeds `brake_safety_fraction_fs` of full
  scale, well below the interlock.
- `BrakeCurrentSetPoint` writes are clamped to `brake_max_setpoint_raw`.
- The brake setpoint is written back to 0 on exit, **including on exception**.

### Mass limits

At `R ≈ 78.8 mm`, and taking 0.0706 N·m full scale:

| Mass at rim | Torque | % of full scale |
| --- | --- | --- |
| 5 g | 0.0039 N·m | 5 % |
| 10 g | 0.0077 N·m | 11 % |
| 20 g | 0.0155 N·m | 22 % |
| 50 g | 0.0386 N·m | 55 % |
| **91 g** | **0.0706 N·m** | **100 % — rated capacity, do not reach** |
| 137 g | 0.106 N·m | **150 % — safe overload, destruction above** |
| 1 kg | 0.77 N·m | **1100 % — destroys the sensor** |

A default sweep of 5–50 g spans a useful fraction of range with margin, and the code refuses
anything above `torque_safety_fraction_fs` (80 % → 73 g). The capacity is now confirmed from the
RTS datasheet rather than assumed, but it still lives in `Config.torque_full_scale_nm`, and the
CLI prints the implied mass limit before the first point.

> Note the scale of the hazard: the sensor is destroyed somewhere above **137 g**. A 500 g weight
> — an unremarkable object to have on a bench near a calibration rig — is a 7× overload.

### Shear and overhung load

The RTS-10 also has non-torque limits: **max shear 40 oz (1.13 kg)** and **max overhung moment
60 oz-in**. The hanging mass's *weight* is a radial load, not a torque, and it is carried by the
35 mm roller bearing in the bearing support mount — which exists precisely to keep radial load off
the sensor. At 50 g the added shear is trivial either way, but this is the reason the string must
hang from the **wheel**, never from anything mounted directly to the sensor.

### Mechanical handling

From the assembly document, repeated here because it bears on calibration, not just assembly:

- Rotating either side plate **more than one degree** relative to the sensor body causes
  **permanent damage**.
- Never hold the sensor body while applying torque; support the bearing plate or encoder case.
- Add and remove masses **gently**. A dropped 50 g mass delivers a shock load far above its static
  value.
- Watch the live reading while loading, exactly as during assembly.

---

## 8. Summary of assumptions

| # | Assumption | Falsified by |
| --- | --- | --- |
| 1 | Sensor response is linear | nonlinearity > 1 % FS, or sign-patterned residuals |
| 2 | Zero is stable within a session | zero return > residual RMS |
| 3 | No hysteresis in the load path | up/down gap > 2 % FS |
| 4 | String tangential and vertical | second order; negligible below ~5° |
| 5 | Sensor is never overloaded | reading beyond `torque_safety_fraction_fs` |
| 6 | Brake torque is speed-independent (datasheet: "independent of RPM") | torque-vs-speed swing within a coast-down; slip power above 3.5 W |
| 7 | Running torque, not breakaway, is measured | — (procedural: always measured while slipping) |
| 8 | Remanence is avoided by always approaching from zero current | up/down gap > `brake_max_hysteresis_pct` |
| 8b | ~~The brake has one usable gain~~ — **false for the B1**, which is convex across the whole reachable range; the calibration returns a curve | a degree > 1 curve fit, reported as a note |
| 9 | Wheel does not slip during a static point | encoder moves more than `stop_max_ticks` |
| 10 | Nothing but the brake changes between the paired coast-downs (§9) | brake-off slope drifts across the sweep beyond `spindown_max_baseline_drift_frac` (**observed 2026-11-30**; now interleaved and fitted out); coast-down R2 below `spindown_min_r2` |
| 11 | Every coast-down is fitted over the same speed band, so sweep direction and speed are not confounded | ascending-vs-descending mean speed gap above `spindown_max_speed_mismatch_rev_s` (**observed 2026-11-30: 24 %**, which made assumptions 6 and 8 inseparable) |
| 12 | The rig behaves the same whichever way the wheel turns | coast-downs in opposite directions giving different slopes, or a sensor deflection of opposite sign; `direction` is now recorded per trial and per coast-down, and a mixed sweep warns |

### Assumption 12 — Rotation direction does not matter

Every speed in this project is an absolute value: `analysis.velocity`, `_wait_for_push` and
`record_spindown` all take `abs(tick_delta(...))`. The wheel is pushed by hand, so direction is
not controlled either. The result is that **direction was neither constrained nor recorded** — the
assumption was invisible rather than tested, which is the worst state for an assumption to be in.

It is not obviously true. Bearing drag can differ by direction if a race is loaded unevenly or a
seal drags. The reaction sensor is bidirectional about its zero, so the *sign* of its deflection
flips, and with a pre-stressed mount the two directions sit on opposite sides of the pre-stress —
different parts of the sensor's curve, and only one of them is where the calibration was fitted
(§3). A sweep that mixes directions averages two rigs into one curve.

`rotation_direction()` now records `+1`/`-1` on every `TrialResult` and `SpindownPoint`. Nothing
downstream consumes it — the fits still work in absolute speed — so this changes no result. It
exists so the assumption can be checked at all, and so a mixed sweep says so out loud.

**Falsified by:** pushing the wheel one way for a block of coast-downs and the other way for a
second block, then comparing the brake-off slopes. A difference beyond the run-to-run scatter
means direction has to become part of the procedure, not an accident of how the operator pushed.

---

## 10. Comparing two wheels: validating the CAD inertias

`frictest compare-wheels` swaps between two wheels of known CAD inertia and measures the ratio
dynamically. With the brake torque the same for both,

```
(J_a + J_fixed) · Δα_a(u)  =  τ_b(u)  =  (J_b + J_fixed) · Δα_b(u)
          ⇒   J_b / J_a  ≈  Δα_a(u) / Δα_b(u)
```

Because each wheel's own brake-off run is subtracted inside its own block, **the friction term
cancels per wheel**. A heavier wheel loads the bearing harder and drags more; that drag never
reaches the result. This is what makes comparing wheels of different mass legitimate.

### What it gives, and what it cannot

It measures a **ratio**, nothing absolute. The torque sensor takes no part, so no absolute torque
enters and `k` is untouched. It tests one thing: *are the two CAD models consistent with how the
rig actually decelerates?* Simulation at the rig's measured 2.4 % trial scatter puts the
resolution at **≈1.1 % with 10 repeats per setpoint**, so `wheel_compare_tol_pct` defaults to 3 %.

It cannot measure `J_fixed` (brake rotor, shaft, encoder). Solving the same pair for it is
catastrophic cancellation — `J_fixed` is ~0.02 % of the wheel, and simulation puts the 1σ spread
at **265–539× the value itself**. The B1 datasheet (11 × 10⁻⁷ lb·in·s²) already bounds it as
negligible, so the code ignores it rather than fitting it.

### Why the blocks interleave

Blocks run A, B, A, B… rather than all of A then all of B. The brake failed its own repeatability
check on 2026-11-30, and `τ_b(u)` being equal across blocks is the method's load-bearing
assumption. Grouping the blocks would let brake drift pose as an inertia difference — precisely
the quantity being measured. `--blocks` trades wheel swaps against that risk.

---

## 9. The spin-down brake calibration: no masses, no torque sensor

Section 4 measures brake torque by *reading* it off the reaction sensor. There is a second,
completely independent route that reads nothing: let the wheel coast and watch how much faster it
stops. This matters for two reasons — it works before any calibration masses exist, and because it
shares no instrument with the static method, running both is a genuine cross-check rather than a
repeat.

### Model

The equation of motion is the same one as §6:

```
J · α(u) = τ_friction(v) + τ_b(u)
```

At a fixed setpoint `u` the coast-down slope gives `α(u)`. Taking the difference against a
brake-off run cancels the friction term exactly:

```
τ_b(u) = J · 2π · ( |slope(u)| − |slope(0)| )        [N·m]
```

The only instrument involved is the encoder, which is a counter — it has no gain to drift, no zero
to shift and no mount to pre-stress. That is the method's real attraction.

### What this does and does not give you

Everything about the *shape* of the brake's response — convexity, the saturation knee, remanence
hysteresis, speed dependence, driver linearity — falls out of the slope differences alone and is
**independent of `J`**. Only the absolute scale needs `J`, and it enters as a single multiplier.

Two things are genuinely lost:

- **Residual drag is invisible.** Subtracting the brake-off run removes the brake's zero-current
  drag along with the bearing friction, because both are present in that run. The fitted intercept
  is therefore zero by construction, not by measurement. The static method reads it directly; this
  one cannot see it at all. `fit_brake_calibration` is given the points either way, so the printed
  "zero-current drag" line is labelled differently for each method.
- **Absolute accuracy is only as good as `J`.** A geometric estimate `J = f · m · R²` is good to
  tens of percent: `f` is 1 for a rim, 0.5 for a solid disc, and the code defaults to 0.75 with the
  uncertainty stated. This is a placeholder for a measured `J`, never a substitute.

### Assumption 10 — The friction term is unchanged between the runs

The subtraction is only valid if everything other than the brake is the same in both coast-downs.
Bearing friction is speed dependent, so the comparison is made over the same speed window, and the
speed-dependence test subtracts the brake-off run's *own* fast/slow tilt before attributing any
remaining curvature to the brake. Without that correction, viscous bearing drag would be reported
as a speed-dependent brake — a false failure of assumption 6.

**Falsified by:** repeating the brake-off run at the start and end of the sweep. A changed slope
means the bearing warmed, the wheel was touched, or something is rubbing.

**This assumption failed on the 2026-11-30 sweep.** The brake-off baseline moved by 1.127 mN·m
over 116 s — both start runs negative, both end runs positive, so systematic rather than scatter.
Against the brake's 0–84 mN·m range that is 1.3 % and tolerable; against the **friction torque the
instrument exists to measure** (1.045 mN·m) it is **108 %**. The drift was larger than the signal.

Two baselines, one at each end, can detect that but cannot correct it: they give no information
about the rig's state at any point in between. So the sweep now **interleaves** brake-off runs
every `spindown_baseline_every` setpoints, and `baseline_drift` fits the brake-off decay as a
function of time. Each point is referenced to the baseline *at its own timestamp* rather than to
a constant that is wrong at both ends. With one baseline the fit degrades to the old constant.

This converts drift from a fatal confound into a correction — but only a linear one. Above
`spindown_max_baseline_drift_frac` the run says so and asks for a settled rig: a linear patch over
a rig that is genuinely changing is still a patch.

### Running both: the comparison measures J

With both methods over the same setpoints, the sensor's torque and the measured deceleration are
related by one unknown constant:

```
τ_static(u) = J · ( α(u) − α(0) ) + τ_offset
```

Regressing one on the other therefore **measures `J`** — the quantity §6 wanted and that neither
method can get alone — with the intercept `τ_offset` capturing exactly what the spin-down
subtraction discards: bearing plus residual brake drag.

The `R²` of that regression is the cross-validation worth trusting, because it is **scale-free**.
It asks whether both methods see the same curve *shape*, which neither `J` nor the sensor's gain
can influence. Agreement there means neither instrument is making a shape error the other would
catch; disagreement localises the fault without either method having to be assumed correct.

| Criterion | Threshold | Why this number |
| --- | --- | --- |
| Shape agreement `R²` | ≥ 0.99 | Scale-free, so it tests the one thing the two methods must agree on regardless of `J`, `k` or `r₀`. Below this, one of them is measuring something that is not brake torque. |
| Coast-down `R²` | ≥ 0.98 | A clean decay is near-linear in speed. A curved one means the brake is grabbing, the push was too soft, or the wheel was touched. |
| Implied / assumed `J` | within 2× | Only a note, not a failure: a geometric `J` is expected to be off. The measured value is the one to keep. |
