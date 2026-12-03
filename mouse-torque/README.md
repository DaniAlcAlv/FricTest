# mouse-torque: wheel friction from behaviour sessions

Estimates a wheel's friction torque from the treadmill-board log that a behaviour rig records
during a real session: mouse on the wheel, brake off. No extra measurement is needed.

```powershell
.venv\Scripts\python.exe mouse-torque\analyze.py data\real-data-from-mice\<session> [...] `
    --inertia 878027_2026-12-02T222719Z=7.3482e-4
```

- **Input:** each session folder must hold `behavior/Treadmill.harp/Treadmill_35.bin` (the 250 Hz
  SensorData stream: encoder, torque, coil current).
- **Options:**
  - `--inertia SESSION=J` sets a session's wheel inertia; sessions not named use the config's
    wheel A, 6.41 × 10⁻⁴ kg·m².
  - `--k` sets the sensor scale (default 4.73 × 10⁻⁵ N·m/count, from the test rig).
  - `--ticks-per-rev` defaults to 8192.
- **Output:** `mouse-torque/results/<session>/` gets `summary.json`, `speed_bins.csv`,
  `coasts.csv` and `friction.png`, plus `results/summary.csv` across sessions.

**Many sessions at once:** `friction_table.ipynb` scans a folder, loads up to 50 sessions and
builds one row per session, using `session_table.py`, in about 0.5 s per session. Each row has:
- **Friction:** torque zero, running reading, coil current, friction in counts and mN·m with a
  95 % interval.
- **Quality:** chunk drift, viscous slope, rest load and reverse share.
- **Context:** subject, times, curriculum, reward, and the wheel, brake and sensor models from the
  session's metadata.
- **Running:** % time, speed and distance.

The table is also saved as `friction_table.csv` in the scanned folder.

## Method

**1. Sensor step (primary).** The reaction sensor sits between the brake body and ground. The
head-fixed mouse pushes the wheel, not the sensor, so with the brake off the sensor carries only
the friction generated on its live side. Friction opposes motion, so the reading takes one level
while the wheel turns the running way and another while it turns back.
- **Friction:** half the difference between the two levels is the Coulomb friction the sensor
  sees.
- **Zero:** their mid-point is the true zero, so no tare is needed. The at-rest reading can't
  serve as the zero, because a still mouse loads it.
- **Viscous drag:** would show as a slope of the reading against speed.
- **Robustness:** levels are 10 % trimmed means; the 95 % interval is a bootstrap over 1 s
  blocks, and the step is also given per 10 minutes.

**2. Encoder coasts (cross-check only).** friction = J × 2π × deceleration over straight decays
(≥ 1 s, R² ≥ 0.99, ≥ 0.15 rev/s). The mouse is always on the wheel, so a straight decay can still
include it braking or pushing.

## Results, first three sessions (2026-12-01/02)

| Session | Wheel | Sensor sees | = mN·m at k 4.73 × 10⁻⁵ | Total, if share = 64 % | Viscous | Encoder coasts |
| --- | --- | --- | --- | --- | --- | --- |
| 878027 | B | 24.4 counts (24.3–24.5) | **1.15** | 1.80 | +1.0 counts per rev/s | 15, median 3.25 mN·m |
| 880998 | A | 43.1 counts (43.0–43.3) | **2.04** | 3.19 | −1.1 counts per rev/s | 29, median 4.73 mN·m |
| 881000 | A | 32.8 counts (32.7–33.0) | **1.55** | 2.43 | −0.4 counts per rev/s | 0 |

- **The sensor step is precise and stable.** It moves less than ±1 count across 10-minute chunks.
  It also doesn't depend on speed from 0.02 to 1.7 rev/s: within ±1 count per rev/s, which is
  ≈ 0.05 mN·m. So friction with a mouse on the wheel is pure Coulomb.
- **Wheel A differs between its two sessions** (2.04 against 1.55 mN·m as seen). The torque zeros
  differ too (1816 against 2019), so these are probably different rigs or mounts.
- **Two calibration factors are unconfirmed for these rigs:**
  - `k`: 4.73 × 10⁻⁵ comes from the test rig.
  - The share of friction the sensor sees: 64 % on the test rig (docs/calibration.md, A1).

  A different sensor or mount changes both.
- **The encoder coasts don't settle this.** They run 2–3× higher than the sensor value. Taken
  at face value, the implied `k`/share would be 1.1–1.3 × 10⁻⁴ (a 35–45 % share at this `k`).
  But a straight decay with the mouse braking steadily looks the same as friction. So these
  coasts are reported, not used.
- **Sign conventions differ:** on 878027 the mouse ran the encoder's negative way, while the
  sensor reading still dropped. On that rig the encoder or the sensor is mounted the other way
  round relative to the other two. The analysis works in the running direction, so this doesn't
  affect it.

## To turn these into absolute friction

On each of these rigs, with the same wheel and no mouse, run `frictest run` and push both ways.
Those free coast-downs give the total friction from the encoder (J × 2π × slope). The sensor's
step between the two directions, recorded in the same trials, then gives `k`/share for that rig.
With that, this script's session step converts to total friction with a mouse on the wheel. The
difference from the no-mouse value is the mouse's own effect on the bearing (A4).
