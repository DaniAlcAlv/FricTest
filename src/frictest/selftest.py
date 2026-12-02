"""Weight-free hardware self-test: everything that can be checked without calibration masses.

Run this before trusting a calibration, and after any reassembly. It exercises the wiring, the
sensor zero against the assembly acceptance window, the encoder, and the brake drive, the clamp
and the release-on-exit path (gentle setpoints only, see `check_brake_setpoints_raw`).

What it deliberately cannot check: absolute torque scale. That needs a known mass (see
docs/calibration.md section 3). Everything else is here.
"""
import time
from dataclasses import dataclass

import numpy as np

from .config import Config

PASS, WARN, FAIL, SKIP = "PASS", "WARN", "FAIL", "SKIP"


@dataclass
class Check:
    name: str
    status: str
    detail: str

    def __str__(self) -> str:
        return f"  [{self.status:4}] {self.name:28} {self.detail}"


class AssemblyError(RuntimeError):
    """The mount is pre-stressed too far for a calibration to be safe or meaningful."""


def gate_torque_zero(sensor, cfg: Config, seconds: float = 2.0) -> float | None:
    """Measure the unloaded reading before a calibration, and refuse a pre-stressed rig.

    Returns the measured zero in counts, or None when no torque sensor is connected -- there is
    then nothing to measure and nothing to protect, so the caller carries on unguarded.

    Raises AssemblyError beyond cfg.torque_zero_max_deviation_raw. Within it the offset is
    returned so the caller can derate the brake ceiling by it, because the sensor's rating is
    on the TOTAL torque through it: pre-stress plus whatever the brake then applies.
    """
    if not sensor.has_torque:
        return None
    zero = float(_sample_torque(sensor, cfg, seconds).mean())
    dev = zero - cfg.torque_zero_count
    if abs(dev) > cfg.torque_zero_max_deviation_raw:
        raise AssemblyError(
            f"Torque sensor zero is {zero:.0f} counts, {abs(dev):.0f} off the expected "
            f"{cfg.torque_zero_count:.0f} (limit {cfg.torque_zero_max_deviation_raw:.0f}).\n"
            "The assembly is putting that much static torque into the sensor before anything "
            "has been loaded, which biases every measurement and eats the overload budget.\n"
            "Reassemble the wheel -- back off the mount screws and re-seat the sensor, then "
            "re-torque evenly -- and run `frictest selftest` before calibrating again.")
    return zero


def _sample_torque(sensor, cfg: Config, seconds: float) -> np.ndarray:
    vals, t0 = [], time.perf_counter()
    while time.perf_counter() - t0 < seconds:
        vals.append(sensor.read_sample().torque_raw)
        time.sleep(cfg.sample_period_s)
    return np.array(vals, dtype=float)


def check_identity(sensor) -> Check:
    info = sensor.info()
    name = info.get("device_name", "?")
    bad = [k for k, v in info.items() if isinstance(v, str) and v.startswith("unavailable")]
    detail = f"{name}, WhoAmI {info.get('who_am_i', '?')}, fw {info.get('firmware_version_high', '?')}"
    return Check("Board identity", WARN if bad else PASS,
                 detail + (f"; {len(bad)} register(s) unreadable" if bad else ""))


def check_torque_zero(sensor, cfg: Config) -> list[Check]:
    """The unloaded reading tests the mount, not the sensor: it should sit near midscale.

    A reading outside the assembly window means the structure was bolted up with built-in
    torque, which biases every later measurement and can damage the sensor.
    """
    if not sensor.has_torque:
        return [Check("Torque sensor", SKIP, "not detected; calibration is impossible without it")]
    v = _sample_torque(sensor, cfg, 2.0)
    mean, std = float(v.mean()), float(v.std())
    lo, hi = cfg.torque_zero_accept
    alo, ahi = cfg.torque_zero_abs
    if lo <= mean <= hi:
        zero = Check("Torque zero", PASS, f"{mean:.0f} counts (assembly window {lo:.0f}-{hi:.0f})")
    elif alo <= mean <= ahi:
        zero = Check("Torque zero", WARN,
                     f"{mean:.0f} counts, outside the assembly window {lo:.0f}-{hi:.0f}. "
                     "The mount is pre-stressed; re-seat before calibrating.")
    else:
        zero = Check("Torque zero", FAIL,
                     f"{mean:.0f} counts, outside the safe range {alo:.0f}-{ahi:.0f}. "
                     "Stop and check the mounting before applying any load.")
    # A live bridge is never perfectly still; a dead or unplugged one is.
    noise = Check("Torque noise", PASS if std >= cfg.torque_min_std_raw else FAIL,
                  f"SD {std:.2f} counts"
                  + ("" if std >= cfg.torque_min_std_raw else "; reading is too quiet to be a live sensor"))
    return [zero, noise]


def check_brake_off(sensor, cfg: Config) -> Check:
    cur = abs(float(np.mean([sensor.read_sample().brake_current_raw for _ in range(20)])))
    ok = cur <= cfg.brake_current_tolerance_raw
    return Check("Brake at rest", PASS if ok else FAIL,
                 f"load current {cur:.1f} (tolerance {cfg.brake_current_tolerance_raw})"
                 + ("" if ok else "; the brake is being driven"))


def check_encoder(sensor, cfg: Config, prompt=input) -> Check:
    """Needs a hand: spin the wheel so the encoder is seen to count in both directions."""
    from .models import tick_delta

    prompt(f"\n  Encoder check: press Enter, then turn the wheel by hand one way and then the "
           f"other for {cfg.check_spin_s:.0f} s...")
    print("  Recording -- turn the wheel both ways now.", flush=True)
    start = sensor.read_sample().encoder
    seen_fwd = seen_rev = False
    prev, t0 = start, time.perf_counter()
    while time.perf_counter() - t0 < cfg.check_spin_s:
        cur = sensor.read_sample().encoder
        d = int(tick_delta(prev, cur))
        seen_fwd |= d > 0
        seen_rev |= d < 0
        prev = cur
        time.sleep(cfg.sample_period_s)
    print("  Done, you can let go.")
    moved = abs(int(tick_delta(start, prev)))
    if seen_fwd and seen_rev:
        return Check("Encoder", PASS, f"counted both directions ({moved} net ticks)")
    if seen_fwd or seen_rev:
        return Check("Encoder", WARN, "only one direction seen; spin both ways to confirm")
    return Check("Encoder", FAIL, "no movement detected; check the encoder wiring and coupling")


def check_brake_drive(sensor, cfg: Config) -> list[Check]:
    """Step the setpoint and confirm the measured coil current follows it.

    Deliberately gentle: the highest setpoint here is a small fraction of the brake's range,
    because without a torque calibration there is no scale on the sensor reading and therefore
    no way to tell how close a given setpoint is to overloading it.
    """
    out, pairs = [], []
    try:
        for u in cfg.check_brake_setpoints_raw:
            sensor.set_brake(u)
            time.sleep(cfg.brake_settle_s)
            i = float(np.mean([sensor.read_sample().brake_current_raw for _ in range(20)]))
            pairs.append((u, i))
    finally:
        sensor.set_brake(0)

    u = np.array([p[0] for p in pairs], dtype=float)
    i = np.array([p[1] for p in pairs])
    rising = bool(np.all(np.diff(i) > 0))
    out.append(Check("Brake responds", PASS if rising else FAIL,
                     "current rises with setpoint: "
                     + ", ".join(f"{int(a)}->{b:.0f}" for a, b in pairs)))
    if rising:
        r2 = float(np.corrcoef(u, i)[0, 1] ** 2)
        out.append(Check("Driver linearity", PASS if r2 >= cfg.driver_min_r2 else WARN,
                         f"R2 {r2:.5f} over the test sweep"))
    time.sleep(cfg.brake_settle_s)
    released = abs(float(np.mean([sensor.read_sample().brake_current_raw for _ in range(20)])))
    out.append(Check("Brake releases", PASS if released <= cfg.brake_current_tolerance_raw else FAIL,
                     f"current back to {released:.1f} after setpoint 0"))
    return out


def check_brake_clamp(sensor, cfg: Config) -> Check:
    """A setpoint above the configured ceiling must be clamped, never passed through."""
    try:
        sensor.set_brake(cfg.brake_max_setpoint_raw * 10)
        time.sleep(cfg.brake_settle_s)
        high = float(np.mean([sensor.read_sample().brake_current_raw for _ in range(20)]))
    finally:
        sensor.set_brake(0)
    sensor.set_brake(cfg.brake_max_setpoint_raw)
    time.sleep(cfg.brake_settle_s)
    at_ceiling = float(np.mean([sensor.read_sample().brake_current_raw for _ in range(20)]))
    sensor.set_brake(0)
    ok = abs(high - at_ceiling) <= max(cfg.brake_current_tolerance_raw, 0.02 * max(at_ceiling, 1))
    return Check("Setpoint clamp", PASS if ok else FAIL,
                 f"10x over-range gave {high:.0f}, ceiling gives {at_ceiling:.0f}")


def run_checks(sensor, cfg: Config, prompt=input) -> list[Check]:
    checks = [check_identity(sensor)]
    checks += check_torque_zero(sensor, cfg)
    checks.append(check_brake_off(sensor, cfg))
    checks.append(check_encoder(sensor, cfg, prompt))
    if not getattr(sensor, "brake_capable", False):
        checks.append(Check("Brake drive", FAIL, "the brake cannot be driven on this backend"))
    else:
        checks += check_brake_drive(sensor, cfg)
        checks.append(check_brake_clamp(sensor, cfg))
    return checks


def print_checks(checks: list[Check]) -> bool:
    print("\n=== Hardware self-test ===")
    for c in checks:
        print(c)
    failed = [c for c in checks if c.status == FAIL]
    warned = [c for c in checks if c.status == WARN]
    print()
    if failed:
        print(f"RESULT: FAIL ({len(failed)} failed, {len(warned)} warning(s)). "
              "Fix these before calibrating.")
    elif warned:
        print(f"RESULT: PASS with {len(warned)} warning(s). Read them before trusting a calibration.")
    else:
        print("RESULT: PASS. The rig is ready; a torque calibration still needs known masses.")
    return not failed
