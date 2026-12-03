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


class TorqueBreach(RuntimeError):
    """The torque reading left the safe band; the brake has already been released."""


class TorqueMonitor:
    """Every self-test reading goes through here: it shows the torque live and cuts the brake.

    On a reading outside cfg.torque_safe_interval it releases the brake straight away, then
    raises TorqueBreach so the test stops. With no torque sensor it only passes samples through.
    """

    def __init__(self, sensor, cfg: Config, live: bool = True):
        self.sensor, self.cfg, self.band = sensor, cfg, cfg.torque_safe_interval
        self.live = live and sensor.has_torque
        self._last_print = 0.0
        self._on_line = False

    def read(self):
        s = self.sensor.read_sample()
        r = s.torque_raw
        if r is None:
            return s
        lo, hi = self.band
        if self.live and s.t - self._last_print >= 0.1:
            print(f"\r  Torque {r:5d} counts ({r - self.cfg.torque_zero_count:+6.0f} from zero; "
                  f"safe {lo:.0f}-{hi:.0f})   ", end="", flush=True)
            self._last_print, self._on_line = s.t, True
        if not lo <= r <= hi:
            try:
                self.sensor.set_brake(0)
            except Exception:
                pass               # an interlock latch refuses the write, but it cut the brake too
            self.newline()
            raise TorqueBreach(f"torque reading {r} counts left the safe band {lo:.0f}-{hi:.0f}; "
                               "the brake was released and the test stopped")
        return s

    def wait(self, seconds: float) -> None:
        """Sleep, but keep watching the torque meanwhile."""
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < seconds:
            self.read()
            time.sleep(self.cfg.sample_period_s)

    def newline(self) -> None:
        """End the live line so the next print starts cleanly."""
        if self._on_line:
            print(flush=True)
            self._on_line = False


def gate_torque_zero(sensor, cfg: Config, seconds: float = 2.0) -> float | None:
    """Measure the unloaded reading before a calibration, and refuse a pre-stressed rig.

    Returns the measured zero in counts, or None when no torque sensor is connected -- there is
    then nothing to measure and nothing to protect, so the caller carries on unguarded.

    Raises AssemblyError beyond cfg.torque_zero_max_deviation_raw. Within it the zero is
    returned; the pre-stress needs no further derating, because torque_safe_interval is in
    absolute counts and so already counts it with its sign.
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
            "re-torque evenly -- and run `frictest check` before calibrating again.")
    return zero


def _sample_torque(sensor, cfg: Config, seconds: float, read=None) -> np.ndarray:
    read = read or sensor.read_sample
    vals, t0 = [], time.perf_counter()
    while time.perf_counter() - t0 < seconds:
        vals.append(read().torque_raw)
        time.sleep(cfg.sample_period_s)
    return np.array(vals, dtype=float)


def _mean_current(mon: TorqueMonitor) -> float:
    return float(np.mean([mon.read().brake_current_raw for _ in range(20)]))


def ask_yes_no(question: str) -> bool:
    return input(f"{question} [y/N] ").strip().lower() in ("y", "yes")


def check_torque_presence(sensor, confirm=ask_yes_no) -> Check:
    """A sensor that is fitted but not detected is a fault, not an absence: ask which it is."""
    if sensor.has_torque:
        return Check("Torque sensor", PASS, "detected")
    if confirm("\n  No torque sensor detected. Is one installed on this rig?"):
        return Check("Torque sensor", FAIL,
                     "installed but not detected: check its cable, connector and amplifier power. "
                     "Test stopped.")
    return Check("Torque sensor", SKIP,
                 "not installed (operator confirmed); calibration is impossible without it")


def check_identity(sensor) -> Check:
    info = sensor.info()
    name = info.get("device_name", "?")
    bad = [k for k, v in info.items() if isinstance(v, str) and v.startswith("unavailable")]
    detail = f"{name}, WhoAmI {info.get('who_am_i', '?')}, fw {info.get('firmware_version_high', '?')}"
    return Check("Board identity", WARN if bad else PASS,
                 detail + (f"; {len(bad)} register(s) unreadable" if bad else ""))


def check_torque_zero(mon: TorqueMonitor, cfg: Config) -> list[Check]:
    """The unloaded reading tests the mount, not the sensor: it should sit near midscale.

    A reading outside the assembly window means the structure was bolted up with built-in
    torque, which biases every later measurement and can damage the sensor.
    """
    print("\n  Torque zero: leave the wheel alone.", flush=True)
    v = _sample_torque(mon.sensor, cfg, 2.0, read=mon.read)
    mon.newline()
    mean, std = float(v.mean()), float(v.std())
    lo, hi = cfg.torque_zero_abs
    if lo <= mean <= hi:
        zero = Check("Torque zero", PASS, f"{mean:.0f} counts (assembly window {lo:.0f}-{hi:.0f})")
    else:
        zero = Check("Torque zero", FAIL,
                     f"{mean:.0f} counts, outside the assembly window {lo:.0f}-{hi:.0f}: the "
                     "mount is pre-stressed. Re-seat it before applying any load.")
    # A live bridge is never perfectly still; a dead or unplugged one is.
    noise = Check("Torque noise", PASS if std >= cfg.torque_min_std_raw else FAIL,
                  f"SD {std:.2f} counts"
                  + ("" if std >= cfg.torque_min_std_raw else "; reading is too quiet to be a live sensor"))
    return [zero, noise]


def check_brake_off(mon: TorqueMonitor, cfg: Config) -> Check:
    cur = abs(_mean_current(mon))
    ok = cur <= cfg.brake_current_tolerance_raw
    return Check("Brake at rest", PASS if ok else FAIL,
                 f"load current {cur:.1f} (tolerance {cfg.brake_current_tolerance_raw})"
                 + ("" if ok else "; the brake is being driven"))


def check_encoder(mon: TorqueMonitor, cfg: Config, on_start=None) -> Check:
    """Needs a hand: spin the wheel so the encoder is seen to count in both directions.

    Starts on its own after a short countdown. `on_start` runs when recording begins (the
    simulator uses it to stand in for the hand).
    """
    from .models import tick_delta

    print(f"\n  Encoder check: get ready to turn the wheel by hand one way and then the other "
          f"for {cfg.check_spin_s:.0f} s. Gently: grabbing the rim loads the torque sensor.",
          flush=True)
    for n in range(int(round(cfg.check_countdown_s)), 0, -1):
        print(f"  {n}...", flush=True)
        mon.wait(1.0)
    print("  Recording -- turn the wheel both ways now.", flush=True)
    if on_start:
        on_start()
    start = mon.read().encoder
    seen_fwd = seen_rev = False
    prev, t0 = start, time.perf_counter()
    while time.perf_counter() - t0 < cfg.check_spin_s:
        cur = mon.read().encoder
        d = int(tick_delta(prev, cur))
        seen_fwd |= d > 0
        seen_rev |= d < 0
        prev = cur
        time.sleep(cfg.sample_period_s)
    mon.newline()
    print("  Done, you can let go.")
    moved = abs(int(tick_delta(start, prev)))
    if seen_fwd and seen_rev:
        return Check("Encoder", PASS, f"counted both directions ({moved} net ticks)")
    if seen_fwd or seen_rev:
        return Check("Encoder", WARN, "only one direction seen; spin both ways to confirm")
    return Check("Encoder", FAIL, "no movement detected; check the encoder wiring and coupling")


def check_torque_interlock(sensor) -> Check | None:
    """Clear a latched firmware interlock before anything tries to drive the brake.

    Once it fires the board refuses every setpoint write with WRITE_ERROR until the latch is
    reset, so without this the brake checks below cannot run at all -- not even the release
    write in their `finally`. Returns None when there is nothing to report.
    """
    tripped = getattr(sensor, "torque_limit_tripped", None)
    if tripped is None or not tripped():
        return None
    sensor.clear_torque_limit()
    return Check("Torque interlock", WARN,
                 "was latched: the sensor had reached its limit and the board had cut the brake. "
                 "Reset. If this keeps happening, check the mount pre-stress and what is loading "
                 "the wheel (docs/calibration.md section 7).")


def check_brake_drive(mon: TorqueMonitor, cfg: Config) -> list[Check]:
    """Step the setpoint and confirm the measured coil current follows it.

    Deliberately gentle: the highest setpoint here is a small fraction of the brake's range. The
    brake only sets a capacity, so on a stationary wheel it loads the sensor with nothing, but
    anything that moves the wheel (a hand, a spin) transmits up to that capacity. The monitor
    releases the brake the moment the reading leaves the safe band. Leave the wheel alone.
    """
    sensor = mon.sensor
    out, pairs = [], []
    try:
        for u in cfg.check_brake_setpoints_raw:
            sensor.set_brake(u, on_step=mon.read)
            mon.wait(cfg.brake_settle_s)
            pairs.append((u, _mean_current(mon)))
    except TorqueBreach:
        raise
    except Exception as exc:
        # A mid-sweep interlock trip makes every later write fail, including the release below.
        latched = check_torque_interlock(sensor)
        return [Check("Brake drive", FAIL, f"setpoint write failed: {exc}")] + (
            [latched] if latched else [])
    finally:
        try:
            sensor.set_brake(0)
        except Exception:
            pass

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
    mon.wait(cfg.brake_settle_s)
    released = abs(_mean_current(mon))
    out.append(Check("Brake releases", PASS if released <= cfg.brake_current_tolerance_raw else FAIL,
                     f"current back to {released:.1f} after setpoint 0"))
    return out


def check_brake_clamp(mon: TorqueMonitor, cfg: Config) -> Check:
    """A setpoint above the configured ceiling must be clamped, never passed through.

    This one drives the brake to its full ceiling, so the monitor matters most here.
    """
    sensor = mon.sensor
    try:
        try:
            sensor.set_brake(cfg.brake_max_setpoint_raw * 10, on_step=mon.read)
            mon.wait(cfg.brake_settle_s)
            high = _mean_current(mon)
        finally:
            try:
                sensor.set_brake(0)
            except Exception:
                pass
        sensor.set_brake(cfg.brake_max_setpoint_raw, on_step=mon.read)
        mon.wait(cfg.brake_settle_s)
        at_ceiling = _mean_current(mon)
        sensor.set_brake(0)
    except TorqueBreach:
        raise
    except Exception as exc:
        check_torque_interlock(sensor)
        try:
            sensor.set_brake(0)
        except Exception:
            pass
        return Check("Setpoint clamp", FAIL, f"setpoint write failed: {exc}")
    ok = abs(high - at_ceiling) <= max(cfg.brake_current_tolerance_raw, 0.02 * max(at_ceiling, 1))
    return Check("Setpoint clamp", PASS if ok else FAIL,
                 f"10x over-range gave {high:.0f}, ceiling gives {at_ceiling:.0f}")


def run_checks(sensor, cfg: Config, on_start=None, confirm=ask_yes_no,
               live: bool = True) -> list[Check]:
    """Run every check, stopping early on a sensor that is fitted but unseen, or an overload."""
    checks = [check_identity(sensor)]
    if getattr(sensor, "interlock_was_latched", False):
        checks.append(Check("Torque interlock", WARN,
                            "was latched before this session, so every brake write would have "
                            "failed; cleared on opening. Usually a trip at board power-up."))
    presence = check_torque_presence(sensor, confirm)
    checks.append(presence)
    if presence.status == FAIL:
        return checks

    mon = TorqueMonitor(sensor, cfg, live=live)
    if sensor.has_torque:
        lo, hi = mon.band
        print(f"\n  Releasing the brake if the torque leaves {lo:.0f}-{hi:.0f} counts.", flush=True)
    try:
        if sensor.has_torque:
            checks += check_torque_zero(mon, cfg)
        checks.append(check_brake_off(mon, cfg))
        checks.append(check_encoder(mon, cfg, on_start))
        if not getattr(sensor, "brake_capable", False):
            checks.append(Check("Brake drive", FAIL, "the brake cannot be driven on this backend"))
        else:
            # The hand-spin above can trip the interlock; clear it or no setpoint write will land.
            latched = check_torque_interlock(sensor)
            if latched:
                checks.append(latched)
            print("\n  Brake checks", flush=True)
            checks += check_brake_drive(mon, cfg)
            checks.append(check_brake_clamp(mon, cfg))
    except TorqueBreach as e:
        checks.append(Check("Torque safety", FAIL, str(e)))
    finally:
        mon.newline()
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
