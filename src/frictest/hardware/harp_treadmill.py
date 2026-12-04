"""Real treadmill-driver board over Harp serial.

Registers come from device.yml (copied from the treadmill-driver repo), so the
register map is never hand-maintained here. Refresh it from upstream when the
firmware changes.
"""
import time
from collections.abc import Callable
from importlib.resources import files
from typing import Self

import numpy as np
from harp.device import core
from harp.device.schema import create_device_module
from harp.serial import open_device

from ..config import Config
from ..models import Sample
from .base import ramp_brake

treadmill = create_device_module((files(__package__) / "device.yml").read_text(encoding="utf-8"))

_INT16_RAIL = (-32768, 32767)


class BrakeActiveError(RuntimeError):
    pass


class BrakeNotAllowedError(RuntimeError):
    """Raised when the brake is commanded on a device that was not opened with allow_brake."""


def find_port() -> str:
    """Return the first USB serial port whose device answers with the treadmill WhoAmI.

    Opening a port toggles DTR, which resets some boards (e.g. Arduinos), so only
    USB ports are probed and the search stops at the first match.
    """
    from serial.tools import list_ports

    for p in list_ports.comports():
        if p.vid is None:          # skip non-USB ports
            continue
        try:
            open_device(treadmill, port=p.device).close()   # raises if WhoAmI mismatches
            return p.device
        except Exception:
            continue
    raise RuntimeError("No treadmill board found on any USB serial port. Pass --port explicitly.")


def ask_permission(question: str) -> bool:
    return input(f"{question} [y/N] ").strip().lower() in ("y", "yes")


class HarpTreadmill:
    """Read-only by default: the only possible register write is zeroing the brake
    setpoint, and only after `confirm` grants permission.

    `torque`: True/False to force, None to auto-detect a plugged-in sensor.
    `allow_brake`: opt in to driving the brake (calibration only). A brake setpoint is a torque
    capacity: if the wheel is then driven, the sensor sees up to that capacity, which can exceed
    its overload -- see docs/calibration.md section 7 -- so this is never on by default.
    """

    def __init__(self, cfg: Config, torque: bool | None = None,
                 confirm: Callable[[str], bool] = ask_permission,
                 allow_brake: bool = False):
        self._cfg = cfg
        self._confirm = confirm
        self._forced_torque = torque
        self._dev = None
        self.has_torque = bool(torque)
        self.brake_capable = allow_brake
        self.interlock_was_latched = False
        # Last setpoint the board accepted: the start of the next ramp. Opening checks the
        # brake is off (check_brake_off), so 0 is right at open.
        self._setpoint = 0

    def __enter__(self) -> Self:
        # Passing the module makes Harp verify the board's WhoAmI against device.yml.
        self.port = find_port() if self._cfg.port == "auto" else self._cfg.port
        self._dev = open_device(treadmill, port=self.port)
        try:
            self.check_brake_off()
            self.has_torque = (self._detect_torque() if self._forced_torque is None
                               else self._forced_torque)
            if self.brake_capable:
                # Firmware interlock: clears the brake setpoint if the torque sensor rails.
                # The brake outranges the sensor, so this must stay on. Write-only register.
                self._dev.write(treadmill.EnableTorqueLimit, 1)
                # A latch left from before this session (the board boots with the interlock on and
                # its filter at 0, so it can trip at power-up; or an earlier run) blocks every
                # setpoint write until cleared. Clear it now; if the torque really is out of range
                # the firmware re-trips within ~1 ms and the next write fails loudly.
                self.interlock_was_latched = self.torque_limit_tripped()
                if self.interlock_was_latched:
                    self.clear_torque_limit()
                    print("Note: the board's torque interlock was latched from before this "
                          "session; cleared.")
        except Exception:
            self.__exit__()
            raise
        return self

    def __exit__(self, *args: object) -> None:
        if self._dev is None:
            return
        try:
            if self.brake_capable:
                # Release the brake on the way out, including when the body raised.
                self._dev.write(treadmill.BrakeCurrentSetPoint, 0)
        except Exception:
            pass
        finally:
            self._dev.close()
            self._dev = None

    def _read(self, register) -> int:
        return int(self._dev.read(register).payload)

    def _brake_current(self) -> int:
        return self._read(treadmill.TorqueLoadCurrent)

    def check_brake_off(self) -> None:
        """Verify the brake is not driven by reading the load current (no writes).

        Only if current is flowing do we offer to zero the (write-only) setpoint,
        and only with the user's permission. This cannot prove the brake is
        physically disconnected, only that it is not being driven.
        """
        tol = self._cfg.brake_current_tolerance_raw
        current = self._brake_current()
        if abs(current) <= tol:
            return
        if self._confirm(f"Brake load current is {current} (tolerance {tol}), so the brake appears "
                         "active. Write 0 to BrakeCurrentSetPoint to switch it off?"):
            self._dev.write(treadmill.BrakeCurrentSetPoint, 0)
            time.sleep(0.05)
            current = self._brake_current()
            if abs(current) <= tol:
                return
        raise BrakeActiveError(
            f"Brake load current is {current}; the brake appears active. "
            "Disconnect it before measuring friction.")

    def _write_setpoint(self, value: int) -> None:
        # Record the setpoint only once the board has accepted it, so a refused write
        # (interlock latch) leaves the ramp start where the board actually is.
        self._dev.write(treadmill.BrakeCurrentSetPoint, value)
        self._setpoint = value

    def set_brake(self, setpoint_raw: int, on_step: Callable[[], object] | None = None) -> None:
        """Write BrakeCurrentSetPoint, clamped to brake_max_setpoint_raw.

        An increase is ramped over cfg.brake_ramp_s, calling `on_step` between writes; a
        decrease is immediate (ramp_brake). Only available when the device was opened with
        allow_brake=True: an uncommanded brake can drive more torque through the RTS-10 than
        it is rated for.
        """
        if not self.brake_capable:
            raise BrakeNotAllowedError(
                "Brake use was not enabled. Open HarpTreadmill(allow_brake=True) to command "
                "the brake (the CLI does this for every command that needs it).")
        value = max(0, min(int(setpoint_raw), self._cfg.brake_max_setpoint_raw))
        ramp_brake(self._write_setpoint, getattr(self, "_setpoint", 0), value,
                   self._cfg.brake_ramp_s, self._cfg.brake_ramp_step_s, on_step)

    def torque_limit_tripped(self) -> bool:
        """True if the firmware torque interlock has fired and cleared the setpoint.

        Any nonzero value: the firmware sets the latch to exactly 1 (main.cpp,
        update_torque_limit_monitor), although device.yml says "greater than 1".
        """
        return self._read(treadmill.TorqueLimitState) != 0

    def clear_torque_limit(self) -> None:
        """Re-enable the brake after the interlock fired.

        Once tripped, the firmware clears the setpoint and returns WRITE_ERROR on further
        setpoint writes until this is cleared.
        """
        self._dev.write(treadmill.TorqueLimitState, 0)
        self._setpoint = 0         # the firmware zeroed the setpoint when it tripped

    def _detect_torque(self) -> bool:
        """A plugged-in sensor is noisy and off the rails; a floating/absent one is not."""
        vals = []
        for _ in range(self._cfg.torque_probe_samples):
            vals.append(self._read(treadmill.Torque))
            time.sleep(0.01)
        v = np.array(vals)
        railed = np.all(v <= _INT16_RAIL[0]) or np.all(v >= _INT16_RAIL[1])
        return bool(not railed and v.std() >= self._cfg.torque_min_std_raw)

    def info(self) -> dict:
        """Board identification from the Harp core registers (read-only)."""
        regs = {
            "device_name": core.DeviceName, "who_am_i": core.WhoAmI, "serial_number": core.SerialNumber,
            "hardware_version_high": core.HardwareVersionHigh, "hardware_version_low": core.HardwareVersionLow,
            "assembly_version": core.AssemblyVersion,
            "firmware_version_high": core.FirmwareVersionHigh, "firmware_version_low": core.FirmwareVersionLow,
            "core_version_high": core.CoreVersionHigh, "core_version_low": core.CoreVersionLow,
        }
        out = {"port": self.port, "torque_sensor": self.has_torque, "brake_allowed": self.brake_capable}
        for name, reg in regs.items():
            try:
                val = self._dev.read(reg).payload
                out[name] = val if isinstance(val, str) else int(val)
            except Exception as exc:   # identification must never abort a run
                out[name] = f"unavailable ({exc})"
        return out

    def read_sample(self) -> Sample:
        enc = self._read(treadmill.Encoder) & 0xFFFFFFFF  # S32 -> raw uint32 ticks
        torque = self._read(treadmill.Torque) if self.has_torque else None
        return Sample(time.perf_counter(), enc, torque, self._read(treadmill.TorqueLoadCurrent))
