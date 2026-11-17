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

treadmill = create_device_module((files(__package__) / "device.yml").read_text(encoding="utf-8"))

_INT16_RAIL = (-32768, 32767)


class BrakeActiveError(RuntimeError):
    pass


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
    """

    def __init__(self, cfg: Config, torque: bool | None = None,
                 confirm: Callable[[str], bool] = ask_permission):
        self._cfg = cfg
        self._confirm = confirm
        self._forced_torque = torque
        self._dev = None
        self.has_torque = bool(torque)

    def __enter__(self) -> Self:
        # Passing the module makes Harp verify the board's WhoAmI against device.yml.
        self.port = find_port() if self._cfg.port == "auto" else self._cfg.port
        self._dev = open_device(treadmill, port=self.port)
        try:
            self.check_brake_off()
            self.has_torque = (self._detect_torque() if self._forced_torque is None
                               else self._forced_torque)
        except Exception:
            self.__exit__()
            raise
        return self

    def __exit__(self, *args: object) -> None:
        if self._dev is not None:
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
        out = {"port": self.port, "torque_sensor": self.has_torque}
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
