"""The live status line: shown on every reading, never mixed into other output."""
import io
import os
import re
import sys
import time

import pytest

from frictest.config import Config
from frictest.hardware import SimulatedWheel
from frictest.live import LiveDisplay


class _Tty(io.StringIO):
    def isatty(self):
        return True


def test_status_line_shows_torque_and_is_cleared_before_other_output(monkeypatch):
    tty = _Tty()
    monkeypatch.setattr(sys, "stdout", tty)
    with LiveDisplay(SimulatedWheel(), Config(), period_s=0.0) as sensor:
        sensor.read_sample()
        sensor.read_sample()
        print("next message")
    out = tty.getvalue()
    assert "torque 2048" in out and "rev/s" in out
    # The status line is overwritten with blanks and the cursor returned before the print.
    assert re.search(r"\r +\rnext message", out)
    assert sys.stdout is tty                           # restored on exit


class _Keys:
    """Stands in for msvcrt: the keys arrive only after a few polls, as a person would type."""

    def __init__(self, keys, after=5):
        self.keys, self.polls, self.after = list(keys), 0, after

    def kbhit(self):
        self.polls += 1
        return self.polls > self.after and bool(self.keys)

    def getwch(self):
        return self.keys.pop(0)


def test_a_prompt_keeps_reading_the_board_and_returns_what_was_typed(monkeypatch):
    from frictest import live
    tty = _Tty()
    monkeypatch.setattr(sys, "stdout", tty)
    monkeypatch.setattr(live, "msvcrt", _Keys("yx\b\r"))
    wheel = SimulatedWheel()
    reads = []
    with LiveDisplay(wheel, Config(), period_s=0.0) as sensor:
        answer = live.ask(sensor, "Installed? [y/N] ", on_sample=reads.append)
    assert answer == "y"
    assert len(reads) >= 5                             # the board was read while waiting
    assert "Installed? [y/N]" in tty.getvalue() and "> y" in tty.getvalue()


def test_a_guard_breach_during_a_prompt_abandons_it(monkeypatch):
    from frictest import live
    monkeypatch.setattr(sys, "stdout", _Tty())
    monkeypatch.setattr(live, "msvcrt", _Keys("\r", after=10**6))   # never answered

    def guard(s):
        raise RuntimeError("overload")

    with LiveDisplay(SimulatedWheel(), Config()) as sensor:
        with pytest.raises(RuntimeError, match="overload"):
            live.ask(sensor, "Hang 20 g...", on_sample=guard)


def test_without_a_live_display_a_prompt_is_plain_input(monkeypatch):
    from frictest import live
    monkeypatch.setattr("builtins.input", lambda p: "typed")
    assert live.ask(SimulatedWheel(), "? ") == "typed"


def test_the_line_never_wraps_so_earlier_instructions_stay_put(monkeypatch):
    # A wrapped line is redrawn one row lower every time, scrolling the instructions away.
    from frictest import live
    tty = _Tty()
    monkeypatch.setattr(sys, "stdout", tty)
    monkeypatch.setattr(live.shutil, "get_terminal_size", lambda: os.terminal_size((30, 24)))
    monkeypatch.setattr(live, "msvcrt", _Keys("yes\r"))
    with LiveDisplay(SimulatedWheel(), Config(), period_s=0.0) as sensor:
        print("Mount wheel A, then press Enter...")
        live.ask(sensor, "Ready? [y/N] ")
    out = tty.getvalue()
    status_rows = [r for r in re.split(r"[\r\n]", out) if r.startswith("  live:")]
    assert status_rows
    for row in status_rows:                            # ordinary text may wrap; the live line not
        assert len(row) <= 29, row
    assert "Mount wheel A" in out and "> yes" in out


def test_the_live_line_can_be_turned_off(monkeypatch):
    tty = _Tty()
    monkeypatch.setattr(sys, "stdout", tty)
    with LiveDisplay(SimulatedWheel(), Config(live_display=False), period_s=0.0) as sensor:
        sensor.read_sample()
        assert not sensor.active
    assert tty.getvalue() == ""


def test_the_wrapper_passes_everything_else_to_the_sensor():
    wheel = SimulatedWheel()
    sensor = LiveDisplay(wheel, Config())
    assert sensor.has_torque is wheel.has_torque
    sensor.set_brake(1000)
    assert wheel._setpoint == 1000


def test_no_status_line_when_output_is_redirected(monkeypatch):
    out = io.StringIO()                                # isatty() is False
    monkeypatch.setattr(sys, "stdout", out)
    with LiveDisplay(SimulatedWheel(), Config(), period_s=0.0) as sensor:
        sensor.read_sample()
        time.sleep(0.01)
        sensor.read_sample()
    assert out.getvalue() == ""
