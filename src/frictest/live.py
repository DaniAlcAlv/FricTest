"""One live status line -- torque and wheel speed -- under every command's output.

`LiveDisplay` wraps a sensor. Every reading any command takes goes through `read_sample`, so the
line updates wherever the rig is being read, with no change to the measurement code. Ordinary
prints and prompts are not disturbed: stdout is wrapped so the line is erased before anything else
is written, and redrawn on the next reading.

The line only updates while something reads the sensor. Prompts go through `ask`, which keeps
reading while it waits for the operator, so the line stays live there too. Fixed waits (sleeps)
take no readings, so it holds still during those.
"""
import shutil
import sys
import time
from collections.abc import Callable

from .config import Config
from .models import tick_delta

try:
    import msvcrt            # Windows: non-blocking keyboard, so the board can be read meanwhile
except ImportError:          # pragma: no cover - elsewhere prompts fall back to input()
    msvcrt = None

_POLL_S = 0.02               # board reads while a prompt waits: ~50 per second


def ask(sensor, prompt: str, on_sample: Callable[[object], object] | None = None) -> str:
    """input(), but with the live line kept updating while the operator answers.

    `on_sample` sees every reading taken meanwhile (a torque guard, say); if it raises, the
    prompt is abandoned and the exception propagates. Without a live display (not a terminal,
    not Windows, or a bare sensor) this is plain input() and takes no readings.
    """
    if isinstance(sensor, LiveDisplay) and sensor.active and msvcrt is not None:
        return sensor.ask(prompt, on_sample)
    return input(prompt)


class _StatusStdout:
    """stdout that keeps a single erasable status line at the bottom."""

    def __init__(self, real):
        self.real = real
        self._width = 0          # characters of status line currently on screen

    @staticmethod
    def columns() -> int:
        """Usable width: one short of the terminal, so the line never wraps.

        A wrapped line breaks the whole scheme: "\\r" only returns to the start of the last
        screen row, so every redraw would leave another copy behind.
        """
        return max(20, shutil.get_terminal_size().columns - 1)

    def clear(self) -> None:
        if self._width:
            self.real.write("\r" + " " * min(self._width, self.columns()) + "\r")
            self._width = 0

    def show(self, line: str) -> None:
        cols = self.columns()
        line = line[:cols]
        pad = max(0, min(self._width, cols) - len(line))
        self.real.write("\r" + line + " " * pad)
        self.real.flush()
        self._width = len(line) + pad

    def write(self, s: str) -> int:
        if s:
            self.clear()
        return self.real.write(s)

    def flush(self) -> None:
        # input() flushes stdout before writing its prompt straight to the console, bypassing
        # write(); clearing here keeps the prompt off the status line.
        self.clear()
        self.real.flush()

    def __getattr__(self, name):
        return getattr(self.real, name)


class LiveDisplay:
    """Sensor wrapper that shows the latest torque and wheel speed on a status line.

    Everything except `read_sample` and the context manager passes straight to the sensor.
    Only active on an interactive terminal: redirected output gets no status line.
    """

    def __init__(self, sensor, cfg: Config, period_s: float = 0.1):
        self._sensor, self._cfg, self._period = sensor, cfg, period_s
        self._out: _StatusStdout | None = None
        self._last = None        # (t, encoder) at the last update, for the speed
        self._line_text = ""     # last status line drawn, so typing can redraw it at once
        self._typed: str | None = None   # what the operator has typed at a prompt, if one is open

    @property
    def active(self) -> bool:
        return self._out is not None

    def __getattr__(self, name):
        return getattr(self._sensor, name)

    def __enter__(self):
        self._sensor.__enter__()
        if self._cfg.live_display and sys.stdout is not None and sys.stdout.isatty():
            self._out = _StatusStdout(sys.stdout)
            sys.stdout = self._out
        return self

    def __exit__(self, *args: object) -> None:
        try:
            self._sensor.__exit__(*args)
        finally:
            if self._out is not None:
                self._out.clear()
                if sys.stdout is self._out:
                    sys.stdout = self._out.real
                self._out = None

    def read_sample(self):
        s = self._sensor.read_sample()
        if self._out is not None and (self._last is None or s.t - self._last[0] >= self._period):
            self._line_text = self._line(s)
            self._draw()
            self._last = (s.t, s.encoder)
        return s

    def _draw(self) -> None:
        typed = "" if self._typed is None else f"  > {self._typed}"
        # Trim the readings, not the answer, so what the operator types always stays visible.
        room = max(0, self._out.columns() - len(typed))
        self._out.show(self._line_text[:room] + typed)

    def ask(self, prompt: str, on_sample=None) -> str:
        """Prompt on its own line; read the board and the keyboard until Enter."""
        print(prompt.rstrip(), flush=True)
        self._typed = ""
        try:
            while True:
                s = self.read_sample()
                if on_sample is not None:
                    on_sample(s)
                while msvcrt.kbhit():
                    ch = msvcrt.getwch()
                    if ch in ("\r", "\n"):
                        answer = self._typed
                        self._typed = None
                        if answer:
                            print(f"  > {answer}")
                        return answer
                    if ch == "\x03":
                        raise KeyboardInterrupt
                    if ch in ("\x00", "\xe0"):     # arrow/function key: drop its second code
                        msvcrt.getwch()
                    elif ch == "\b":
                        self._typed = self._typed[:-1]
                    elif ch.isprintable():
                        self._typed += ch
                    self._draw()
                time.sleep(_POLL_S)
        finally:
            self._typed = None

    def _line(self, s) -> str:
        # Short on purpose: it shares the screen with the instructions. The safe band is printed
        # once at the start of each command, so it is not repeated here.
        parts = []
        if s.torque_raw is not None:
            parts.append(f"torque {s.torque_raw:4d} "
                         f"({s.torque_raw - self._cfg.torque_zero_count:+4.0f})")
        dt = s.t - self._last[0] if self._last else 0.0
        # After a pause (a prompt, a wait) the average over the gap is not a speed worth showing.
        if 0 < dt <= 5 * self._period:
            rev_s = int(tick_delta(self._last[1], s.encoder)) / self._cfg.ticks_per_rev / dt
            parts.append(f"wheel {rev_s:+5.2f} rev/s")
        else:
            parts.append("wheel   --  rev/s")
        return "  live: " + "  ".join(parts)
