"""Record one coast-down trial: wait for a push, record until the wheel stops,
then keep recording post_stop_s with the wheel at rest.

Also hosts the two calibration recording procedures (see docs/calibration.md):
`record_static` for a held hanging mass, `record_brake_window` for a slipping brake.
"""
import time
from dataclasses import dataclass

import numpy as np

from .config import Config
from .hardware import WheelSensor
from .models import Sample, Trial, tick_delta


class AcquisitionError(RuntimeError):
    pass


def check_guard(raw, guard: tuple[float, float] | None) -> None:
    """Abort if a torque reading leaves the safe band.

    Two-sided because the reaction sensor is bipolar about its zero: braking drives the counts
    down or up depending on which way the wheel turns. A one-sided `abs(raw) > limit` test only
    ever fires on counts going up.
    """
    if guard is None or raw is None:
        return
    lo, hi = guard
    if not lo <= raw <= hi:
        raise AcquisitionError(
            f"Torque reading {raw} left the safety limit band {lo:.0f}-{hi:.0f} counts. "
            "Brake setpoint too high for this sensor -- see docs/calibration.md section 7.")


class SampleLog:
    """Sensor wrapper that keeps every sample read through it, tagged with push and phase.

    Wrapping the sensor, instead of sampling from a thread, keeps one reader on the board: the
    log is exactly what the procedure itself read. Anything that waits should read while it
    waits (`dwell`) so the log has no gaps. Everything else passes straight to the sensor.
    """
    COLUMNS = ("t_s", "push", "setpoint_raw", "phase", "encoder", "torque_raw",
               "brake_current_raw")

    def __init__(self, sensor):
        self._sensor = sensor
        self.rows: list[tuple] = []
        self.push, self.phase, self.setpoint = 0, "", 0
        self._t0: float | None = None

    def __getattr__(self, name):
        return getattr(self._sensor, name)

    def read_sample(self) -> Sample:
        s = self._sensor.read_sample()
        if self._t0 is None:
            self._t0 = s.t
        self.rows.append((s.t - self._t0, self.push, self.setpoint, self.phase, s.encoder,
                          s.torque_raw, s.brake_current_raw))
        return s

    def set_brake(self, setpoint_raw: int, on_step=None) -> None:
        self.setpoint = int(setpoint_raw)
        self._sensor.set_brake(setpoint_raw, on_step=on_step)

    def dwell(self, seconds: float, period_s: float) -> None:
        """Wait `seconds`, reading at `period_s` so the wait is in the log."""
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < seconds:
            self.read_sample()
            time.sleep(period_s)

    def relabel(self, t_start: float, t_end: float, phase: str) -> None:
        """Give this push's rows sampled from `t_start` to `t_end` (sensor clock) a new phase."""
        if self._t0 is None or not (np.isfinite(t_start) and np.isfinite(t_end)):
            return
        a, b = t_start - self._t0, t_end - self._t0
        self.rows = [(*r[:3], phase, *r[4:]) if r[1] == self.push and a <= r[0] <= b else r
                     for r in self.rows]

    def frame(self):
        import pandas as pd
        return pd.DataFrame(self.rows, columns=list(self.COLUMNS))


def stopped_tail(trial: Trial, skip_s: float) -> tuple[float, float]:
    """Mean and SD of the torque with the wheel stopped, after its stop has rung out.

    (NaN, NaN) without a sensor. If the tail is shorter than `skip_s`, all of it is used.
    """
    if trial.torque_raw is None or trial.stop_index >= len(trial.t):
        return float("nan"), float("nan")
    t, tq = trial.t[trial.stop_index:], trial.torque_raw[trial.stop_index:].astype(float)
    late = t >= t[0] + skip_s
    x = tq[late] if late.sum() >= 5 else tq
    return float(x.mean()), float(x.std())


def release_index(speed: np.ndarray) -> int:
    """Index of the speed peak: where the hand lets go and the free coast-down begins.

    Everything before it is the push, which is not a decay. With the brake on, the whole coast
    through the fit window is only a few times longer than the push, so fitting the push with it
    understates the deceleration badly (docs/calibration.md finding F6). A 3-sample mean keeps
    a single noisy sample from being taken as the peak.
    """
    if len(speed) < 3:
        return 0
    smooth = np.convolve(speed, np.ones(3) / 3, mode="same")
    return int(np.argmax(smooth))


def _stop_index(samples: list[Sample], cfg: Config) -> int | None:
    """Index where the wheel stopped, or None if still moving.

    Stopped = encoder moved <= stop_max_ticks over the last stop_hold_s; the stop
    is placed at the start of that window. Windowed on purpose: at typical sample
    rates one tick is a large per-sample speed step, so a per-sample speed
    threshold is dominated by quantization.
    """
    last = samples[-1]
    if last.t - samples[0].t < cfg.stop_hold_s:
        return None
    i = next(i for i in range(len(samples) - 1, -1, -1) if last.t - samples[i].t >= cfg.stop_hold_s)
    return i if abs(tick_delta(samples[i].encoder, last.encoder)) <= cfg.stop_max_ticks else None


class _PacedReader:
    """Reads the sensor on a fixed sample_period_s grid (deadline-based, so no drift).
    If a read overruns its slot, the next one is rescheduled instead of bursting."""

    def __init__(self, sensor: WheelSensor, period: float):
        self._sensor, self._period = sensor, period
        self._next = time.perf_counter()

    def read(self) -> Sample:
        delay = self._next - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        self._next = max(self._next + self._period, time.perf_counter())
        return self._sensor.read_sample()


def _recording(what: str) -> None:
    """Operator cue that the measurement has started (same pattern as `frictest check`)."""
    print(f"  Recording -- {what}", flush=True)


def _done(what: str) -> None:
    print(f"  Done, {what}", flush=True)


_COASTING = "let it coast; don't touch the wheel until it stops."


def _wait_for_push(sensor: _PacedReader, cfg: Config) -> Sample:
    """Wait as long as it takes for a push, reminding the operator now and then.

    No timeout: aborting a long sweep because the operator stepped away throws away every point
    taken so far, and a still wheel is safe with the brake on. Ctrl+C stops the run.
    """
    prev = sensor.read()
    remind_at = prev.t + cfg.push_reminder_s
    while True:
        cur = sensor.read()
        speed = abs(tick_delta(prev.encoder, cur.encoder)) / cfg.ticks_per_rev / max(cur.t - prev.t, 1e-9)
        if speed >= cfg.start_threshold_rev_s:
            return cur
        if cur.t >= remind_at:
            print("\a  Still waiting: give the wheel one push and let go (Ctrl+C to stop).",
                  flush=True)
            remind_at = cur.t + cfg.push_reminder_s
        prev = cur


def _coast_to_stop(reader: _PacedReader, cfg: Config, first: Sample,
                   guard: tuple[float, float] | None) -> tuple[list[Sample], int]:
    """Record from the push until the wheel stops, guarded. Returns (samples, stop index)."""
    samples = [first]
    _recording(_COASTING)
    while True:
        s = reader.read()
        check_guard(s.torque_raw, guard)
        samples.append(s)
        if s.t - samples[0].t > cfg.max_trial_s:
            raise AcquisitionError("Wheel did not stop within max_trial_s.")
        stop = _stop_index(samples, cfg)
        if stop is not None:
            _done("the wheel has stopped.")
            return samples, stop


def record_coast(sensor: WheelSensor, cfg: Config,
                 guard: tuple[float, float] | None = None) -> None:
    """One push and coast to a stop, guarded but not recorded: brake conditioning."""
    reader = _PacedReader(sensor, cfg.sample_period_s)
    _coast_to_stop(reader, cfg, _wait_for_push(reader, cfg), guard)


def record_trial(sensor: WheelSensor, cfg: Config, index: int) -> Trial:
    reader = _PacedReader(sensor, cfg.sample_period_s)
    samples = [_wait_for_push(reader, cfg)]
    _recording(_COASTING)
    stop = None
    while stop is None:
        if samples[-1].t - samples[0].t > cfg.max_trial_s:
            raise AcquisitionError("Wheel did not stop within max_trial_s.")
        samples.append(reader.read())
        stop = _stop_index(samples, cfg)

    # Keep recording until post_stop_s of rest after the stop (part is already in the stop window).
    while samples[-1].t - samples[stop].t < cfg.post_stop_s:
        samples.append(reader.read())
    _done("the wheel has stopped.")

    t = np.array([s.t for s in samples])
    torque = [s.torque_raw for s in samples]
    return Trial(
        index=index,
        t=t - t[0],
        encoder=np.array([s.encoder for s in samples], dtype=np.uint32),
        torque_raw=None if None in torque else np.array(torque, dtype=np.int16),
        stop_index=stop,
        brake_current_raw=np.array([s.brake_current_raw for s in samples], dtype=np.int16),
    )


# --------------------------------------------------------------------- calibration recording


@dataclass(frozen=True)
class StaticReading:
    torque_mean_raw: float
    torque_std_raw: float
    current_mean_raw: float
    moved_ticks: int
    slipped: bool       # the wheel crept: the point measured slip torque, not the applied torque
    encoder_start: int = 0
    encoder_end: int = 0


def record_static(sensor: WheelSensor, cfg: Config,
                  settle_s: float | None = None,
                  average_s: float | None = None,
                  guard: tuple[float, float] | None = None) -> StaticReading:
    """Average the torque reading with the wheel held, after letting it settle.

    Every reading, settling included, is checked against `guard` (raises AcquisitionError).

    Also checks the encoder did not move: a static calibration point is only valid while the
    brake holds the load without slipping (finding F4 in docs/calibration.md). Motion is
    counted from the start of the SETTLE period, not just the averaging window: a mass that
    slips during settling and comes to rest on the floor leaves a perfectly still wheel and an
    unloaded sensor by the time averaging starts.
    """
    if not sensor.has_torque:
        raise AcquisitionError("Static calibration needs the torque sensor.")
    settle = cfg.cal_settle_s if settle_s is None else settle_s
    average = cfg.cal_average_s if average_s is None else average_s
    reader = _PacedReader(sensor, cfg.sample_period_s)

    _recording(f"hands off the wheel and the string for {settle + average:.1f} s.")
    def read():
        s = reader.read()
        check_guard(s.torque_raw, guard)
        return s

    first = read()
    t0 = first.t
    while read().t - t0 < settle:
        pass

    samples = [read()]
    while samples[-1].t - samples[0].t < average:
        samples.append(read())
    _done("point taken.")

    torque = np.array([s.torque_raw for s in samples], dtype=float)
    current = np.array([s.brake_current_raw for s in samples], dtype=float)
    moved = int(abs(tick_delta(first.encoder, samples[-1].encoder)))
    return StaticReading(
        torque_mean_raw=float(torque.mean()),
        torque_std_raw=float(torque.std()),
        current_mean_raw=float(current.mean()),
        moved_ticks=moved,
        slipped=moved > cfg.stop_max_ticks,
        encoder_start=int(first.encoder),
        encoder_end=int(samples[-1].encoder),
    )


@dataclass(frozen=True)
class BrakeReading:
    torque_mean_raw: float
    torque_std_raw: float
    current_mean_raw: float
    speed_mean_rev_s: float
    n_samples: int
    # Within this coast-down the current is fixed while the speed sweeps, so regressing torque
    # on speed here is the well-conditioned test of assumption A12 (speed independence).
    torque_speed_slope_raw_per_rev_s: float
    speed_span_rev_s: float


def record_brake_window(sensor: WheelSensor, cfg: Config,
                        guard: tuple[float, float] | None = None) -> BrakeReading:
    """Push the wheel and average torque over the window where it is still turning fast enough.

    The brake characteristic is only meaningful while it slips: a held brake reports
    breakaway torque (assumption A11). Aborts if the reading leaves the `guard` band, which the
    caller sets from the sensor's safety fraction of full scale.
    """
    if not sensor.has_torque:
        raise AcquisitionError("Brake calibration needs the torque sensor.")
    reader = _PacedReader(sensor, cfg.sample_period_s)
    samples, _ = _coast_to_stop(reader, cfg, _wait_for_push(reader, cfg), guard)

    t = np.array([s.t for s in samples])
    enc = np.array([s.encoder for s in samples], dtype=np.uint32)
    # Instantaneous speed between consecutive samples, aligned to the later sample.
    dt = np.diff(t)
    speed = np.abs(tick_delta(enc[:-1], enc[1:])) / cfg.ticks_per_rev / np.where(dt > 0, dt, np.inf)
    fast = speed >= cfg.brake_min_speed_rev_s
    if fast.sum() < 3:
        raise AcquisitionError(
            f"Only {int(fast.sum())} samples above brake_min_speed_rev_s; push the wheel harder.")

    torque = np.array([s.torque_raw for s in samples], dtype=float)[1:][fast]
    current = np.array([s.brake_current_raw for s in samples], dtype=float)[1:][fast]
    v = speed[fast]
    slope = float(np.polyfit(v, torque, 1)[0]) if np.ptp(v) > 0 else float("nan")
    return BrakeReading(
        torque_mean_raw=float(torque.mean()),
        torque_std_raw=float(torque.std()),
        current_mean_raw=float(current.mean()),
        speed_mean_rev_s=float(v.mean()),
        n_samples=int(fast.sum()),
        torque_speed_slope_raw_per_rev_s=slope,
        speed_span_rev_s=float(np.ptp(v)),
    )


def rotation_direction(encoder, cfg: Config) -> int:
    """+1 or -1 from the net encoder travel; 0 if it never moved.

    Direction is thrown away by every speed calculation here (they all take an absolute value),
    which silently assumes the rig behaves the same both ways -- assumption A5. Recording it is
    what makes that assumption testable instead of invisible.
    """
    enc = np.asarray(encoder, dtype=np.uint32)
    if len(enc) < 2:
        return 0
    net = float(np.sum(tick_delta(enc[:-1], enc[1:])))
    return 0 if net == 0 else (1 if net > 0 else -1)


@dataclass(frozen=True)
class SpindownReading:
    slope_rev_s2: float
    r2: float
    slope_fast_rev_s2: float      # upper half of the speed range
    slope_slow_rev_s2: float      # lower half
    speed_mean_rev_s: float
    speed_span_rev_s: float
    current_mean_raw: float
    torque_mean_raw: float        # NaN when there is no torque sensor
    n_samples: int
    direction: int = 0            # +1/-1, recorded so assumption A5 can be checked
    release_t_s: float = 0.0      # time from push detection to the speed peak (end of the push)
    trace: Trial | None = None    # the raw coast-down, kept so the fit can be re-checked later
    fit_t_start: float = float("nan")   # first and last fitted sample, on the sensor's clock
    fit_t_end: float = float("nan")


def record_spindown(sensor: WheelSensor, cfg: Config,
                    guard: tuple[float, float] | None = None) -> SpindownReading:
    """Record one coast-down and fit its decay slope. Needs only the encoder.

    This is the measurement behind the weight-free brake calibration: at a fixed setpoint the
    deceleration is (tau_friction + tau_brake)/J, so the *change* in slope between a braked and
    an unbraked run gives the brake torque without any force ever being applied by hand.

    The fast- and slow-half slopes are fitted separately so a speed-dependent brake shows up as
    a curved decay rather than being averaged into a single number.
    """
    reader = _PacedReader(sensor, cfg.sample_period_s)
    samples, stop = _coast_to_stop(reader, cfg, _wait_for_push(reader, cfg), guard)

    t = np.array([s.t for s in samples])
    enc = np.array([s.encoder for s in samples], dtype=np.uint32)
    dt = np.diff(t)
    speed = np.abs(tick_delta(enc[:-1], enc[1:])) / cfg.ticks_per_rev / np.where(dt > 0, dt, np.inf)
    tm = t[1:]
    # Fit over a FIXED speed band, identical for every coast-down in a sweep. Without an upper
    # bound a harder push is fitted over faster speeds, so sweep direction and speed become
    # confounded and viscous drag is indistinguishable from brake hysteresis.
    lo = max(cfg.spindown_speed_window_rev_s[0], cfg.brake_min_speed_rev_s)
    hi = cfg.spindown_speed_window_rev_s[1]
    # ...and only AFTER the hand lets go: the push is inside the band too (finding F6).
    rel = release_index(speed)
    fast = (speed >= lo) & (speed <= hi) & (np.arange(len(speed)) >= rel)
    if fast.sum() < 6:
        raise AcquisitionError(
            f"Only {int(fast.sum())} free-decay samples in the speed window {lo:.2f}-{hi:.2f} "
            f"rev/s (peak {speed.max():.2f}). Push the wheel so it coasts through the whole "
            "window, or widen spindown_speed_window_rev_s.")
    tf, vf = tm[fast], speed[fast]

    slope, intercept, r2 = _linfit_xy(tf, vf)
    mid = (vf.max() + vf.min()) / 2
    hi, lo = vf >= mid, vf < mid
    s_fast = _linfit_xy(tf[hi], vf[hi])[0] if hi.sum() >= 3 else float("nan")
    s_slow = _linfit_xy(tf[lo], vf[lo])[0] if lo.sum() >= 3 else float("nan")

    torque = np.array([s.torque_raw for s in samples[1:]], dtype=float)[fast] \
        if sensor.has_torque else None
    current = np.array([s.brake_current_raw for s in samples[1:]], dtype=float)[fast]
    return SpindownReading(
        slope_rev_s2=slope,
        r2=r2,
        slope_fast_rev_s2=s_fast,
        slope_slow_rev_s2=s_slow,
        speed_mean_rev_s=float(vf.mean()),
        speed_span_rev_s=float(np.ptp(vf)),
        current_mean_raw=float(current.mean()),
        torque_mean_raw=float(torque.mean()) if torque is not None else float("nan"),
        n_samples=int(fast.sum()),
        direction=rotation_direction(enc, cfg),
        release_t_s=float(tm[rel] - t[0]),
        trace=Trial(
            index=0,
            t=t - t[0],
            encoder=enc,
            torque_raw=None if not sensor.has_torque
            else np.array([s.torque_raw for s in samples], dtype=np.int16),
            stop_index=stop,
            brake_current_raw=np.array([s.brake_current_raw for s in samples], dtype=np.int16),
        ),
        fit_t_start=float(tf[0]),
        fit_t_end=float(tf[-1]),
    )


def _linfit_xy(x: np.ndarray, y: np.ndarray) -> tuple[float, float, float]:
    slope, intercept = np.polyfit(x, y, 1)
    r2 = float(np.corrcoef(x, y)[0, 1] ** 2) if np.ptp(x) > 0 and np.ptp(y) > 0 else float("nan")
    return float(slope), float(intercept), r2
