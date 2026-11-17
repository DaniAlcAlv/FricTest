"""Presentation: console summary and plots."""
import math
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator

from .analysis import velocity
from .config import Config
from .models import Trial, TrialResult


def beep() -> None:
    """Audible 'ready for the next push' cue."""
    try:
        import winsound
        winsound.Beep(1000, 300)
    except (ImportError, RuntimeError):
        print("\a", end="", flush=True)


def print_result(r: TrialResult) -> None:
    print(f"Trial {r.index}: slope {r.slope_rev_s2:+.4f} rev/s^2  "
          f"(R2 {r.r2_linear:.3f}, "
          f"peak {r.peak_velocity_rev_s:.2f} rev/s, {r.duration_s:.1f} s)")
    if not math.isnan(r.torque_spin_mean_raw):
        print(f"  torque spin {r.torque_spin_mean_raw:.1f} +/- {r.torque_spin_std_raw:.1f}   "
              f"rest {r.torque_rest_mean_raw:.1f} +/- {r.torque_rest_std_raw:.1f} (raw)")


def print_summary(s: dict) -> None:
    print("\n=== Summary ===")
    print(f"Trials:                {s['n_trials']}")
    print(f"Slope mean +/- SD:     {s['slope_mean_rev_s2']:+.4f} +/- {s['slope_std_rev_s2']:.4f} rev/s^2 "
          f"(CV {s['slope_cv_pct']:.1f}%)")
    print(f"Slope trend / trial:   {s['slope_trend_per_trial']:+.5f} rev/s^2")
    if math.isnan(s["torque_spin_mean_raw"]):
        print("Torque:                n/a (no torque sensor)")
    else:
        print(f"Torque spin (raw):     {s['torque_spin_mean_raw']:.1f} +/- {s['torque_spin_std_raw']:.1f}")
        print(f"Torque rest (raw):     {s['torque_rest_mean_raw']:.1f} +/- {s['torque_rest_std_raw']:.1f}  "
              f"(drift {s['torque_rest_drift_per_trial']:+.2f}/trial)")
    print(f"Brake current (raw):   {s['brake_current_mean_raw']:.1f} +/- {s['brake_current_std_raw']:.1f}")


def plot_trials(trials: list[Trial], results: list[TrialResult], cfg: Config,
                save_to: Path | None = None, show: bool = True) -> None:
    fig, (ax_v, ax_s) = plt.subplots(1, 2, figsize=(11, 4))
    for tr in trials:
        t, v = velocity(tr, cfg)
        ax_v.plot(t, v, label=f"trial {tr.index}")
    ax_v.set(xlabel="time (s)", ylabel="speed (rev/s)", title="Velocity decay")
    ax_v.legend()
    decel = [abs(r.slope_rev_s2) for r in results]
    ax_s.plot([r.index for r in results], decel, "o-")
    ax_s.set(xlabel="trial", ylabel="|slope| (rev/s^2)", title="Deceleration per trial")
    ax_s.xaxis.set_major_locator(MaxNLocator(integer=True))
    ax_s.set_ylim(0, max(decel) * 1.1)   # from 0, so trial-to-trial changes are shown in proportion
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=120)
    if show:
        plt.show()
    plt.close(fig)
