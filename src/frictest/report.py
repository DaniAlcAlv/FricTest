"""Presentation: console summary and plots."""
from pathlib import Path

import matplotlib.pyplot as plt

from .analysis import velocity
from .config import Config
from .models import Trial, TrialResult


def print_result(r: TrialResult) -> None:
    print(f"Trial {r.index}: slope {r.slope_rev_s2:+.4f} rev/s^2  "
          f"(R2 {r.r2_linear:.3f}, "
          f"peak {r.peak_velocity_rev_s:.2f} rev/s, {r.duration_s:.1f} s)")


def print_summary(s: dict) -> None:
    print("\n=== Summary ===")
    print(f"Trials:                {s['n_trials']}")
    print(f"Slope mean +/- SD:     {s['slope_mean_rev_s2']:+.4f} +/- {s['slope_std_rev_s2']:.4f} rev/s^2 "
          f"(CV {s['slope_cv_pct']:.1f}%)")
    print(f"Slope trend / trial:   {s['slope_trend_per_trial']:+.5f} rev/s^2")
    if s["torque_mean_raw"] != s["torque_mean_raw"]:   # NaN
        print("Torque:                n/a (no torque sensor)")
    else:
        print(f"Torque mean (raw):     {s['torque_mean_raw']:.1f}  (drift {s['torque_drift_per_trial']:+.2f}/trial)")


def plot_trials(trials: list[Trial], results: list[TrialResult], cfg: Config,
                save_to: Path | None = None, show: bool = True) -> None:
    fig, (ax_v, ax_s) = plt.subplots(1, 2, figsize=(11, 4))
    for tr in trials:
        t, v = velocity(tr, cfg)
        ax_v.plot(t, v, label=f"trial {tr.index}")
    ax_v.set(xlabel="time (s)", ylabel="speed (rev/s)", title="Velocity decay")
    ax_v.legend()
    ax_s.plot([r.index for r in results], [r.slope_rev_s2 for r in results], "o-")
    ax_s.set(xlabel="trial", ylabel="slope (rev/s^2)", title="Slope per trial")
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=120)
    if show:
        plt.show()
    plt.close(fig)
