"""Persistence. `Store` is the seam where a database backend can be added later."""
from datetime import datetime
from pathlib import Path
from typing import Protocol

import pandas as pd

from .models import Trial, TrialResult


class Store(Protocol):
    dir: Path

    def save_trial(self, trial: Trial) -> None: ...
    def save_results(self, results: list[TrialResult], summary: dict) -> None: ...


class CsvStore:
    """One timestamped folder per session: trial_N.csv, results.csv, summary.csv."""

    def __init__(self, root: str | Path):
        self.dir = Path(root) / datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir.mkdir(parents=True, exist_ok=True)

    def save_trial(self, trial: Trial) -> None:
        pd.DataFrame({"t_s": trial.t, "encoder": trial.encoder,
                      "torque_raw": trial.torque_raw}).to_csv(
            self.dir / f"trial_{trial.index}.csv", index=False)

    def save_results(self, results: list[TrialResult], summary: dict) -> None:
        pd.DataFrame([r.__dict__ for r in results]).to_csv(self.dir / "results.csv", index=False)
        pd.Series(summary).to_csv(self.dir / "summary.csv", header=["value"])
