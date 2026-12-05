"""Persistence. `Store` is the seam where a database backend can be added later."""
import dataclasses
import json
import re
from datetime import datetime
from pathlib import Path
from typing import Protocol

import numpy as np
import pandas as pd

from .config import Config
from .models import Trial, TrialResult


class Store(Protocol):
    dir: Path

    def save_session(self, meta: dict) -> None: ...
    def save_config(self, cfg: Config) -> None: ...
    def save_trial(self, trial: Trial, name: str | None = None) -> None: ...
    def save_results(self, results: list[TrialResult], summary: dict) -> None: ...
    def save_calibration(self, cal, name: str) -> None: ...


class CsvStore:
    """One timestamped folder per session: session.json, config.json, trial_N.csv, results.csv, summary.csv."""

    def __init__(self, root: str | Path, tag: str = ""):
        """`tag` (e.g. a wheel label) is appended to the folder name, made safe for a path."""
        name = datetime.now().strftime("%Y%m%d_%H%M%S")
        safe = re.sub(r"[^A-Za-z0-9._-]+", "-", tag).strip("-.")
        self.dir = Path(root) / (f"{name}_{safe}" if safe else name)
        self.dir.mkdir(parents=True, exist_ok=True)

    def save_session(self, meta: dict) -> None:
        (self.dir / "session.json").write_text(json.dumps(meta, indent=2, default=str))

    def save_config(self, cfg: Config) -> None:
        (self.dir / "config.json").write_text(json.dumps(dataclasses.asdict(cfg), indent=2))

    def save_trial(self, trial: Trial, name: str | None = None) -> None:
        """Write one raw trace as `<name>.csv` (default `trial_<index>.csv`)."""
        cols = {"t_s": trial.t, "encoder": trial.encoder,
                "stopped": np.arange(len(trial.t)) >= trial.stop_index}
        if trial.torque_raw is not None:      # no torque column when no sensor is plugged in
            cols["torque_raw"] = trial.torque_raw
        if trial.brake_current_raw is not None:
            cols["brake_current_raw"] = trial.brake_current_raw
        pd.DataFrame(cols).to_csv(self.dir / f"{name or f'trial_{trial.index}'}.csv", index=False)

    def save_results(self, results: list[TrialResult], summary: dict) -> None:
        pd.DataFrame([r.__dict__ for r in results]).to_csv(self.dir / "results.csv", index=False)
        pd.Series(summary).to_csv(self.dir / "summary.csv", header=["value"])

    def save_calibration(self, cal, name: str) -> None:
        """Write <name>_calibration.json in the session folder, and point `current.json`
        at it under the data root so a later run can pick the calibration up."""
        data = dataclasses.asdict(cal)
        points = data.pop("points", ())
        (self.dir / f"{name}_calibration.json").write_text(json.dumps(data, indent=2, default=str))
        if points:
            pd.DataFrame(points).to_csv(self.dir / f"{name}_calibration_points.csv", index=False)
        current = self.dir.parent / f"{name}_calibration.json"
        current.write_text(json.dumps({**data, "source": self.dir.name}, indent=2, default=str))


def load_calibration(root: str | Path, name: str) -> dict | None:
    """Most recent saved calibration of this kind under the data root, or None."""
    path = Path(root) / f"{name}_calibration.json"
    return json.loads(path.read_text()) if path.exists() else None
