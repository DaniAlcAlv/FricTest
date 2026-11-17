# FricTest

Measure the friction of a wheel from the slope of its velocity decay, using the
[treadmill-driver](https://github.com/AllenNeuralDynamics/harp.device.treadmill-driver) Harp board.

## How it works

1. Connects to the treadmill board over Harp serial.
2. Beeps when ready; push the wheel once and let it coast to a stop.
3. Repeats for a configurable number of trials.
4. Fits the decay of each trial and reports the slope plus supporting data
   (slope change across trials, trial-to-trial variability, torque sensor drift).

Per trial: a linear fit of speed vs. time gives the slope (`slope_rev_s2`) and R2. Recording continues 2 s after the wheel stops, and torque is reported as mean +/- SD during the spin and at rest (`stopped` column in `trial_N.csv`).

## Setup

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -e ".[dev]"
```

## Usage

```powershell
frictest --trials 5                    # real board, port auto-detected
frictest --port COM3                   # explicit port
frictest --simulate --trials 3         # no hardware needed
frictest --torque off                  # force "no torque sensor" (default: auto-detect)
frictest --help
```

Torque sensor: auto-detected at start (noise and rail check); if absent, torque is not recorded (no CSV column, `n/a` in the summary). Register access is read-only. At start the brake load current is read; if it is non-zero the tool asks for permission before writing 0 to `BrakeCurrentSetPoint`, and aborts if the brake still appears active. Physical disconnection can't be detected.

Each session is saved under `data/<timestamp>/` (`session.json` with computer name and board
identification, `config.json`, `trial_N.csv` with encoder,
torque and brake current per sample, `results.csv`,
`summary.csv`, `decay.png`). Tests: `pytest`.

## Layout

| Module | Responsibility |
| --- | --- |
| `config.py` | All tunable parameters (`Config`) |
| `models.py` | Data containers (`Sample`, `Trial`, `TrialResult`) |
| `hardware/` | `WheelSensor` interface; `HarpTreadmill` (real; registers loaded from `device.yml`, synced from the treadmill-driver repo) and `SimulatedWheel` |
| `acquisition.py` | Waits for a push, records until the wheel stops |
| `analysis.py` | Pure functions: encoder -> velocity -> fits -> summary |
| `storage.py` | `Store` interface, `CsvStore` implementation |
| `report.py` | Console output and plots |
| `cli.py` | Wires everything together |

Extending: add a hardware backend by implementing `WheelSensor`; add a database by
implementing `Store`; add metrics in `analysis.py` only.

## Roadmap

- [ ] Improved data visualization
- [ ] Database storage (backend to be defined; implement `Store`)
- [ ] Validate on the real board (hardware access is untested; thresholds in `Config` need tuning)
- [ ] Use the torque sensor and brake to calibrate the brake (currently the brake is only verified off)
