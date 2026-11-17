"""Command-line entry point: wires hardware, acquisition, analysis, storage, report."""
import argparse
import platform
import socket
from datetime import datetime
from importlib.metadata import version
import threading
from dataclasses import replace

from . import analysis, report
from .acquisition import record_trial
from .config import Config
from .hardware import HarpTreadmill, SimulatedWheel
from .storage import CsvStore


def run(cfg, sensor, store, show_plot=True, on_ready=None):
    store.save_config(cfg)
    store.save_session({
        "computer": socket.gethostname(),
        "os": platform.platform(),
        "started": datetime.now().isoformat(timespec="seconds"),
        "frictest_version": version("frictest"),
        "board": sensor.info(),
    })
    trials, results = [], []
    for i in range(1, cfg.n_trials + 1):
        print(f"\nTrial {i}/{cfg.n_trials}: push the wheel once (after the beep) and let it coast to a stop.")
        report.beep()
        if on_ready:
            on_ready()
        trial = record_trial(sensor, cfg, i)
        store.save_trial(trial)
        res = analysis.analyze(trial, cfg)
        report.print_result(res)
        trials.append(trial)
        results.append(res)
    summary = analysis.summarize(results)
    store.save_results(results, summary)
    report.print_summary(summary)
    report.plot_trials(trials, results, cfg, save_to=store.dir / "decay.png", show=show_plot)
    print(f"\nData saved to {store.dir}")
    return results, summary


def main(argv=None):
    d = Config()
    p = argparse.ArgumentParser(description="Measure wheel friction from velocity decay.")
    p.add_argument("--port", default=d.port, help="serial port, or \"auto\" (default) to detect")
    p.add_argument("--trials", type=int, default=d.n_trials)
    p.add_argument("--period-ms", type=float, default=d.sample_period_s * 1000, help="sampling period (ms)")
    p.add_argument("--out", default=d.output_dir)
    p.add_argument("--simulate", action="store_true", help="use a simulated wheel (no hardware)")
    p.add_argument("--torque", choices=["auto", "on", "off"], default="auto",
                   help="torque sensor: auto-detect (default), or force on/off")
    p.add_argument("--no-plot", action="store_true")
    a = p.parse_args(argv)
    cfg = replace(d, port=a.port, n_trials=a.trials, sample_period_s=a.period_ms / 1000, output_dir=a.out)
    store = CsvStore(cfg.output_dir)

    if a.simulate:
        sensor = SimulatedWheel(cfg.ticks_per_rev, noise_ticks=0.2, has_torque=a.torque != "off")

        def auto_push():
            threading.Timer(0.5, sensor.push).start()

        with sensor:
            run(cfg, sensor, store, show_plot=not a.no_plot, on_ready=auto_push)
    else:
        forced = {"auto": None, "on": True, "off": False}[a.torque]
        with HarpTreadmill(cfg, torque=forced) as sensor:
            print(f"Board on {sensor.port}")
            found = "detected" if sensor.has_torque else "not present (torque not recorded)"
            print(f"Torque sensor: {found}")
            run(cfg, sensor, store, show_plot=not a.no_plot)


if __name__ == "__main__":
    main()
