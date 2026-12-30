"""Run the synthetic energy comparison and optionally save a fresh evidence directory."""

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path

from aerox_core.models import EnergyModel, load_config
from .experiment import Experiment, LABEL, run_experiment
from .plots import plot


def _csv(path, rows):
    first = next(rows)
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(first))
        writer.writeheader()
        writer.writerow(first)
        writer.writerows(rows)


def save(experiment: Experiment, output: Path) -> None:
    output.mkdir(parents=True, exist_ok=False)
    _csv(output / "missions.csv", (
        dict(label=LABEL, seed=r.seed, split=r.split, route=r.route, weather=r.weather,
             scenario=r.scenario, **asdict(r.mission), physics_wh=r.physics_wh,
             simulated_wh=r.simulated_wh) for r in experiment.samples
    ))
    _csv(output / "predictions.csv", (
        dict(label=LABEL, seed=p.sample.seed, **p.sample.groups, model=p.model,
             predicted_wh=p.predicted_wh, lower_wh=p.lower_wh, upper_wh=p.upper_wh,
             simulated_wh=p.sample.simulated_wh) for p in experiment.predictions
    ))
    for axis in ("payload_kg", "distance_m"):
        (output / f"energy_vs_{axis}.svg").write_text(plot(experiment, axis), encoding="utf-8")
    (output / "report.json").write_text(
        json.dumps(experiment.report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", nargs="+", type=int, default=[7, 23, 41])
    parser.add_argument("--output", type=Path, help="new directory for JSON, CSV and SVG files")
    parser.add_argument("--config", type=Path, help="project aircraft configuration")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config) if args.config else load_config()
        experiment = run_experiment(tuple(args.seeds), EnergyModel.from_config(config))
        if args.output:
            save(experiment, args.output)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps(experiment.report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
