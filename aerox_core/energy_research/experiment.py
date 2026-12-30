"""Matched model evaluation with calibration isolated from fitting and final scoring."""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
import math
from statistics import fmean, stdev

from aerox_core.models.energy import EnergyModel

from .regression import MODELS, Predictors
from .simulation import Sample, check_groups, generate_dataset

LABEL = "SIMULATION RESULTS"
VERSION = "energy-research-1"
COVERAGE = 0.90


@dataclass(frozen=True)
class Prediction:
    sample: Sample
    model: str
    predicted_wh: float
    lower_wh: float
    upper_wh: float


@dataclass(frozen=True)
class Experiment:
    report: dict
    samples: tuple[Sample, ...]
    predictions: tuple[Prediction, ...]
    fits: tuple[Predictors, ...]
    model: EnergyModel


def interval_radius(errors: list[float], coverage: float = COVERAGE) -> float:
    """Finite-sample rank of absolute calibration residuals."""
    if not 0 < coverage < 1 or not all(math.isfinite(e) for e in errors):
        raise ValueError("invalid interval level or residuals")
    rank = math.ceil((len(errors) + 1) * coverage)
    if rank > len(errors):
        raise ValueError("too few calibration samples for requested interval level")
    return sorted(map(abs, errors))[rank - 1]


def score(rows: list[Prediction]) -> dict:
    if not rows:
        raise ValueError("no evaluation samples")
    errors = [r.predicted_wh - r.sample.simulated_wh for r in rows]
    relative = [abs(error) / row.sample.simulated_wh for error, row in zip(errors, rows)
                if row.sample.simulated_wh > 1e-9]
    return {
        "count": len(rows),
        "mae_wh": fmean(map(abs, errors)),
        "rmse_wh": math.sqrt(fmean(e * e for e in errors)),
        "mape_pct": 100 * fmean(relative) if relative else None,
        "relative_count": len(relative),
        "coverage": fmean(r.lower_wh <= r.sample.simulated_wh <= r.upper_wh for r in rows),
        "mean_width_wh": fmean(r.upper_wh - r.lower_wh for r in rows),
        "underprediction_rate": fmean(e < 0 for e in errors),
    }


def evaluate(rows: tuple[Sample, ...]) -> tuple[Predictors, list[Prediction], dict]:
    """Fit and calibrate once for one seed, then freeze both before testing."""
    check_groups(rows)
    if len({r.seed for r in rows}) != 1:
        raise ValueError("evaluate one seed at a time")
    fit = Predictors.fit(tuple(r for r in rows if r.split == "train"))
    errors = {name: [] for name in MODELS}
    for row in rows:
        if row.split == "calibration":
            for name, point in fit.predict(row.mission, row.physics_wh).items():
                errors[name].append(point - row.simulated_wh)
    radii = {name: interval_radius(values) for name, values in errors.items()}
    predictions = []
    for row in rows:
        if row.split == "test":
            for name, point in fit.predict(row.mission, row.physics_wh).items():
                radius = radii[name]
                predictions.append(Prediction(row, name, point, max(0, point - radius), point + radius))
    return fit, predictions, radii


def _summary(values: list[float]) -> dict:
    mean = fmean(values)
    bounds = None
    if len(values) > 1:
        half_width = 1.96 * stdev(values) / math.sqrt(len(values))
        bounds = [mean - half_width, mean + half_width]
    return {"mean": mean, "ci95_normal_approx": bounds}


def run_experiment(seeds: tuple[int, ...] = (7, 23, 41),
                   model: EnergyModel = EnergyModel()) -> Experiment:
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("at least one seed required and seeds must be distinct")
    samples, predictions, fits, trials = [], [], [], []
    for seed in seeds:
        rows = generate_dataset(seed, model)
        fit, held_out, radii = evaluate(rows)
        samples.extend(rows)
        predictions.extend(held_out)
        fits.append(fit)
        trials.append({
            "seed": seed,
            "interval_radius_wh": radii,
            "scores": {name: score([p for p in held_out if p.model == name]) for name in MODELS},
        })

    scores, groups, comparisons = {}, {}, {}
    for name in MODELS:
        matched = [p for p in predictions if p.model == name]
        scores[name] = score(matched)
        partitions = defaultdict(list)
        groups[name] = {}
        for p in matched:
            for key in p.sample.groups.items():
                partitions[key].append(p)
        for (axis, group), partition in partitions.items():
            groups[name].setdefault(axis, {})[group] = score(partition)
        errors = [run["scores"][name]["mae_wh"] for run in trials]
        differences = [e - run["scores"]["analytical"]["mae_wh"] for e, run in zip(errors, trials)]
        comparisons[name] = {"mae_wh": _summary(errors), "mae_minus_analytical_wh": _summary(differences)}
    report = {
        "label": LABEL,
        "version": VERSION,
        "design_assumptions": {"label": "DESIGN ASSUMPTION", "aircraft": asdict(model)},
        "source": "Synthetic gust, inflow and electrothermal simulation. No measured flight data.",
        "splits": dict(Counter(r.split for r in samples)),
        "holdout": "Disjoint route, weather, outbound payload and scenario groups across all splits.",
        "interval": {"nominal_coverage": COVERAGE,
                     "method": "Ranked absolute calibration residuals. Coverage can change under distribution shift."},
        "scores": scores,
        "by_group": groups,
        "trials": trials,
        "across_seeds": comparisons,
        "ci_scope": "Normal approximation over seed means for this fixed group design. Unreliable for few seeds.",
        "use": "Research only. No learned predictor may lower a dispatch requirement.",
    }
    return Experiment(report, tuple(samples), tuple(predictions), tuple(fits), model)
