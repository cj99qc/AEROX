"""Offline scoring for paired Gazebo ENU CSV observations."""
import argparse
import csv
import json
import math
from pathlib import Path


def score(path: Path) -> dict:
    samples = []
    pair = {}
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            time = float(row["elapsed_s"])
            drone = row["drone_id"]
            point = tuple(float(row[f"world_{axis}_m"]) for axis in ("east", "north", "up"))
            if not all(map(math.isfinite, (time, *point))) or time < 0:
                raise ValueError("invalid time or position")
            if drone not in ("px4_1", "px4_2") or drone in pair:
                raise ValueError("unexpected or duplicate drone")
            if pair and time != timestamp:
                raise ValueError("unpaired timestamp")
            timestamp = time
            pair[drone] = (point, row["action"])
            if len(pair) == 2:
                if samples and not 0 < time - samples[-1][0] <= 0.5:
                    raise ValueError("clock reset or telemetry gap")
                samples.append((time, pair))
                pair = {}
    if pair or len(samples) < 2:
        raise ValueError("incomplete crossing capture")
    closest = math.inf
    previous = None
    for _, frame in samples:
        delta = tuple(a-b for a, b in zip(frame["px4_1"][0], frame["px4_2"][0]))
        if previous is not None:
            change = tuple(b-a for a, b in zip(previous, delta))
            denom = sum(v*v for v in change)
            t = max(0, min(1, -sum(p*v for p, v in zip(previous, change))/denom)) if denom else 0
            closest = min(closest, math.hypot(*(p+t*v for p, v in zip(previous, change))))
        previous = delta
    return {"label": "SIMULATION RESULTS", "paired_samples": len(samples),
            "duration_s": samples[-1][0] - samples[0][0],
            "minimum_linear_interpolation_m": closest,
            "below_five_metres": closest < 5,
            "yield_samples": sum(action == "YIELD_HOLD" for _, frame in samples
                                 for _, action in frame.values()),
            "horizontal_displacement_m": {
                name: math.dist(samples[0][1][name][0][:2], samples[-1][1][name][0][:2])
                for name in samples[0][1]}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    print(json.dumps(score(parser.parse_args().csv), indent=2, allow_nan=False))
