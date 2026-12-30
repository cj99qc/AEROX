"""Part 5 paired flight trials. Run with python3 -m aerox_core.safety.fault_eval."""

from __future__ import annotations

import argparse
import json
import math
import random
from statistics import fmean
from typing import Collection, Iterable

from .fault_detection import RESERVE, ResidualAutoencoder, SignalMonitor
from .fault_plot import fault_svg
from .fault_signals import FAULT_BITS, MODES, Injection, Signals, fault_flags, signal_stream
from .faults import FaultCategory as Fault
from .recovery import Recovery


DETECTORS = ("deterministic", "residual", "learned")
DEADLINES_S = {
    Fault.BATTERY_VOLTAGE_SAG: 0.1,
    Fault.SENSOR_FAILURE: 0.5,
    Fault.COMMUNICATION_LOSS: 0.5,
    Fault.COMPARTMENT_LID_FAULT: 0.0,
}

# Expected actions are test oracles only. The router receives no scenario data.
SCENARIOS = (
    (("load",), "DIVERT"),
    (("cold",), "DIVERT"),
    (("drag",), "CONTROLLED_LAND"),
    (("jump",), "HOLD"),
    (("dropout",), "HOLD"),
    (("hdop",), "HOLD"),
    (("imu",), "CONTROLLED_LAND"),
    (("range",), "CONTROLLED_LAND"),
    (("gust",), "HOLD"),
    (("silence",), "RTL"),
    (("open",), "BLOCK_ARM"),
    (("unlatched",), "BLOCK_ARM"),
    (("jump", "silence"), "HOLD"),
    (("load", "silence"), "DIVERT"),
    (("gust", "range"), "HOLD"),
    (("silence", "drag"), "RTL"),  # motor fault escalates an ongoing RTL
)


def _calibration() -> Iterable[tuple[float, ...]]:
    # Python's Random treats +/- integer seeds alike. Reserve 1..20 for training.
    for seed in range(1, 21):
        monitor = SignalMonitor()
        for sample in signal_stream(seed, prearm=seed % 5 == 0):
            yield monitor.update(sample).residuals


def _injection_record(i: Injection) -> dict:
    record = {"category": i.category.value, "start_s": i.start_s, "end_s": i.end_s,
              "mode": i.mode}
    if i.category == Fault.MOTOR_ABNORMALITY:
        record["thrust_loss"] = i.thrust_loss
    return record


def _check_recovery(recovery: Recovery, truth: Collection[Fault],
                    actions: list[str], expected: str) -> bool:
    if not truth:
        return recovery.action == expected and recovery.armed != recovery.prearm
    if recovery.prearm:
        return actions == ["PREARM", "BLOCK_ARM"] and not recovery.armed
    path = ["CRUISE", "CONTROLLED_LAND", "LANDED"]
    if expected != "CONTROLLED_LAND":
        path.insert(1, expected)
    if actions != path or recovery.z != 0 or recovery.armed:
        return False
    if Fault.SENSOR_FAILURE in truth and not recovery.backup:
        return False
    if expected == "DIVERT":
        return recovery.pad is not None and abs(recovery.x - recovery.pad) < 1e-6
    if expected == "RTL" and Fault.MOTOR_ABNORMALITY not in truth:
        return abs(recovery.x) < 1e-6
    # Once holding or descending, check there was no further horizontal travel.
    stopped = [e["x_m"] for e in recovery.events if e["action"] in ("HOLD", "CONTROLLED_LAND")]
    return all(abs(x - recovery.x) < 1e-6 for x in stopped)


def _trial(samples: Iterable[Signals], injections: tuple[Injection, ...],
           expected: str, model: ResidualAutoencoder, *, prearm: bool = False) -> dict:
    monitor = SignalMonitor()
    recovery = Recovery(prearm=prearm)
    truth = {i.category: i for i in injections}
    if len(truth) != len(injections):
        raise ValueError("one scoring window per category per trial")
    latencies = {key: {f.value: None for f in truth} for key in DETECTORS}
    previous = {key: frozenset() for key in DETECTORS}
    spurious = {key: set() for key in DETECTORS}
    seen = set()
    sag_soc = None
    for s in samples:
        decision = monitor.update(s)
        recovery.step(s, decision)
        seen.update(decision.deterministic)
        predictions = (decision.deterministic, decision.residual, model.predict(decision.residuals))
        for name, predicted in zip(DETECTORS, predictions):
            # Count rising edges, so a persistent pre-onset alarm can't earn a TP.
            for f in predicted - previous[name]:
                if f not in truth or not truth[f].active(s.timestamp_s):
                    spurious[name].add(f.value)
                elif latencies[name][f.value] is None:
                    latencies[name][f.value] = round(s.timestamp_s - truth[f].start_s, 9)
                    if name == "deterministic" and f == Fault.BATTERY_VOLTAGE_SAG:
                        sag_soc = s.soc
            previous[name] = predicted

    delays = latencies["deterministic"]
    hard = {}
    for f, deadline in DEADLINES_S.items():
        if f not in truth:
            continue
        delay = delays[f.value]
        caught = delay is not None and delay <= deadline
        if f == Fault.BATTERY_VOLTAGE_SAG:
            caught = caught and sag_soc > RESERVE
        if f == Fault.COMPARTMENT_LID_FAULT and prearm:
            caught = caught and recovery.action == "BLOCK_ARM" and recovery.operator_alert
        hard[f.value] = caught

    actions = []
    for event in recovery.events:
        if not actions or actions[-1] != event["action"]:
            actions.append(event["action"])
    reached = _check_recovery(recovery, truth, actions, expected)
    success = (reached and not spurious["deterministic"] and all(hard.values())
               and all(delay is not None for delay in delays.values()))
    flags = fault_flags(seen)
    return {
        "injections": [_injection_record(i) for i in injections],
        "prearm": prearm,
        "latency_s": latencies,
        "false_alarms": {key: sorted(values) for key, values in spurious.items()},
        "fault_flags": {"bitmask": flags.bitmask, "labels": list(flags.labels)},
        "hard_interlocks": hard,
        "soc_at_sag_detection": sag_soc,
        "recovery": {
            "expected": expected, "actions": actions, "outcome": recovery.action,
            "success": success, "operator_alert": recovery.operator_alert,
            "backup_selected": recovery.backup, "events": recovery.events,
        },
    }


def _counts(trials: list[dict], detector: str, categories: Collection[Fault]) -> dict:
    tp = tn = fp = fn = 0
    delays = []
    for trial in trials:
        measured = trial["latency_s"][detector]
        alarms = trial["false_alarms"][detector]
        for f in categories:
            if f.value in measured:
                if measured[f.value] is None:
                    fn += 1
                else:
                    tp += 1
                    delays.append(measured[f.value])
            elif f.value in alarms:
                fp += 1
            else:
                tn += 1
    return {
        "tp": tp, "tn": tn, "fp": fp, "fn": fn,
        "recall": tp / (tp + fn) if tp + fn else None,
        "false_alarm_rate": fp / (fp + tn) if fp + tn else None,
        "latency_s_mean": fmean(delays) if delays else None,
        "latency_s_max": max(delays, default=None),
    }


def _wilson95(hits: int, n: int) -> list[float]:
    """Descriptive 95% Wilson interval for one binary outcome per scenario."""
    z = 1.959963984540054
    p = hits / n
    center = (hits + z**2 / 2) / (n + z**2)
    radius = z * math.sqrt(n * p * (1 - p) + z**2 / 4) / (n + z**2)
    return [max(0.0, center - radius), min(1.0, center + radius)]


def evaluate_faults(seed: int = 42) -> dict:
    """Return strict JSON data for a balanced, reproducible simulation batch."""
    if type(seed) is not int:
        raise ValueError("an integer evaluation seed is required")
    rng = random.Random(seed)
    model = ResidualAutoencoder.fit(_calibration())
    categories = {mode: f for f, modes in MODES.items() for mode in modes}
    trials = []
    for loss in (0.15, 0.50, 1.0):
        for modes, expected in SCENARIOS:
            flight_seed = rng.randrange(1000, 2**32)
            onset = rng.randint(8, 16) / 10
            injections = []
            for mode in modes:
                stagger = mode == "drag" and "silence" in modes
                start = round(onset + 0.7, 1) if stagger else onset
                injections.append(Injection(categories[mode], start, round(start + 1.8, 1),
                                            mode, loss))
            prearm = expected == "BLOCK_ARM"
            for faults in (tuple(injections), ()):
                target = expected if faults else ("CLEARED_TO_ARM" if prearm else "CRUISE")
                samples = signal_stream(flight_seed, faults, prearm=prearm)
                result = _trial(samples, faults, target, model, prearm=prearm)
                trials.append(dict(result, seed=flight_seed))

    clean = [t for t in trials if not t["injections"]]
    airborne = [t for t in clean if not t["prearm"]]
    faulty = [t for t in trials if t["injections"]]
    detectors = {}
    for name in DETECTORS:
        false_alarms = sum(bool(t["false_alarms"][name]) for t in clean)
        airborne_alarms = sum(bool(t["false_alarms"][name]) for t in airborne)
        detectors[name] = {
            "overall": _counts(trials, name, tuple(Fault)),
            "per_category": {f.value: _counts(trials, name, (f,)) for f in Fault},
            "clean_false_alarms": false_alarms,
            "clean_false_alarm_rate": false_alarms / len(clean),
            "clean_false_alarm_rate_wilson95": _wilson95(false_alarms, len(clean)),
            "clean_airborne_false_alarms": airborne_alarms,
            "clean_airborne_false_alarm_rate": airborne_alarms / len(airborne),
        }
    hard = [caught for t in faulty for caught in t["hard_interlocks"].values()]
    recovered = sum(t["recovery"]["success"] for t in faulty)
    return {
        "label": "SIMULATION RESULTS", "seed": seed,
        "scope": "Synthetic 10 Hz telemetry and separate kinematic recovery replay",
        "measurement_type": "timestamped_signal_trials",
        "sample_period_s": 0.1, "duration_s": 10.0,
        "fault_bits": {f.value: bit for f, bit in FAULT_BITS.items()},
        "trial_count": len(trials), "clean_trials": len(clean), "faulty_trials": len(faulty),
        "clean_airborne_trials": len(airborne),
        "combined_trials": sum(len(t["injections"]) > 1 for t in faulty),
        "detectors": detectors,
        "hard_interlocks": {
            "caught": sum(hard), "total": len(hard), "recall": sum(hard) / len(hard),
            "deadlines_s": {f.value: d for f, d in DEADLINES_S.items()},
        },
        "recovery": {
            "success_count": recovered, "success_rate": recovered / len(faulty),
            "success_rate_wilson95": _wilson95(recovered, len(faulty)),
            "trials": len(faulty),
            "clean_success_count": sum(t["recovery"]["success"] for t in clean),
        },
        "trials": trials,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--svg", action="store_true", help="print matrix and trajectory SVG")
    args = parser.parse_args()
    report = evaluate_faults(args.seed)
    print(fault_svg(report) if args.svg else json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
