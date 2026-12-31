"""Build a compact, deterministic urban navigation comparison report."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from aerox_core.simulation.urban import (make_ottawa_block, score_reference_navigation,
    score_trained_navigation, train_urban_6dof_policy, run_urban_flight)


def build_report(seeds: tuple[int, ...] = (17, 29, 43), *, progress_callback=None) -> dict:
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("provide unique nonempty scenario seeds")
    reserved = set(range(301,311))
    for stage in (1,2,3):
        reserved.update(range(500+100*stage, 502+100*stage))
        reserved.update(range(10000+100*stage, 10010+100*stage))
    if reserved.intersection(seeds):
        raise ValueError("evaluation seeds overlap training or gates")
    q, training = train_urban_6dof_policy(episodes_per_stage=2,
        progress_callback=progress_callback)
    scenarios = [make_ottawa_block(seed) for seed in seeds]
    runs = [{"scenario": scenario.as_dict(),
             "conventional": score_reference_navigation(scenario, policy="conventional").__dict__,
             "reactive_oracle": score_reference_navigation(scenario, policy="hybrid").__dict__,
             "trained_tabular_2d": score_trained_navigation(scenario,q).__dict__,
             "legacy_conventional_6dof": _flight_record(run_urban_flight(scenario,None,planned=False)),
             "legacy_residual_6dof": _flight_record(run_urban_flight(scenario,q,planned=False)),
             "conventional_6dof": _flight_record(run_urban_flight(scenario,None)),
             "trained_tabular_6dof": _flight_record(run_urban_flight(scenario,q))}
            for scenario in scenarios]
    # Dedicated curriculum gate seeds are never used for policy training or the
    # headline held-out comparison below.
    gate_seeds=tuple(range(301,311))
    gate_rows=[]
    for seed in gate_seeds:
        gate_scene=make_ottawa_block(seed)
        gate_rows.append(_flight_record(run_urban_flight(gate_scene,q)))
    gate_passed=sum(row["completed"] and row["contact_incidents"]==0
                    and row["minimum_obstacle_clearance_m"] is not None
                    and row["minimum_obstacle_clearance_m"]>=.5 for row in gate_rows)/len(gate_rows) >= .90
    gate_passed = gate_passed and len(training["stage_gates"]) == 3 and all(
        g["passed"] for g in training["stage_gates"])
    return {"route_profile": "planned median pad, 4.6 m cruise, static tree detours. legacy uses original 1.5 m route",
            "label": "SIMULATION RESULTS", "scope": "CPU navigation prototype; not an Isaac or perception result",
            "training": training,
            "curriculum_gate": {"seeds": list(gate_seeds), "policy": "trained_tabular_6dof",
                "criteria": {"all_routes_complete": True, "zero_contact_incidents": True,
                             "minimum_clearance_at_least_m": .5},
                "required_pass_rate": .90,
                "pass_rate": sum(row["completed"] and row["contact_incidents"]==0
                    and row["minimum_obstacle_clearance_m"] is not None
                    and row["minimum_obstacle_clearance_m"]>=.5 for row in gate_rows)/len(gate_rows),
                "passed": gate_passed, "decision": "advance" if gate_passed else "hold_stage",
                "runs": gate_rows},
            "runs": runs,
            "limitations": ["illustrative Ottawa-inspired geometry, not surveyed map data",
                            "2D kinematic navigation scorer, not the 6-DOF quadrotor plant",
                            "reactive_oracle uses exact positions; trained policy gets noisy, delayed nearest-obstacle observations",
                            "camera is a 64x48 synthetic color-blob renderer/detector, not a trained vision model",
                            "6-DOF run uses synthetic obstacle geometry and is not flight validation",
                            "no Isaac rendering, phone ordering, or real-world validation"]}


def _flight_record(record: dict) -> dict:
    flight=record["flight"]
    return {"route_xy_m": record["route_xy_m"], "altitude_m": record["altitude_m"],
            "phase": flight.phase.value, "completed": flight.phase.value == "COMPLETED",
            "reason": flight.reason, "elapsed_s": flight.elapsed_s,
            "reached_waypoints": flight.reached_waypoints,
            "minimum_obstacle_clearance_m": record["minimum_obstacle_clearance_m"],
            "contact_incidents": record["contact_incidents"],
            "max_tilt_rad": flight.max_tilt_rad, "energy_proxy_s": flight.energy_proxy_s,
            "controller": record["controller"]}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=Path("artifacts/urban_demo"))
    parser.add_argument("--seeds", type=int, nargs="+", default=(17, 29, 43))
    parser.add_argument("--live-training", action="store_true",
                        help="print one compact progress line after each training episode")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    def progress(row):
        row=dict(row)
        clearance=row.get("minimum_clearance_m")
        row["clearance"]="n/a" if clearance is None else f"{clearance:.2f}"
        row["gate_label"]=" gate="+row["gate"] if "gate" in row else ""
        print("TRAIN episode={episode}/{episodes} stage={curriculum_stage} seed={seed} "
              "contacts={contacts} route_completed={route_completed} clearance_m={clearance} "
              "q_states={q_states}{gate_label}".format(**row),
              flush=True)
    raw = (json.dumps(build_report(tuple(args.seeds),
        progress_callback=progress if args.live_training else None),
        indent=2, sort_keys=True, allow_nan=False)+"\n").encode()
    path = args.output / "urban_navigation.json"
    path.write_bytes(raw)
    (args.output / "manifest.json").write_text(json.dumps({path.name: hashlib.sha256(raw).hexdigest()},
        indent=2, sort_keys=True)+"\n")
    print(path)


if __name__ == "__main__":
    main()
