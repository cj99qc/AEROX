"""Generate an explicitly simulation-only Stage A evidence subset.

Run ``python3 -m aerox_core.evidence.stage_a --output artifacts/stage_a``.
The bundle is deterministic for a fixed seed, except its creation timestamp.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path

from aerox_core.flight import Waypoint, run_flight
from aerox_core.evidence.stage_b import evaluate_stage_b
from aerox_core.handover.evidence import run_handover_cases
from aerox_core.models.physics import QuadrotorState
from aerox_core.reinforcement_learning import run_comparison
from aerox_core.safety.fault_eval import evaluate_faults
from aerox_core.sensors.suite import sensor_report
from aerox_core.simulation.landing import PadApproach, dock_status
from aerox_core.simulation.integrated_mission import run_integrated_delivery
from aerox_core.simulation.mission import run_delivery_round_trip


def _dump(path: Path, data: object) -> str:
    raw = (json.dumps(data, indent=2, sort_keys=True, allow_nan=False) + "\n").encode()
    path.write_bytes(raw)
    return hashlib.sha256(raw).hexdigest()


def build_evidence(seed: int = 42) -> dict:
    if type(seed) is not int:
        raise ValueError("seed must be an integer")
    pad = PadApproach((5.0, 0.0), seed)
    flight = run_flight((Waypoint((4.8, 0.1, 1.5)),), landing_guidance=pad)
    landing = {
        "label": "SIMULATION RESULTS",
        "seed": seed,
        "phase": flight.phase.value,
        "reason": flight.reason,
        "position_m_enu": list(flight.position_m),
        "pad_centre_m_enu": list(pad.centre),
        "pad_error_m": pad.error(flight.position_m),
        "observations": len(pad.observations),
        "valid_observations": sum(row["valid"] for row in pad.observations),
        "blocked_observations": sum(row["blocked"] for row in pad.observations),
        "first_rgb8_frame_sha256": hashlib.sha256(pad.first_frame or b"").hexdigest(),
        "flight": asdict(flight),
        "dock": dock_status(pad, QuadrotorState(position_m=flight.position_m)),
        "design_assumptions": ["synthetic level belly camera", "flat fictional PAD_A",
                               "CPU rigid-body plant", "no Isaac/PX4/HIT runtime"],
    }
    return {
        "label": "SIMULATION RESULTS",
        "seed": seed,
        "scope": "partial Stage A software evidence; not an acceptance-gate pass",
        "mission_round_trip": asdict(run_delivery_round_trip()),
        "loaded_crosswind_round_trip": run_integrated_delivery(
            payload_kg=0.35, crosswind_m_s=(2.0, 1.0), seed=seed).to_dict(),
        "blocked_pad_safe_return": run_integrated_delivery(
            payload_kg=0.35, crosswind_m_s=(2.0, 1.0),
            blocked_destination=True, seed=seed).to_dict(),
        "gust_threshold_safe_return": run_integrated_delivery(
            payload_kg=0.35, crosswind_m_s=(2.0, 1.0),
            gust_abort_at_s=4.0, seed=seed).to_dict(),
        "handover_red_team": run_handover_cases(),
        "sensor_suite": sensor_report(seed),
        "signal_fault_trials": evaluate_faults(seed),
        "rl_controller_comparison": run_comparison().as_dict(),
        "stage_b_software_scenarios": evaluate_stage_b(),
        "precision_landing": landing,
        "not_demonstrated": [
            "Isaac Sim scene, RTX performance, PX4 flight-control comparison, or HIT transport",
            "PX4/PID target-runtime comparison, physical payload mass test, or hardware fault injection",
            "dynamic gust force in the plant, physical latch operation, or parcel hardware evidence",
            "Stage A end-to-end seven-criterion acceptance and regulatory compliance",
        ],
    }


def write_bundle(output: Path, seed: int = 42) -> dict:
    output.mkdir(parents=True, exist_ok=True)
    evidence = build_evidence(seed)
    report_path = output / "stage_a_simulation.json"
    report_sha = _dump(report_path, evidence)
    manifest = {
        "label": "SIMULATION RESULTS",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "seed": seed,
        "files": {report_path.name: {"sha256": report_sha,
                                    "bytes": report_path.stat().st_size}},
    }
    manifest_path = output / "manifest.json"
    manifest_sha = _dump(manifest_path, manifest)
    return {"output": str(output), "report_sha256": report_sha,
            "manifest_sha256": manifest_sha}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("artifacts/stage_a"))
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    print(json.dumps(write_bundle(args.output, args.seed), indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
