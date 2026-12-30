"""Write a deterministic, simulation-only Stage B software evidence bundle.

Run ``python3 -m aerox_core.evidence.stage_b_report --output artifacts/stage_b``.
The report and manifest contain no wall-clock fields, so identical scenario
outputs produce byte-identical JSON and SHA-256 digests.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from aerox_core.evidence.stage_b import evaluate_stage_b
from aerox_core.simulation.fleet_charging import FleetJob, run_fleet_charging_scenario


def _json_bytes(value: object) -> bytes:
    """Serialize evidence canonically for this bundle's stable file format."""
    return (json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + "\n").encode("utf-8")


def write_stage_b_report(output: Path) -> dict[str, str]:
    """Write scenario JSON and its SHA-256 manifest into *output*."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)

    report = evaluate_stage_b()
    report["fleet_charging_vertical_slice"] = run_fleet_charging_scenario(
        (FleetJob("stage-b-cpu-job-1", 0.20, 20.0),),
        drone_ids=("stage-b-drone-a", "stage-b-drone-b"),
        target_soc=1.0,
        seed=42,
    )
    # Keep the evidence classification explicit even if the harness evolves.
    report["label"] = "SIMULATION RESULTS"
    report["scope"] = "Stage B software scenario outputs only; no runtime gate claim"
    report_path = output / "stage_b_simulation.json"
    report_bytes = _json_bytes(report)
    report_path.write_bytes(report_bytes)
    report_sha256 = hashlib.sha256(report_bytes).hexdigest()

    manifest = {
        "label": "SIMULATION RESULTS",
        "algorithm": "SHA-256",
        "files": {
            report_path.name: {
                "bytes": len(report_bytes),
                "sha256": report_sha256,
            }
        },
    }
    manifest_path = output / "manifest.json"
    manifest_bytes = _json_bytes(manifest)
    manifest_path.write_bytes(manifest_bytes)
    return {
        "report": str(report_path),
        "report_sha256": report_sha256,
        "manifest": str(manifest_path),
        "manifest_sha256": hashlib.sha256(manifest_bytes).hexdigest(),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("artifacts/stage_b"))
    parser.add_argument("--operator-db", type=Path,
                        help="Append the simulated fleet charging snapshot to the local dashboard")
    args = parser.parse_args()
    result = write_stage_b_report(args.output)
    if args.operator_db:
        from aerox_core.operator_api import OperatorService, Principal, Role
        report = json.loads(Path(result["report"]).read_bytes())
        with OperatorService(args.operator_db) as service:
            event = service.append_charging(Principal("stage-b-simulator", Role.OPERATOR),
                                            report["fleet_charging_vertical_slice"])
            result["charging_sequence"] = event.sequence
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
