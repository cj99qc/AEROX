"""Focused contract tests for deterministic Stage B JSON evidence output."""

import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from aerox_core.evidence.stage_b_report import write_stage_b_report
from aerox_core.operator_api import OperatorService, Principal, Role


class StageBReportTests(unittest.TestCase):
    def test_identical_runs_write_byte_identical_report_and_manifest(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            first = root / "first"
            second = root / "second"
            first_result = write_stage_b_report(first)
            second_result = write_stage_b_report(second)

            report_a = (first / "stage_b_simulation.json").read_bytes()
            report_b = (second / "stage_b_simulation.json").read_bytes()
            manifest_a = (first / "manifest.json").read_bytes()
            manifest_b = (second / "manifest.json").read_bytes()
            self.assertEqual(report_a, report_b)
            self.assertEqual(manifest_a, manifest_b)
            self.assertEqual(first_result["report_sha256"], second_result["report_sha256"])
            self.assertEqual(first_result["manifest_sha256"], second_result["manifest_sha256"])

    def test_manifest_verifies_report_and_report_states_simulation_limits(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            result = write_stage_b_report(root)
            report_bytes = (root / "stage_b_simulation.json").read_bytes()
            report = json.loads(report_bytes)
            operator = Principal("dispatcher", Role.OPERATOR)
            database = root / "events.sqlite"
            fleet = report["fleet_charging_vertical_slice"]
            with OperatorService(database) as service:
                event = service.append_charging(operator, fleet)
            with OperatorService(database) as restarted:
                snapshot = restarted.charging_status(operator)
                self.assertEqual(snapshot, event)
                session = snapshot.payload["sessions"][0]
                self.assertGreater(session["charge_energy_wh"], 0)
                self.assertAlmostEqual(session["charge_duration_s"] / 3600 *
                                       fleet["charging_model"]["rate_w"],
                                       session["charge_energy_wh"])
            manifest = json.loads((root / "manifest.json").read_bytes())
            entry = manifest["files"]["stage_b_simulation.json"]

            self.assertEqual(report["label"], "SIMULATION RESULTS")
            self.assertEqual(manifest["label"], "SIMULATION RESULTS")
            self.assertEqual(entry["sha256"], hashlib.sha256(report_bytes).hexdigest())
            self.assertEqual(entry["bytes"], len(report_bytes))
            self.assertEqual(result["report_sha256"], entry["sha256"])
            self.assertEqual(report["gate_status"], "IN_PROGRESS")
            self.assertIn("no PX4/Isaac flight or runtime isolation proof", report["limitations"])
            self.assertFalse(report["software_scenario_checks"]["B1_isolated_concurrent_drones"])


if __name__ == "__main__":
    unittest.main()
