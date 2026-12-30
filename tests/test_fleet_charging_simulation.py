"""Tests for the bounded CPU fleet-to-ChargeNet vertical slice."""

import json
import unittest

from aerox_core.chargenet import ChargeNetSite
from aerox_core.operator_charging import charging_summary
from aerox_core.simulation.fleet_charging import FleetJob, run_fleet_charging_scenario


class FleetChargingSimulationTests(unittest.TestCase):
    def test_dispatch_delivery_and_charge_are_joined_in_one_audit(self):
        report = run_fleet_charging_scenario(
            (FleetJob("job-1", 0.2, 20.0),), drone_ids=("drone-a", "drone-b")
        )
        self.assertEqual(report["jobs_completed"], 1)
        record = report["records"][0]
        self.assertEqual(record["disposition"], "COMPLETED_AND_CHARGED")
        self.assertEqual(record["mission_state"], "COMPLETED")
        self.assertEqual(record["charge_request"]["held_state"], "HELD")
        self.assertEqual(record["charge_request"]["state"], "ACTIVE")
        self.assertIn("charging_started", record["events"])
        self.assertGreater(record["battery"]["energy_used_wh"], 0)
        self.assertGreater(record["battery"]["charge_duration_s"], 0)
        self.assertAlmostEqual(record["battery"]["soc_after_charge"], 0.8)
        self.assertEqual(record["flight"]["state"], "COMPLETED")
        self.assertEqual(report["charge_site"]["pads"]["PAD_A"], "FREE")
        summary = charging_summary(report)
        self.assertEqual(len(summary["sessions"]), 1)
        self.assertAlmostEqual(summary["sessions"][0]["soc_after_charge"], 0.8)
        json.dumps(report, allow_nan=False)

    def test_full_or_faulted_site_defers_before_claiming_aircraft(self):
        site = ChargeNetSite()
        site.fault_pad("PAD_A")
        site.fault_pad("PAD_B")
        report = run_fleet_charging_scenario(
            (FleetJob("job-2", 0.2, 20.0),), drone_ids=("drone-a",), charge_site=site
        )
        record = report["records"][0]
        self.assertIsNone(record["dispatch"]["selected_drone"])
        self.assertEqual(record["disposition"], "QUEUED_NO_ELIGIBLE_DRONE")
        self.assertNotIn("assignment_id", record)
        self.assertEqual(len(record["dispatch_attempts"]), 1)
        self.assertEqual(report["jobs_completed"], 0)

    def test_charger_contention_waits_for_virtual_charge_completion(self):
        report = run_fleet_charging_scenario(
            (FleetJob("job-a", 0.2, 20), FleetJob("job-b", 0.2, 20),
             FleetJob("job-c", 0.2, 20)),
            drone_ids=("drone-a", "drone-b", "drone-c"), charge_rate_w=60,
        )
        self.assertEqual(report["jobs_completed"], 3)
        third = report["records"][2]
        self.assertGreaterEqual(len(third["dispatch_attempts"]), 2)
        self.assertTrue(any(event["kind"] == "charging_completed" for event in report["events"]))
        self.assertEqual(set(report["charge_site"]["pads"].values()), {"FREE"})

    def test_failed_delivery_releases_drone_without_charging(self):
        report = run_fleet_charging_scenario(
            (FleetJob("blocked", 0.2, 20, blocked_destination=True),),
            drone_ids=("drone-a",),
        )
        record = report["records"][0]
        self.assertEqual(record["mission_state"], "FAILED")
        self.assertEqual(record["disposition"], "MISSION_FAILED")
        self.assertNotIn("charge_request", record)
        self.assertEqual(report["jobs_failed"], 1)

    def test_return_item_uses_integrated_loaded_return_leg(self):
        report = run_fleet_charging_scenario(
            (FleetJob("return-item", 0.2, 20, return_item_kg=0.1),),
            drone_ids=("drone-a",),
        )
        return_item = report["records"][0]["return_item"]
        self.assertTrue(return_item["success"])
        self.assertEqual(return_item["mass_kg"], 0.1)
        self.assertEqual(return_item["flight_state"], "COMPLETED")
        self.assertIn("return_item_loaded", return_item["events"])
        self.assertIn("return_item_delivered", return_item["events"])

    def test_invalid_or_duplicate_jobs_fail_closed(self):
        with self.assertRaises(ValueError):
            run_fleet_charging_scenario(
                (FleetJob("same", 0.2, 20.0), FleetJob("same", 0.1, 10.0))
            )
        with self.assertRaises(ValueError):
            run_fleet_charging_scenario((FleetJob("bad", 0.6, 20.0),))
        with self.assertRaises(ValueError):
            run_fleet_charging_scenario((), charge_rate_w=0)
        with self.assertRaises(ValueError):
            run_fleet_charging_scenario((FleetJob("bad-return", 0.1, 20, return_item_kg=0),))


if __name__ == "__main__":
    unittest.main()
