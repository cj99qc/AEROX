import json
import unittest

from aerox_core.flight import FlightPhase
from aerox_core.fleet.lifecycle import MissionState
from aerox_core.simulation import run_integrated_delivery


class IntegratedMissionTests(unittest.TestCase):
    def test_loaded_crosswind_delivery_handover_and_empty_return_complete(self):
        result = run_integrated_delivery(payload_kg=0.35, crosswind_m_s=(2.0, 1.0),
                                         capture_trace=True)
        self.assertTrue(result.success, result.reason)
        self.assertEqual(result.state, MissionState.COMPLETED)
        self.assertEqual(result.outbound.phase, FlightPhase.COMPLETED)
        self.assertEqual(result.return_leg.phase, FlightPhase.COMPLETED)
        self.assertIn("parcel_removed_confirmed", result.events)
        self.assertIn("compartment_relocked", result.events)
        self.assertIn("return:disarmed", result.events)
        self.assertGreater(result.outbound.max_tilt_rad, 0)
        self.assertLess(result.outbound.max_tilt_rad, 0.5)
        self.assertEqual(result.payload_kg, 0.35)
        serialized = json.loads(json.dumps(result.to_dict()))
        self.assertEqual(serialized["label"], "SIMULATION RESULTS")
        self.assertGreater(len(serialized["trajectory"]["outbound"]), 10)
        self.assertGreater(len(serialized["trajectory"]["return"]), 10)

    def test_blocked_destination_returns_to_origin_and_aborts_delivery(self):
        result = run_integrated_delivery(blocked_destination=True)
        self.assertFalse(result.success)
        self.assertEqual(result.state, MissionState.ABORTED)
        self.assertEqual(result.outbound.phase, FlightPhase.CANCELLED)
        self.assertIn("outbound:hold_landing_aborted", result.events)
        self.assertIn("outbound:return_home_locked", result.events)
        self.assertIn("outbound:landed_after_cancellation", result.events)
        self.assertIn("outbound:disarmed", result.events)
        self.assertLess(result.outbound.position_m[0], 0.1)

    def test_gust_threshold_event_commands_return_home_and_disarm(self):
        result = run_integrated_delivery(gust_abort_at_s=4.0)
        self.assertFalse(result.success)
        self.assertEqual(result.state, MissionState.ABORTED)
        self.assertEqual(result.outbound.phase, FlightPhase.CANCELLED)
        self.assertIn("outbound:gust_threshold_abort", result.events)
        self.assertIn("outbound:return_home_locked", result.events)
        self.assertIn("outbound:landed_after_cancellation", result.events)
        details = result.to_dict()["environment"]
        self.assertFalse(details["gust_plant_impulse_simulated"])
        self.assertEqual(details["gust_abort_at_s"], 4.0)

    def test_invalid_payload_is_rejected_before_flight(self):
        with self.assertRaises(ValueError):
            run_integrated_delivery(payload_kg=0.65)


if __name__ == "__main__":
    unittest.main()
