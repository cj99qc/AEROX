import json
import math
import unittest

from aerox_core.fleet.dispatch import DroneCandidate, dispatch


class DispatchAuditTests(unittest.TestCase):
    def test_nan_energy_cannot_beat_valid_candidate(self):
        with self.assertRaisesRegex(ValueError, "predicted_energy_wh must be finite"):
            dispatch((DroneCandidate("nan", math.nan, 0), DroneCandidate("valid", 10, 2)))

    def test_duplicate_identity_fails_closed_before_grounded_candidate_can_win(self):
        with self.assertRaisesRegex(ValueError, "drone_id values must be unique"):
            dispatch((DroneCandidate("same", 1, 1, maintenance_state="GROUNDED"),
                      DroneCandidate("same", 2, 2)))

    def test_route_and_reserve_are_hard_gates_with_explicit_reasons(self):
        decision = dispatch((DroneCandidate("route_blocked", 1, 1, route_feasible=False),
                             DroneCandidate("reserve_blocked", 2, 1, reserve_feasible=False),
                             DroneCandidate("ready", 3, 1)))
        outcomes = {outcome.drone_id: outcome for outcome in decision.candidate_outcomes}
        self.assertFalse(outcomes["route_blocked"].eligible)
        self.assertEqual(outcomes["route_blocked"].reasons, ("route infeasible",))
        self.assertFalse(outcomes["reserve_blocked"].eligible)
        self.assertEqual(outcomes["reserve_blocked"].reasons, ("energy reserve infeasible",))
        self.assertEqual(decision.selected_drone, "ready")
        self.assertEqual(decision.queue_disposition, "CLAIM_SELECTED_DRONE")

    def test_no_winner_has_explicit_queue_disposition_and_reason(self):
        decision = dispatch((DroneCandidate("grounded", 4, 1, maintenance_state="GROUNDED"),))
        self.assertIsNone(decision.selected_drone)
        self.assertEqual(decision.queue_disposition, "QUEUED_NO_ELIGIBLE_DRONE")
        self.assertEqual(decision.rejected_drones["grounded"], "maintenance not READY")

    def test_audit_snapshot_is_immutable_and_strict_json_serializable(self):
        candidate = DroneCandidate("d1", 8, 2, predicted_cost=1.25)
        decision = dispatch((candidate,))
        with self.assertRaises(TypeError):
            decision.rejected_drones["d1"] = "changed"
        audit = json.loads(decision.to_json())
        self.assertEqual(audit["input_snapshot"][0]["predicted_energy_wh"], 8.0)
        self.assertEqual(audit["candidate_outcomes"][0]["score_components"],
                         {"energy_wh": 8.0, "eta_s": 2.0, "cost": 1.25})
        self.assertEqual(audit["queue_disposition"], "CLAIM_SELECTED_DRONE")

    def test_optional_cost_only_breaks_equal_energy_and_eta_ties(self):
        decision = dispatch((DroneCandidate("z", 10, 4, predicted_cost=5),
                             DroneCandidate("a", 10, 4, predicted_cost=3)))
        self.assertEqual(decision.selected_drone, "a")
        # Existing energy/ETA ordering remains primary over any supplied cost.
        decision = dispatch((DroneCandidate("cheap", 11, 1, predicted_cost=0),
                             DroneCandidate("energy", 10, 1, predicted_cost=9)))
        self.assertEqual(decision.selected_drone, "energy")

    def test_negative_and_nonfinite_ranges_are_rejected(self):
        for candidate in (DroneCandidate("negative_energy", -1, 1),
                          DroneCandidate("inf_eta", 1, math.inf),
                          DroneCandidate("nan_cost", 1, 1, predicted_cost=math.nan)):
            with self.subTest(candidate=candidate.drone_id), self.assertRaises(ValueError):
                dispatch((candidate,))


if __name__ == "__main__":
    unittest.main()
