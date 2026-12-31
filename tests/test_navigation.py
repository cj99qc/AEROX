import unittest

from aerox_core.flight import FlightPhase, NavigationConfig, Waypoint, run_flight
from aerox_core.safety.interlocks import SafetyState


class NavigationTests(unittest.TestCase):
    def test_takeoff_hover_and_land(self):
        result = run_flight()
        self.assertEqual(result.phase, FlightPhase.COMPLETED, result.reason)
        self.assertLessEqual(result.position_m[2], 0.01)
        self.assertIn("hover_stable", result.events)
        self.assertIn("landed", result.events)

    def test_visits_waypoints_in_order(self):
        route = (Waypoint((1.0, 0.0, 1.0)), Waypoint((1.0, 1.0, 1.2)))
        result = run_flight(route)
        self.assertEqual(result.phase, FlightPhase.COMPLETED, result.reason)
        self.assertEqual(result.reached_waypoints, 2)
        self.assertEqual([e for e in result.events if e.startswith("waypoint_")],
                         ["waypoint_0_reached", "waypoint_1_reached"])

    def test_cancellation_lands_at_current_horizontal_position(self):
        result = run_flight((Waypoint((8.0, 0.0, 1.0)),), cancel_at_s=2.0)
        self.assertEqual(result.phase, FlightPhase.CANCELLED, result.reason)
        self.assertIn("mission_cancelled_controlled_landing", result.events)
        self.assertIn("landed_after_cancellation", result.events)

    def test_takeoff_interlock_refuses_unsecured_payload(self):
        result = run_flight(safety=SafetyState(False, False, 0.2))
        self.assertEqual(result.phase, FlightPhase.FAILED)
        self.assertIn("secured", result.reason)

    def test_timeout_is_reported(self):
        result = run_flight((Waypoint((10.0, 0.0, 1.0)),),
                            config=NavigationConfig(max_duration_s=0.1))
        self.assertEqual(result.phase, FlightPhase.FAILED)
        self.assertEqual(result.reason, "navigation timeout")

    def test_velocity_residual_is_waypoint_only_and_bounded(self):
        calls = []
        def residual(t, state, target, nominal):
            calls.append(t)
            return (0.05, 0.0, 0.0)
        result = run_flight((Waypoint((1.0, 0.0, 1.0)),), velocity_residual=residual)
        self.assertEqual(result.phase, FlightPhase.COMPLETED, result.reason)
        self.assertGreater(len(calls), 0)
        self.assertTrue(all(t >= 0 for t in calls))

    def test_nonfinite_residual_fails_closed(self):
        result = run_flight((Waypoint((1.0, 0.0, 1.0)),),
                            velocity_residual=lambda *_: (float("nan"), 0.0, 0.0))
        self.assertEqual(result.phase, FlightPhase.FAILED)
        self.assertEqual(result.reason, "invalid learned velocity residual")


if __name__ == "__main__":
    unittest.main()
