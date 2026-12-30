import unittest

from aerox_core.fleet import DroneTrack, coordinate_separation


class FleetCoordinatorTests(unittest.TestCase):
    def test_crossing_pair_assigns_one_deterministic_give_way_drone(self):
        result = coordinate_separation([
            DroneTrack("a", (-5.0, 0.0, 2.0), (1.0, 0.0, 0.0), 10.0, "world_enu"),
            DroneTrack("b", (5.0, 0.0, 2.0), (-1.0, 0.0, 0.0), 10.0, "world_enu"),
        ], now_s=10.1, minimum_separation_m=3.0)
        self.assertEqual(result.actions, {"a": "CLEAR", "b": "YIELD_HOLD"})
        self.assertEqual(result.velocity_commands_enu_m_s["b"], (0.0, 0.0, 0.0))
        self.assertEqual(result.pair_assessments[0].give_way_drone, "b")

    def test_three_drone_conflicts_hold_all_give_way_participants(self):
        tracks = [
            DroneTrack("a", (-5.0, 0.0, 2.0), (1.0, 0.0, 0.0), 10.0, "world_enu"),
            DroneTrack("b", (5.0, 0.0, 2.0), (-1.0, 0.0, 0.0), 10.0, "world_enu"),
            DroneTrack("c", (0.0, -5.0, 2.0), (0.0, 1.0, 0.0), 10.0, "world_enu"),
        ]
        result = coordinate_separation(tracks, now_s=10.0, minimum_separation_m=3.0)
        self.assertEqual(len(result.pair_assessments), 3)
        self.assertEqual(result.actions["c"], "YIELD_HOLD")
        self.assertEqual(result.velocity_commands_enu_m_s["c"], (0.0, 0.0, 0.0))

    def test_mixed_frames_hold_entire_fleet_and_duplicate_ids_rejected(self):
        a = DroneTrack("a", (0.0, 0.0, 2.0), (1.0, 0.0, 0.0), 1.0, "world_enu")
        b = DroneTrack("b", (20.0, 0.0, 2.0), (0.0, 0.0, 0.0), 1.0, "other")
        result = coordinate_separation([a, b], now_s=1.0, minimum_separation_m=3.0)
        self.assertEqual(set(result.actions.values()), {"CONSERVATIVE_HOLD"})
        self.assertEqual(result.velocity_commands_enu_m_s["a"], (0.0, 0.0, 0.0))
        with self.assertRaises(ValueError):
            coordinate_separation([a, a], now_s=1.0, minimum_separation_m=3.0)

    def test_stale_pair_holds_both_aircraft(self):
        result = coordinate_separation([
            DroneTrack("a", (0.0, 0.0, 2.0), (1.0, 0.0, 0.0), 1.0, "world_enu"),
            DroneTrack("b", (20.0, 0.0, 2.0), (0.0, 0.0, 0.0), 0.0, "world_enu"),
        ], now_s=1.0, minimum_separation_m=3.0, max_track_age_s=0.5)
        self.assertEqual(result.actions, {"a": "CONSERVATIVE_HOLD", "b": "CONSERVATIVE_HOLD"})


if __name__ == "__main__":
    unittest.main()
