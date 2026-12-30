import unittest

from aerox_core.fleet import DroneTrack, separation_guard


class SeparationGuardTests(unittest.TestCase):
    def setUp(self):
        self.first = DroneTrack("aerox_0", (-5.0, 0.0, 2.0),
                                (1.0, 0.0, 0.0), 10.0, "world_enu")
        self.crossing = DroneTrack("aerox_1", (5.0, 0.0, 2.0),
                                   (-1.0, 0.0, 0.0), 10.0, "world_enu")

    def test_predicted_head_on_crossing_overrides_velocity(self):
        decision = separation_guard(self.first, self.crossing, now_s=10.1,
                                    minimum_separation_m=3.0)
        self.assertEqual(decision.action, "YIELD_HOLD")
        self.assertEqual(decision.velocity_command_enu_m_s, (0.0, 0.0, 0.0))
        self.assertGreater(decision.current_distance_m, 3.0)
        self.assertLess(decision.predicted_min_distance_m, 3.0)

    def test_fresh_but_skewed_samples_are_aligned_to_common_time(self):
        delayed_own = DroneTrack("aerox_0", (-5.2, 0.0, 2.0),
                                 (1.0, 0.0, 0.0), 9.8, "world_enu")
        decision = separation_guard(delayed_own, self.crossing, now_s=10.1,
                                    minimum_separation_m=3.0,
                                    max_track_age_s=0.5)
        self.assertEqual(decision.action, "YIELD_HOLD")

    def test_three_drone_stale_gps_forces_conservative_hold(self):
        stale_aerox_2 = DroneTrack("aerox_2", (0.0, 8.0, 2.0),
                                   (0.0, -1.0, 0.0), 8.0, "world_enu")
        decision = separation_guard(self.first, stale_aerox_2, now_s=10.0,
                                    minimum_separation_m=3.0,
                                    max_track_age_s=0.5)
        self.assertEqual(decision.action, "CONSERVATIVE_HOLD")
        self.assertEqual(decision.velocity_command_enu_m_s, (0.0, 0.0, 0.0))
        self.assertIn("stale", decision.reason)

    def test_missing_or_mismatched_frame_fails_closed(self):
        missing = separation_guard(self.first, None, now_s=10.0,
                                   minimum_separation_m=3.0)
        mismatch = separation_guard(
            self.first,
            DroneTrack("other", (100.0, 100.0, 100.0), (0.0, 0.0, 0.0),
                       10.0, "different_frame"),
            now_s=10.0, minimum_separation_m=3.0,
        )
        self.assertEqual(missing.action, "CONSERVATIVE_HOLD")
        self.assertEqual(mismatch.action, "CONSERVATIVE_HOLD")

    def test_safe_tracks_keep_current_velocity(self):
        far = DroneTrack("far", (20.0, 20.0, 2.0), (0.2, 0.0, 0.0),
                         10.0, "world_enu")
        decision = separation_guard(self.first, far, now_s=10.1,
                                    minimum_separation_m=3.0)
        self.assertEqual(decision.action, "CLEAR")
        self.assertEqual(decision.velocity_command_enu_m_s,
                         self.first.velocity_enu_m_s)

    def test_future_timestamps_and_invalid_threshold_rejected(self):
        future = DroneTrack("future", (1.0, 1.0, 1.0), (0.0, 0.0, 0.0),
                            11.0, "world_enu")
        decision = separation_guard(self.first, future, now_s=10.0,
                                    minimum_separation_m=3.0)
        self.assertEqual(decision.action, "CONSERVATIVE_HOLD")
        with self.assertRaises(ValueError):
            separation_guard(self.first, future, now_s=10.0,
                             minimum_separation_m=0.0)


if __name__ == "__main__":
    unittest.main()
