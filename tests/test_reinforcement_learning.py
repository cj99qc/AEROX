"""Research-only checks for the simulator-independent RL comparison."""
import unittest
import random

from aerox_core.models.physics import QuadrotorState
from aerox_core.reinforcement_learning import (
    ComparisonConfig, ObservationNoise, observe_state, run_comparison,
)


class ReinforcementLearningTests(unittest.TestCase):
    def test_train_and_held_out_seeds_must_be_disjoint(self):
        with self.assertRaises(ValueError):
            ComparisonConfig(train_seeds=(1, 2), test_seeds=(2, 3))

    def test_policy_correction_cannot_expand_beyond_configured_limit(self):
        with self.assertRaises(ValueError):
            ComparisonConfig(correction_limit_m_s=.251)
        with self.assertRaises(ValueError):
            ComparisonConfig(training_episodes_per_seed=0)
        with self.assertRaises(ValueError):
            ComparisonConfig(minimum_q_advantage=float("nan"))

    def test_feedback_noise_applies_to_every_controller_state_channel(self):
        truth = QuadrotorState((1., 2., 3.), (.1, .2, .3), (100.,) * 4,
                               (.01, .02, .03), (.04, .05, .06))
        noise = ObservationNoise((.02,) * 3, (.03,) * 3, (.004,) * 3, (.02,) * 3)
        observed = observe_state(truth, random.Random(7), noise)
        self.assertNotEqual(observed.position_m, truth.position_m)
        self.assertNotEqual(observed.velocity_m_s, truth.velocity_m_s)
        self.assertNotEqual(observed.attitude_rad, truth.attitude_rad)
        self.assertNotEqual(observed.angular_rate_rad_s, truth.angular_rate_rad_s)
        self.assertEqual(observed.rotor_speed_rad_s, truth.rotor_speed_rad_s)

    def test_reproducible_held_out_comparison_and_deterministic_bounds(self):
        cfg = ComparisonConfig(train_seeds=(10, 11, 12), test_seeds=(80, 81), duration_s=1.0)
        first = run_comparison(cfg)
        second = run_comparison(cfg)
        self.assertEqual(first.as_dict(), second.as_dict())
        self.assertEqual(tuple(x.seed for x in first.conventional), cfg.test_seeds)
        self.assertEqual(tuple(x.seed for x in first.learned), cfg.test_seeds)
        self.assertEqual(tuple(x.seed for x in first.active_residual), cfg.test_seeds)
        self.assertEqual(first.action_limit_m_s, .25)
        self.assertTrue(first.safety_clamps)
        for row in (*first.conventional, *first.learned):
            self.assertLessEqual(row.max_tilt_rad, .35)
            self.assertLessEqual(row.max_rotor_rad_s, 900.0)
            self.assertGreaterEqual(row.tracking_rmse_m, 0.0)
            self.assertGreaterEqual(row.energy_proxy, 0.0)

    def test_report_labels_simulation_and_does_not_claim_gate_passage(self):
        report = run_comparison(ComparisonConfig(train_seeds=(1,), test_seeds=(50,), duration_s=.2))
        data = report.as_dict()
        self.assertEqual(data["label"], "SIMULATION RESULTS")
        self.assertIn("no Stage A gate passage", data["interpretation"])
        self.assertEqual(data["conventional"]["trials"], 1)
        self.assertEqual(data["learned"]["trials"], 1)
        self.assertEqual(data["training_episodes_per_seed"], 8)
        self.assertIn("mean_tracking_rmse_delta_m_learned_minus_conventional",
                      data["paired_comparison"])
        self.assertIn("mean_learned_correction_fraction", data["learned"])
        self.assertIn("active_residual", data)
        self.assertEqual(data["policy_settings"]["active_residual"]["minimum_q_advantage"], 0.0)
        self.assertEqual(data["policy_settings"]["fallback"]["minimum_q_advantage"], .5)
        self.assertIn("active_residual_mean_tracking_rmse_delta_m", data["paired_comparison"])


if __name__ == "__main__":
    unittest.main()
