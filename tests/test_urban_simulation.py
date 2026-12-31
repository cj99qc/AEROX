import unittest

from aerox_core.evidence.urban_demo import build_report
from aerox_core.simulation.urban import (make_ottawa_block, score_reference_navigation,
    score_trained_navigation, train_urban_policy)


class UrbanSimulationTests(unittest.TestCase):
    def test_seeded_scene_is_deterministic_and_bounded(self):
        a, b = make_ottawa_block(12), make_ottawa_block(12)
        self.assertEqual(a.as_dict(), b.as_dict())
        self.assertEqual(len(a.obstacles), 9)
        self.assertEqual(a.route_m[0], a.route_m[-1])
        with self.assertRaises(ValueError):
            make_ottawa_block(1, people=9)

    def test_tree_is_static_and_agents_move_with_bounded_paths(self):
        scene = make_ottawa_block(8)
        for obstacle in scene.obstacles:
            if obstacle.kind == "tree":
                self.assertEqual(obstacle.position_at(0), obstacle.position_at(20))
            else:
                for t in range(0, 100):
                    x, y = obstacle.position_at(t)
                    self.assertGreaterEqual(x, min(obstacle.path_start_m[0], obstacle.path_end_m[0]))
                    self.assertLessEqual(x, max(obstacle.path_start_m[0], obstacle.path_end_m[0]))

    def test_matched_policy_metrics_and_report_are_reproducible(self):
        scene = make_ottawa_block(17)
        baseline = score_reference_navigation(scene)
        hybrid = score_reference_navigation(scene, policy="hybrid")
        self.assertEqual(baseline.seed, hybrid.seed)
        self.assertGreaterEqual(baseline.route_length_m, 0)
        self.assertGreaterEqual(hybrid.minimum_clearance_m, baseline.minimum_clearance_m - 100)
        self.assertEqual(build_report((17,)), build_report((17,)))
        q, meta = train_urban_policy(train_seeds=(101, 102), episodes_per_seed=1)
        self.assertGreater(meta["q_states"], 0)
        trained = score_trained_navigation(scene, q)
        self.assertEqual(trained.seed, scene.seed)
        self.assertIn("noisy", meta["observation"])
        progress=[]
        train_urban_policy(train_seeds=(105,),episodes_per_seed=1,progress_callback=progress.append)
        self.assertEqual(len(progress),1)
        self.assertEqual(progress[0]["episode"],1)
        report = build_report((17,))
        self.assertIn("oracle", report["limitations"][2])
        self.assertIn("trained_tabular_6dof", report["runs"][0])
        self.assertIn("conventional_6dof", report["runs"][0])
        self.assertEqual(report["runs"][0]["conventional_6dof"]["completed"],
                         report["runs"][0]["trained_tabular_6dof"]["completed"])
        self.assertEqual(report["curriculum_gate"]["decision"], "advance")
        self.assertTrue(set(report["curriculum_gate"]["seeds"]).isdisjoint((17,)))


if __name__ == "__main__":
    unittest.main()
