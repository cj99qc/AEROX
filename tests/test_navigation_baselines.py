import math
import unittest

from aerox_core.navigation_baselines import (
    FullReplanBaseline,
    OccupancyGrid,
    astar,
    benchmark_shortest_paths,
    dijkstra,
)


class OccupancyGridPlannerTests(unittest.TestCase):
    def test_astar_and_dijkstra_find_same_shortest_cost(self):
        grid = OccupancyGrid(8, 6, frozenset({(2, 0), (2, 1), (2, 2), (5, 3)}))
        a_star, dijk = benchmark_shortest_paths(grid, (0, 0), (7, 5))

        self.assertTrue(a_star.reachable)
        self.assertTrue(dijk.reachable)
        self.assertEqual(a_star.algorithm, "astar")
        self.assertEqual(dijk.algorithm, "dijkstra")
        self.assertEqual(a_star.cost, dijk.cost)
        self.assertEqual(a_star.cost, len(a_star.path) - 1)
        self.assertEqual(a_star.path[0], (0, 0))
        self.assertEqual(a_star.path[-1], (7, 5))
        self.assertGreater(a_star.expanded_nodes, 0)
        self.assertGreater(dijk.expanded_nodes, 0)
        self.assertGreaterEqual(a_star.runtime_s, 0.0)
        self.assertGreaterEqual(dijk.runtime_s, 0.0)
        for path in (a_star.path, dijk.path):
            self.assertTrue(all(cell not in grid.blocked for cell in path))
            self.assertTrue(all(abs(x1 - x2) + abs(y1 - y2) == 1
                                for (x1, y1), (x2, y2) in zip(path, path[1:])))

    def test_results_are_deterministic_except_runtime_measurement(self):
        grid = OccupancyGrid(5, 5, frozenset({(2, 1), (2, 2), (2, 3)}))
        first = astar(grid, (0, 2), (4, 2))
        second = astar(grid, (0, 2), (4, 2))
        self.assertEqual((first.path, first.cost, first.expanded_nodes),
                         (second.path, second.cost, second.expanded_nodes))

    def test_unreachable_or_blocked_endpoints_have_no_path(self):
        divided = OccupancyGrid(3, 3, frozenset({(1, 0), (1, 1), (1, 2)}))
        result = dijkstra(divided, (0, 1), (2, 1))
        self.assertFalse(result.reachable)
        self.assertEqual(result.path, ())
        self.assertTrue(math.isinf(result.cost))

        blocked_start = astar(OccupancyGrid(2, 2, frozenset({(0, 0)})), (0, 0), (1, 1))
        self.assertFalse(blocked_start.reachable)
        self.assertEqual(blocked_start.expanded_nodes, 0)

    def test_start_equal_goal_has_zero_cost(self):
        result = astar(OccupancyGrid(2, 2), (1, 1), (1, 1))
        self.assertEqual(result.path, ((1, 1),))
        self.assertEqual(result.cost, 0.0)
        self.assertEqual(result.expanded_nodes, 0)

    def test_grid_and_query_validation(self):
        with self.assertRaises(ValueError):
            OccupancyGrid(0, 2)
        with self.assertRaises(ValueError):
            OccupancyGrid(2, 2, frozenset({(2, 0)}))
        with self.assertRaises(ValueError):
            astar(OccupancyGrid(2, 2), (-1, 0), (1, 1))
        with self.assertRaises(ValueError):
            dijkstra(OccupancyGrid(2, 2), (0.0, 0), (1, 1))

    def test_full_replan_baseline_recomputes_after_occupancy_change(self):
        clear = OccupancyGrid(5, 3)
        baseline = FullReplanBaseline(clear, (0, 1), (4, 1))
        initial = baseline.result
        self.assertEqual(initial.cost, 4.0)
        self.assertEqual(baseline.replan_count, 1)

        self.assertIs(baseline.update_grid(clear), initial)
        self.assertEqual(baseline.replan_count, 1)

        changed = clear.with_blocked(frozenset({(2, 1)}))
        replanned = baseline.update_grid(changed)
        self.assertEqual(baseline.replan_count, 2)
        self.assertEqual(replanned.cost, 6.0)
        self.assertNotIn((2, 1), replanned.path)
        self.assertEqual(replanned.algorithm, "astar")

    def test_full_replan_can_report_newly_unreachable_goal(self):
        baseline = FullReplanBaseline(OccupancyGrid(3, 3), (0, 1), (2, 1), "dijkstra")
        sealed = OccupancyGrid(3, 3, frozenset({(1, 0), (1, 1), (1, 2)}))
        result = baseline.update_grid(sealed)
        self.assertFalse(result.reachable)
        self.assertEqual(result.algorithm, "dijkstra")
        self.assertEqual(baseline.replan_count, 2)

    def test_full_replan_rejects_unknown_algorithm(self):
        with self.assertRaises(ValueError):
            FullReplanBaseline(OccupancyGrid(2, 2), (0, 0), (1, 1), "dstar")


if __name__ == "__main__":
    unittest.main()
