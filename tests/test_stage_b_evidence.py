"""Stage B CPU scenario checks, kept separate from the external runtime gate."""
import unittest

from aerox_core.evidence.stage_b import evaluate_stage_b


class StageBScenarioTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = evaluate_stage_b()

    def test_chargenets_five_conflict_cases_and_route_safety(self):
        report = self.report
        self.assertEqual(report["chargenet"]["passed"], 5)
        self.assertEqual(report["chargenet"]["total"], 5)
        self.assertFalse(report["chargenet"]["double_booking"])
        self.assertEqual(
            {item["case"] for item in report["chargenet"]["scenarios"]},
            {
                "normal_pad_booking_held_to_active",
                "simultaneous_double_booking_gets_distinct_pads",
                "all_pads_occupied_wait1_low_soc_priority",
                "pad_fault_blocks_and_safely_reassigns_queue",
                "stale_held_server_watchdog_reassigns",
            },
        )
        self.assertTrue(report["route_safety"]["direct_route_intersects"])
        self.assertTrue(report["route_safety"]["zero_nfz_entries"])
        self.assertEqual(report["route_safety"]["gust_action"], "GROUND")

    def test_crossing_holds_then_resumes_and_finishes(self):
        crossing = self.report["fleet"]["crossing"]
        trace = crossing["trace"]
        self.assertGreaterEqual(crossing["minimum_separation_m"], 5)
        self.assertEqual((trace[-1]["east_m"], trace[-1]["north_m"]), (10, 10))
        holds = [(a, b) for a, b in zip(trace, trace[1:])
                 if a["actions"]["north"] == "YIELD_HOLD"]
        self.assertTrue(holds)
        for a, b in holds:
            self.assertEqual(a["north_m"], b["north_m"])
            self.assertGreater(b["east_m"], a["east_m"])

    def test_zone_appears_mid_route_and_detour_reaches_destination(self):
        route = self.report["route_safety"]
        self.assertEqual(route["zone_activated_at_m"], [-6, 0])
        self.assertEqual(route["reroute_m"][-1], [10, 0])
        self.assertGreater(route["rerouted_path_cost_cells"], route["clear_route_cost_cells"])
        self.assertEqual(len(route["reroute_m"]) - 1, route["rerouted_path_cost_cells"])

    def test_dispatch_excludes_grounded_and_faulted_aircraft(self):
        decision = self.report["dispatch"]
        self.assertEqual(decision["selected"], "drone_ready")
        self.assertEqual(set(decision["rejected"]), {"drone_grounded", "drone_faulty"})
        self.assertTrue(decision["grounded_excluded"])

    def test_model_is_not_misreported_as_stage_b_gate_pass(self):
        report = self.report
        self.assertTrue(report["fleet"]["separation_clear"])
        self.assertTrue(report["fleet"]["intruder_give_way"]["clear"])
        self.assertEqual(report["fleet"]["intruder_give_way"]["action"], "YIELD_HOLD")
        self.assertTrue(report["fleet"]["three_drone_stale_gps"]["conservative_hold"])
        self.assertEqual(report["fleet"]["three_drone_stale_gps"]["drone_id"], "aerox_2")
        self.assertFalse(report["software_scenario_checks"]["B1_isolated_concurrent_drones"])
        self.assertEqual(report["gate_status"], "IN_PROGRESS")
        self.assertTrue(report["return_item"]["flight_dynamics_simulated"])
        self.assertTrue(report["return_item"]["complete"])

    def test_local_hub_capacity_report_is_reproducible(self):
        twin = self.report["hub_local_capacity_twin"]
        self.assertEqual(twin["seed"], 42)
        self.assertEqual(sum(twin["hub_assignments"].values()), 40)
        self.assertEqual(set(twin["hub_assignments"]), {"north", "south"})


if __name__ == "__main__":
    unittest.main()
