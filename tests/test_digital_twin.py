import unittest

from aerox_core.digital_twin import TwinConfig, run_fleet_experiment, run_monte_carlo


class DigitalTwinTests(unittest.TestCase):
    def test_reproducible_seed_and_metrics(self):
        config = TwinConfig(drones=3, chargers=1, requests=30)
        a = run_fleet_experiment(config, 12)
        self.assertEqual(a, run_fleet_experiment(config, 12))
        self.assertLessEqual(a["served"], a["requests"])
        self.assertGreaterEqual(a["charging_utilization"], 0)
        self.assertEqual(a["dispatch_wait_sample_count"], a["requests"] - a["cancelled"])
        self.assertIn("including deadline misses", a["dispatch_wait_population"])

    def test_more_chargers_reduce_queueing_in_saturated_case(self):
        one = run_fleet_experiment(TwinConfig(drones=8, chargers=1, requests=120, mean_interarrival_s=20), 4)
        four = run_fleet_experiment(TwinConfig(drones=8, chargers=4, requests=120, mean_interarrival_s=20), 4)
        self.assertLessEqual(four["mean_dispatch_wait_s"], one["mean_dispatch_wait_s"])

    def test_monte_carlo_reports_seeds_ci_and_simulated_provenance(self):
        result = run_monte_carlo(TwinConfig(requests=20), (1, 2, 3))
        self.assertEqual(result["seeds"], [1, 2, 3])
        self.assertTrue(result["measurements_are_simulated"])
        self.assertIn("earliest free time", result["assumptions"][7])
        ci = result["summary"]["service_rate"]
        self.assertLessEqual(ci["ci95_low"], ci["mean"])
        self.assertGreaterEqual(ci["ci95_high"], ci["mean"])

    def test_invalid_scenario_rejected(self):
        with self.assertRaises(ValueError):
            TwinConfig(drones=0)
        with self.assertRaises(ValueError):
            run_monte_carlo(seeds=())


if __name__ == "__main__":
    unittest.main()
