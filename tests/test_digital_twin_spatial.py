import math
import unittest

from aerox_core.digital_twin import DemandZone, Hub, TwinConfig, run_fleet_experiment, run_monte_carlo


class SpatialDigitalTwinTests(unittest.TestCase):
    def test_configured_drone_capacity_is_local_to_assigned_hub(self):
        shared = dict(
            drones=4, chargers=4, requests=40, mean_interarrival_s=1,
            flight_s=10, charge_s=1, deadline_s=1000,
            hubs=(Hub("busy", 0, 0), Hub("idle", 1000, 0)),
            demand_zones=(DemandZone("busy-zone", 10, 0),),
        )
        pooled = run_fleet_experiment(TwinConfig(**shared), seed=19)
        local = run_fleet_experiment(TwinConfig(
            **{**shared, "hubs": (Hub("busy", 0, 0, 1, 3), Hub("idle", 1000, 0, 3, 1))}
        ), seed=19)
        self.assertEqual(local["hub_assignments"], {"busy": 40})
        self.assertGreater(local["mean_dispatch_wait_s"], pooled["mean_dispatch_wait_s"])
        report = run_monte_carlo(TwinConfig(**{
            **shared, "hubs": (Hub("busy", 0, 0, 1, 3), Hub("idle", 1000, 0, 3, 1))
        }), (19,))
        self.assertEqual(report["configuration"]["hub_capacities"]["busy"], {"drones": 1, "chargers": 3})

    def test_configured_charger_capacity_is_local_to_assigned_hub(self):
        shared = dict(
            drones=4, chargers=4, requests=40, mean_interarrival_s=1,
            flight_s=1, charge_s=20, deadline_s=1000,
            hubs=(Hub("busy", 0, 0), Hub("idle", 1000, 0)),
            demand_zones=(DemandZone("busy-zone", 10, 0),),
        )
        pooled = run_fleet_experiment(TwinConfig(**shared), seed=23)
        local = run_fleet_experiment(TwinConfig(
            **{**shared, "hubs": (Hub("busy", 0, 0, 2, 1), Hub("idle", 1000, 0, 2, 3))}
        ), seed=23)
        self.assertGreater(local["mean_dispatch_wait_s"], pooled["mean_dispatch_wait_s"])

    def test_hub_capacity_configuration_validation(self):
        with self.assertRaisesRegex(ValueError, "sum to the configured total"):
            TwinConfig(drones=3, chargers=2, hubs=(Hub("a", 0, 0, 1, 1), Hub("b", 1, 0, 1, 1)),
                       demand_zones=(DemandZone("z", 0, 0),))
        with self.assertRaisesRegex(ValueError, "every hub"):
            TwinConfig(drones=2, chargers=2, hubs=(Hub("a", 0, 0, 1, 1), Hub("b", 1, 0)),
                       demand_zones=(DemandZone("z", 0, 0),))
        with self.assertRaisesRegex(ValueError, "non-negative integer"):
            TwinConfig(drones=1, chargers=1, hubs=(Hub("a", 0, 0, 1.5, 1),),
                       demand_zones=(DemandZone("z", 0, 0),))
        with self.assertRaisesRegex(ValueError, "require demand zones"):
            TwinConfig(hubs=(Hub("a", 0, 0, 10, 2),))

    def test_nearest_hub_assignments_and_distance_are_reported(self):
        config = TwinConfig(
            drones=2, chargers=2, requests=50, mean_interarrival_s=1,
            hubs=(Hub("west", 0, 0), Hub("east", 1000, 0)),
            demand_zones=(DemandZone("west-zone", 100, 0, 1), DemandZone("east-zone", 900, 0, 1)),
        )
        result = run_fleet_experiment(config, seed=31)
        self.assertGreater(result["hub_assignments"].get("west", 0), 0)
        self.assertGreater(result["hub_assignments"].get("east", 0), 0)
        self.assertAlmostEqual(result["mean_round_trip_distance_m"], 200.0)

    def test_weather_changes_duration_and_is_seed_reproducible(self):
        base = TwinConfig(drones=4, chargers=2, requests=30, mean_interarrival_s=1)
        weather = TwinConfig(drones=4, chargers=2, requests=30, mean_interarrival_s=1,
                             weather_speed_mps=5, weather_std_mps=1,
                             weather_flight_time_per_mps=0.1, weather_charge_time_per_mps=0.02)
        a = run_fleet_experiment(weather, 8)
        self.assertEqual(a, run_fleet_experiment(weather, 8))
        self.assertGreater(a["mean_weather_speed_mps"], 0)
        self.assertGreater(a["horizon_s"], run_fleet_experiment(base, 8)["horizon_s"])

    def test_spatial_monte_carlo_reproducible_and_discloses_assumptions(self):
        config = TwinConfig(requests=12, hubs=(Hub("h", 0, 0),),
                            demand_zones=(DemandZone("z", 10, 0),), distance_flight_time_per_m=0.1)
        first = run_monte_carlo(config, (2, 4, 6))
        self.assertEqual(first, run_monte_carlo(config, (2, 4, 6)))
        self.assertTrue(first["measurements_are_simulated"])
        self.assertIn("no route obstacles, geography constraints, correlated weather, or inter-hub drone repositioning",
                      first["assumptions"])
        self.assertEqual(first["runs"][0]["hub_assignments"], {"h": 12})

    def test_invalid_spatial_scenarios_rejected(self):
        with self.assertRaises(ValueError):
            TwinConfig(demand_zones=(DemandZone("orphan", 0, 0),))
        with self.assertRaises(ValueError):
            TwinConfig(hubs=(Hub("bad", float("nan"), 0),))
        with self.assertRaises(ValueError):
            TwinConfig(demand_zones=(DemandZone("zero", 0, 0, 0),), hubs=(Hub("h", 0, 0),))

    def test_finite_validation_covers_stochastic_and_duration_fields(self):
        fields = ("cancellation_probability", "outage_probability", "weather_speed_mps",
                  "weather_direction_rad", "weather_flight_time_per_mps",
                  "weather_charge_time_per_mps", "weather_std_mps", "distance_flight_time_per_m")
        for field in fields:
            for value in (float("nan"), float("inf"), -float("inf")):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    TwinConfig(**{field: value})

    def test_weather_direction_changes_headwind_effect(self):
        common = dict(drones=1, chargers=1, requests=1, mean_interarrival_s=1,
                      hubs=(Hub("h", 0, 0),), demand_zones=(DemandZone("z", 100, 0),),
                      weather_speed_mps=5, weather_flight_time_per_mps=0.2)
        headwind = run_fleet_experiment(TwinConfig(**common, weather_direction_rad=math.pi), 4)
        tailwind = run_fleet_experiment(TwinConfig(**common, weather_direction_rad=0), 4)
        self.assertGreater(headwind["horizon_s"], tailwind["horizon_s"])

    def test_single_run_interval_unavailable_and_duplicate_seeds_rejected(self):
        report = run_monte_carlo(TwinConfig(requests=5), (9,))
        self.assertIsNone(report["summary"]["service_rate"]["ci95_low"])
        self.assertIn("unavailable", report["summary"]["service_rate"]["ci95_status"])
        with self.assertRaises(ValueError):
            run_monte_carlo(seeds=(1, 1))


if __name__ == "__main__":
    unittest.main()
