import json
import math
import unittest

from aerox_core.economics import Alternative, EconomicsInputs, evaluate


def scenario(**overrides):
    values = dict(
        currency_unit="test-credit",
        capex={"aircraft": 1200.0, "batteries": 200.0, "charging": 300.0,
               "energy_storage": 100.0, "solar": 0.0, "computing": 80.0,
               "installation": 50.0, "spares": 70.0},
        monthly_opex={"electricity": 30.0, "maintenance": 20.0, "labor": 100.0,
                      "insurance_assumption": 10.0, "battery_replacement": 15.0,
                      "infrastructure_maintenance": 8.0, "communications": 4.0,
                      "computing": 3.0, "failed_delivery_handling": 5.0,
                      "regulatory_admin_assumption": 2.0},
        delivery_cost=2.0,
        km_cost=0.5,
        fleet_size=2,
        attempts_per_month=40.0,
        success_rate=0.9,
        km_per_attempt=6.0,
        kg_per_successful_delivery=0.4,
        revenue_per_successful_delivery=20.0,
        months=12,
        capex_life_months=36,
        monthly_capacity_per_drone=30.0,
        annual_discount_rate=0.05,
        alternatives=(Alternative("fictional bicycle", 8.0, 0.2),
                      Alternative("fictional van", 12.0, 0.8)),
    )
    values.update(overrides)
    return EconomicsInputs(**values)


class EconomicsTests(unittest.TestCase):
    def test_accounting_and_unit_economics_reconcile(self):
        inputs = scenario()
        report = evaluate(inputs)
        capex = sum(inputs.capex.values())
        monthly_opex = sum(inputs.monthly_opex.values())
        attempts = 480
        successes = 432
        variable = attempts * (2 + 0.5 * 6)
        allocated_capex = capex * 12 / 36
        self.assertEqual(report.label, "SIMULATION RESULTS")
        self.assertEqual(report.capex_total, capex)
        self.assertEqual(report.capex_allocated, allocated_capex)
        self.assertEqual(report.monthly_opex_total, monthly_opex)
        self.assertEqual(report.operating_cost_total, monthly_opex * 12 + variable)
        self.assertAlmostEqual(report.total_allocated_cost,
                               allocated_capex + monthly_opex * 12 + variable)
        self.assertEqual(report.successful_deliveries, successes)
        self.assertAlmostEqual(report.cost_per_drone, report.total_allocated_cost / 2)
        self.assertAlmostEqual(report.cost_per_successful_delivery,
                               report.total_allocated_cost / successes)
        self.assertAlmostEqual(report.cost_per_km, report.total_allocated_cost / (attempts * 6))
        self.assertAlmostEqual(report.cost_per_kg_km,
                               report.total_allocated_cost / (successes * 0.4 * 6))
        self.assertEqual(report.revenue_total, successes * 20)
        self.assertEqual(report.contribution_margin_total, successes * 20 - variable)
        self.assertAlmostEqual(report.fleet_utilization, attempts / (2 * 30 * 12))
        self.assertAlmostEqual(report.contribution_margin_per_delivery,
                               20 - (2 + 0.5 * 6) / 0.9)
        self.assertAlmostEqual(report.break_even_successful_deliveries,
                               (allocated_capex + monthly_opex * 12) /
                               report.contribution_margin_per_delivery)
        self.assertEqual(report.alternatives[0]["label"], "FICTIONAL ALTERNATIVE SCENARIO")
        self.assertTrue(all(item["fictional"] for item in report.alternatives))

    def test_npv_and_roi_use_documented_cashflows(self):
        inputs = scenario()
        report = evaluate(inputs)
        monthly_net = (40 * 0.9 * 20 - sum(inputs.monthly_opex.values()) - 40 * (2 + 0.5 * 6))
        monthly_rate = (1 + 0.05) ** (1 / 12) - 1
        expected_npv = sum(monthly_net / (1 + monthly_rate) ** month
                           for month in range(1, 13)) - sum(inputs.capex.values())
        self.assertAlmostEqual(report.npv, expected_npv)
        self.assertAlmostEqual(report.roi,
                               (report.revenue_total - report.total_allocated_cost) /
                               report.total_allocated_cost)

    def test_zero_volume_and_zero_success_are_defined(self):
        no_attempts = evaluate(scenario(attempts_per_month=0.0))
        self.assertEqual(no_attempts.successful_deliveries, 0)
        self.assertIsNone(no_attempts.cost_per_successful_delivery)
        self.assertIsNone(no_attempts.cost_per_km)
        self.assertIsNone(no_attempts.cost_per_kg_km)
        self.assertEqual(no_attempts.revenue_total, 0)
        zero_success = evaluate(scenario(success_rate=0.0))
        self.assertEqual(zero_success.successful_deliveries, 0)
        self.assertIsNone(zero_success.cost_per_successful_delivery)
        self.assertIsNone(zero_success.break_even_successful_deliveries)
        self.assertIsNone(zero_success.contribution_margin_per_delivery)
        json.dumps(zero_success.as_dict(), allow_nan=False)

    def test_zero_cost_inputs_produce_finite_values_and_no_divide_error(self):
        report = evaluate(scenario(capex={}, monthly_opex={}, delivery_cost=0.0,
                                   km_cost=0.0, revenue_per_successful_delivery=0.0,
                                   annual_discount_rate=0.0))
        self.assertEqual(report.total_allocated_cost, 0)
        self.assertIsNone(report.roi)
        self.assertIsNone(report.break_even_successful_deliveries)
        self.assertEqual(report.npv, 0)
        json.dumps(report.as_dict(), allow_nan=False)

    def test_reproducible_and_json_compatible_report(self):
        first = evaluate(scenario()).as_dict()
        second = evaluate(scenario()).as_dict()
        self.assertEqual(first, second)
        self.assertEqual(json.dumps(first, sort_keys=True), json.dumps(second, sort_keys=True))
        self.assertIn("Caller-supplied", first["assumption_disclosure"])

    def test_invalid_scenario_values_rejected(self):
        for kwargs in (
            {"currency_unit": ""}, {"capex": {"aircraft": -1}},
            {"monthly_opex": {"labor": math.nan}}, {"delivery_cost": -0.01},
            {"km_cost": math.inf}, {"fleet_size": 0}, {"fleet_size": True},
            {"attempts_per_month": -1}, {"success_rate": -0.1},
            {"success_rate": 1.01}, {"success_rate": math.nan},
            {"km_per_attempt": -0.1}, {"kg_per_successful_delivery": 0},
            {"revenue_per_successful_delivery": -1}, {"months": 0},
            {"capex_life_months": 0}, {"monthly_capacity_per_drone": 0},
            {"annual_discount_rate": -0.01},
        ):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                scenario(**kwargs)

    def test_invalid_or_duplicate_alternatives_rejected(self):
        for alt in (Alternative("walk", 0, 0),):
            self.assertIsInstance(alt, Alternative)
        for args in (("", 1, 1), ("van", -1, 1), ("van", 1, math.inf)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                Alternative(*args)
        with self.assertRaises(ValueError):
            scenario(alternatives=(Alternative("same", 1, 1), Alternative("same", 2, 2)))


if __name__ == "__main__":
    unittest.main()
