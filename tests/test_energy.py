import math
import unittest
from dataclasses import replace
from pathlib import Path

from aerox_core.models import EnergyEstimate, EnergyModel, load_config


class PowerTests(unittest.TestCase):
    def test_hover_and_electrical_balance(self):
        model = EnergyModel()
        mass = 2.146
        draw = model.power(mass)
        area = 4 * math.pi * 0.127**2
        self.assertAlmostEqual(draw.induced_w, (mass * 9.80665)**1.5 / math.sqrt(2 * 1.225 * area))
        self.assertEqual(draw.drag_w, 0)
        self.assertEqual(draw.vertical_w, 0)
        self.assertAlmostEqual(draw.load_w, (draw.induced_w + 30) / (0.85 * 0.96) + 18)
        self.assertAlmostEqual(draw.load_w, draw.current_a * draw.terminal_voltage_v)
        self.assertAlmostEqual(draw.loss_w, draw.current_a**2 * 0.05)
        self.assertAlmostEqual(draw.battery_w, draw.current_a * 22.2)
        self.assertGreater(replace(model, esc_efficiency=0.90).power(mass).load_w, draw.load_w)

    def test_drag_vertical_motion_and_disarmed_power(self):
        model = EnergyModel(internal_resistance_ohm=0)
        climb = model.power(2, (4, 0, 2), (1, 4, 2))
        self.assertAlmostEqual(climb.drag_w, 0.5 * 1.225 * 0.08 * 5**3)
        self.assertEqual(climb.vertical_w, 0)
        self.assertAlmostEqual(model.power(2, (0, 0, 2)).vertical_w, 2 * 9.80665 * 2)
        self.assertEqual(model.power(2, (0, 0, -2)).vertical_w, 0)
        idle = model.power(2, airborne=False, wind_enu_m_s=(1, 0, -4))
        self.assertEqual(idle.battery_w, 18)
        self.assertEqual(idle.terminal_voltage_v, 22.2)
        with self.assertRaises(ValueError):
            model.power(2, (1, 0, 0), airborne=False)

    def test_impossible_power_fails_closed(self):
        with self.assertRaisesRegex(ValueError, "cannot supply"):
            EnergyModel(internal_resistance_ohm=1).budget(0.2, 1000)

    def test_model_rejects_invalid_parameters(self):
        for args in (dict(reserve_fraction=1), dict(esc_efficiency=0), dict(motor_efficiency=1.1),
                     dict(internal_resistance_ohm=-1), dict(open_circuit_voltage_v=0),
                     dict(rotor_radius_m=0), dict(rotor_count=3), dict(battery_capacity_wh=math.nan),
                     dict(empty_mass_kg=0), dict(air_density_kg_m3=math.inf)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                EnergyModel(**args)


class BudgetTests(unittest.TestCase):
    def test_original_positional_interface_matches_fixed_mass_budget(self):
        model = EnergyModel(120, 0.2, 1.225, 0.127, 4, 0.85, 18)
        estimate = model.estimate(1.996, 1000, 7, 3, 60)
        self.assertIsInstance(estimate, EnergyEstimate)
        fixed = model.budget(0.2, 1000, return_payload_kg=0.2, cruise_speed_m_s=7,
                             wind_enu_m_s=(-3, 0, 0), handling_time_s=60)
        self.assertAlmostEqual(estimate.total_wh, fixed.total_wh)
        self.assertEqual(estimate.reserve_wh, fixed.reserve_wh)
        self.assertEqual(estimate.feasible, fixed.feasible)
        self.assertIn("reserve", estimate.explanation)
        self.assertAlmostEqual(estimate.induced_power_w, model.power(1.996).induced_w)

    def test_integral_and_ledger_conservation(self):
        model = EnergyModel()
        result = model.budget(0.35, 1000, soc=0.8, health=0.9, temperature_c=15,
                              wind_enu_m_s=(0, 2, 0), waiting_time_s=15,
                              repositioning_distance_m=100)
        self.assertAlmostEqual(result.total_wh, result.repositioning_wh + result.outbound_wh +
                               result.handling_wh + result.waiting_wh + result.return_wh)
        integrated = sum(s.power.battery_w * s.duration_s for s in result.segments) / 3600
        self.assertAlmostEqual(integrated, result.total_wh + result.diversion_wh)
        self.assertAlmostEqual(result.uncertainty_wh, 0.1 * integrated)
        self.assertAlmostEqual(result.required_wh, integrated * 1.1 + 24)
        self.assertAlmostEqual(result.available_wh, 120 * 0.8 * 0.9 * 0.95)
        self.assertAlmostEqual(result.margin_wh, result.available_wh - result.required_wh)
        self.assertTrue(result.feasible)
        self.assertGreater(result.waiting_wh / 15, result.handling_wh / 45)
        self.assertGreater(result.repositioning_wh, 0)
        self.assertGreater(result.diversion_wh, 0)
        self.assertEqual([s.mode for s in result.segments if s.phase == "outbound"],
                         ["takeoff", "cruise", "landing"])

    def test_return_load_and_wind_reversal(self):
        model = EnergyModel()
        loaded = model.budget(0.35, 1000, return_payload_kg=0.35)
        empty = model.budget(0.35, 1000)
        self.assertAlmostEqual(loaded.outbound_wh, loaded.return_wh)
        self.assertGreater(loaded.return_wh, empty.return_wh)
        head = model.budget(0.35, 1000, return_payload_kg=0.35, wind_enu_m_s=(-3, 0, 0))
        self.assertGreater(head.outbound_wh, loaded.outbound_wh)
        self.assertLess(head.return_wh, loaded.return_wh)
        rotated = model.budget(0.35, 1000, return_payload_kg=0.35,
                               heading_rad=math.pi / 2, wind_enu_m_s=(0, -3, 0))
        self.assertAlmostEqual(head.total_wh, rotated.total_wh)
        cross = model.budget(0.35, 1000, wind_enu_m_s=(0, 3, 0))
        self.assertGreater(cross.total_wh, empty.total_wh)

    def test_reserve_is_held_even_when_uncertainty_and_diversion_are_zero(self):
        model = EnergyModel()
        base = model.budget(0.2, 1000, diversion_distance_m=0, uncertainty_fraction=0)
        self.assertEqual(base.diversion_wh, 0)
        self.assertEqual(base.uncertainty_wh, 0)
        self.assertAlmostEqual(base.required_wh, base.total_wh + 24)
        self.assertEqual(base.total_wh, model.budget(0.2, 1000).total_wh)
        soc = (base.required_wh + 0.01) / 120
        self.assertTrue(model.budget(0.2, 1000, soc=soc, diversion_distance_m=0,
                                     uncertainty_fraction=0).feasible)
        self.assertFalse(model.budget(0.2, 1000, soc=soc).feasible)
        self.assertFalse(model.budget(0, 0, soc=0.20).feasible)

    def test_state_of_health_and_temperature_affect_supply_and_demand(self):
        model = EnergyModel()
        fresh = model.budget(0.35, 1000, soc=0.5)
        self.assertTrue(fresh.feasible)
        for kwargs in (dict(health=0.7), dict(temperature_c=-10), dict(health=0)):
            with self.subTest(kwargs=kwargs):
                impaired = model.budget(0.35, 1000, soc=0.5, **kwargs)
                self.assertFalse(impaired.feasible)
                self.assertGreater(impaired.total_wh, fresh.total_wh)
                self.assertLess(impaired.available_wh, fresh.available_wh)
                self.assertEqual(impaired.reserve_wh, fresh.reserve_wh)
                self.assertIn("exceeds", impaired.explanation)

    def test_configured_payload_limits_apply_to_both_legs(self):
        config = load_config(Path(__file__).resolve().parents[1] / "config" / "aerox.json")
        model = EnergyModel.from_config(config)
        for payload in (0, 0.2, 0.5):
            self.assertTrue(model.budget(payload, 500).feasible)
        for payload in (-1, 0.501, 0.52, 0.65, math.nan):
            with self.subTest(payload=payload):
                with self.assertRaises(ValueError):
                    model.budget(payload, 500)
                with self.assertRaises(ValueError):
                    model.budget(0, 500, return_payload_kg=payload)
        reduced = EnergyModel.from_config(replace(config, max_payload_kg=0.1))
        with self.assertRaises(ValueError):
            reduced.budget(0.2, 500)

    def test_invalid_requests_fail_closed(self):
        model = EnergyModel()
        for kwargs in (dict(soc=1.1), dict(soc=math.nan), dict(health=-1),
                       dict(temperature_c=math.nan), dict(heading_rad=math.inf),
                       dict(uncertainty_fraction=-0.1), dict(diversion_distance_m=-1),
                       dict(cruise_speed_m_s=0), dict(altitude_m=0), dict(handling_time_s=-1),
                       dict(waiting_time_s=-1), dict(repositioning_distance_m=-1),
                       dict(wind_enu_m_s=(0, 0)), dict(wind_enu_m_s=(0, 0, math.nan))):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                model.budget(0.2, 100, **kwargs)
        for mass, distance in ((0, 1), (math.nan, 1), (2, -1), (2, math.inf)):
            with self.assertRaises(ValueError):
                model.estimate(mass, distance)
