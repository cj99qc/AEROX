import unittest
from pathlib import Path

from aerox_core.contracts import MissionContract, MissionEnvelope, contract_from_dict
from aerox_core.geometry import enu_to_ned, ned_to_enu
from aerox_core.models import EnergyModel, QuadrotorParameters, QuadrotorState, hover_rotor_speed, load_config, step_quadrotor, validate_payload
from aerox_core.time import SimulationClock

class CoreTests(unittest.TestCase):
    def sample_contract(self):
        return MissionContract((1,2,3), (0,0,0), (1,0,0,0), "HOVER", {"soc": 0.8}, 0.2, (0,0,0), (), "SECURED", {"id":"job-1"}, None, "FREE", (), "READY")

    def test_fourteen_field_contract_round_trip(self):
        contract = self.sample_contract()
        self.assertEqual(len(contract.to_dict()), 14)
        self.assertEqual(contract_from_dict(contract.to_dict()), contract)

    def test_envelope_rejects_bad_frame(self):
        with self.assertRaises(ValueError):
            MissionEnvelope(self.sample_contract(), "0.1", "d1", "sim", "m1", 0, 0.0, coordinate_frame="XYZ")

    def test_frames_round_trip(self):
        self.assertEqual(ned_to_enu(enu_to_ned((1,2,3))), (1,2,3))

    def test_simulation_clock_is_monotonic(self):
        clock = SimulationClock()
        clock.advance(0.5)
        self.assertEqual(clock.now(), 0.5)
        with self.assertRaises(ValueError): clock.advance(-1)

    def test_hover_model_is_neutral(self):
        params = QuadrotorParameters(1.796)
        speed = hover_rotor_speed(params)
        state = step_quadrotor(QuadrotorState(rotor_speed_rad_s=(speed,) * 4), params, (speed,) * 4, 0.08)
        self.assertAlmostEqual(state.velocity_m_s[2], 0.0, places=6)

    def test_energy_reserve_changes_feasibility(self):
        estimate = EnergyModel(battery_capacity_wh=1.0).estimate(2.296, 100.0)
        self.assertFalse(estimate.feasible)
        self.assertGreater(estimate.reserve_wh, 0)

    def test_config_loads_and_validates(self):
        config = load_config(Path(__file__).parent.parent / "config" / "aerox.yaml")
        self.assertEqual(config.rotor_count, 4)
        self.assertAlmostEqual(config.max_payload_kg, 0.5)

    def test_payload_acceptance_boundary(self):
        self.assertTrue(validate_payload(0.00))
        self.assertTrue(validate_payload(0.20))
        self.assertTrue(validate_payload(0.50))
        self.assertFalse(validate_payload(0.52))
        self.assertFalse(validate_payload(0.65))

if __name__ == "__main__": unittest.main()

