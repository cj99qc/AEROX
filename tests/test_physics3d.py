import unittest

from aerox_core.models.physics import QuadrotorParameters, QuadrotorState, hover_rotor_speed, step_quadrotor


class Physics3DTests(unittest.TestCase):
    def test_hover_has_near_zero_vertical_acceleration(self):
        p = QuadrotorParameters(1.2)
        speed = hover_rotor_speed(p)
        s = QuadrotorState(rotor_speed_rad_s=(speed,) * 4)
        out = step_quadrotor(s, p, (speed,) * 4, 0.01)
        self.assertAlmostEqual(out.velocity_m_s[2], 0.0, places=8)

    def test_differential_rotor_thrust_changes_attitude_and_lateral_position(self):
        p = QuadrotorParameters(1.2)
        speed = hover_rotor_speed(p)
        s = QuadrotorState()
        for _ in range(10):
            s = step_quadrotor(s, p, (speed * 1.05, speed * .95, speed * .95, speed * 1.05), .01)
        self.assertNotEqual(s.attitude_rad[0], 0.0)
        self.assertNotEqual(s.position_m[1], 0.0)

    def test_rejects_unbounded_step_and_malformed_command(self):
        p = QuadrotorParameters(1.0)
        with self.assertRaises(ValueError): step_quadrotor(QuadrotorState(), p, (0, 0, 0, 0), .101)
        with self.assertRaises(ValueError): step_quadrotor(QuadrotorState(), p, (0, 0, 0), .01)


if __name__ == "__main__": unittest.main()
