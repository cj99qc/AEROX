"""SIMULATION RESULTS only. Regression checks for the loaded X quad."""
import math
from dataclasses import replace
import unittest
from unittest.mock import patch

from aerox_core.flight import FlightPhase, NavigationConfig, Waypoint, run_flight
from aerox_core.flight.control import control, mix
from aerox_core.models.config import DEFAULT
from aerox_core.models.physics import QuadrotorParameters, QuadrotorState, hover_rotor_speed, step_quadrotor
from aerox_core.safety import SafetyState


class PlantTests(unittest.TestCase):
    def setUp(self):
        self.params = QuadrotorParameters(DEFAULT.empty_mass_kg)
        self.speed = hover_rotor_speed(self.params)
        self.hover = QuadrotorState(rotor_speed_rad_s=(self.speed,) * 4)

    def test_motor_lag_and_equilibrium_are_distinct(self):
        transient = step_quadrotor(QuadrotorState(), self.params, (self.speed,) * 4, 0.08)
        self.assertAlmostEqual(transient.rotor_speed_rad_s[0], self.speed * (1 - math.exp(-1)))
        self.assertLess(transient.velocity_m_s[2], 0)
        s = self.hover
        for _ in range(500):
            s = step_quadrotor(s, self.params, (self.speed,) * 4, 0.02)
        self.assertLess(math.hypot(*s.position_m), 1e-9)
        self.assertLess(math.hypot(*s.angular_rate_rad_s), 1e-9)

    def test_geometry_from_cross_product(self):
        for i, (roll, pitch, yaw) in enumerate(((1,-1,1), (-1,-1,-1), (-1,1,1), (1,1,-1))):
            speeds = [self.speed] * 4
            speeds[i] *= 1.1
            s = step_quadrotor(self.hover, self.params, tuple(speeds), 0.01)
            for rate, sign in zip(s.angular_rate_rad_s, (roll, pitch, yaw)):
                self.assertGreater(rate * sign, 0)
            self.assertGreater(s.velocity_m_s[0] * pitch, 0)
            self.assertLess(s.velocity_m_s[1] * roll, 0)

    def test_mixer_torques_and_saturation(self):
        p = self.params
        for axis in range(3):
            cmd = mix(p, p.mass_kg * p.gravity_m_s2, tuple(.01 if i == axis else 0 for i in range(3)))
            s = step_quadrotor(QuadrotorState(rotor_speed_rad_s=cmd), p, cmd, 0.01)
            for i, rate in enumerate(s.angular_rate_rad_s):
                self.assertAlmostEqual(rate * p.inertia_kg_m2[i] / .01, .01 if i == axis else 0)
        self.assertTrue(all(0 <= x <= p.max_rotor_speed_rad_s for x in mix(p, 300, (-30, 20, 15))))

    def test_yaw_aware_world_commands(self):
        for yaw in (0, math.pi / 2, -1.2, math.pi):
            for ref in ((1,0,0), (-1,0,0), (0,1,0), (0,-1,0)):
                s = replace(self.hover, attitude_rad=(0,0,yaw))
                for _ in range(20):
                    cmd = control(s, self.params, NavigationConfig(yaw_rad=yaw), ref)
                    s = step_quadrotor(s, self.params, cmd, .02)
                self.assertGreater(sum(x*y for x,y in zip(ref, s.velocity_m_s)), .05)

    def test_invalid_config_and_inertia(self):
        for value in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                NavigationConfig(dt_s=value)
        with self.assertRaises(ValueError):
            QuadrotorParameters(1, inertia_kg_m2=(1, 1, 3))


class ClosedLoopTests(unittest.TestCase):
    def test_prearm_rejection_never_runs_plant(self):
        with patch("aerox_core.flight.navigation.step_quadrotor") as step:
            for mass in (-1, .501, .52, .65, math.nan, math.inf):
                result = run_flight(safety=SafetyState(False, True, mass))
                self.assertEqual(result.phase, FlightPhase.FAILED)
                self.assertEqual(result.peak_rotor_rad_s, 0)
            step.assert_not_called()

    def test_actual_rotors_drive_waypoints_across_loads(self):
        route = (Waypoint((4,-2,2)), Waypoint((-2,3,.65)))
        for mass, yaw, dt in ((0, 0, .01), (.2, .9, .02), (.5, -1.3, .04)):
            samples = []
            cfg = NavigationConfig(yaw_rad=yaw, wind_m_s=(1,-1,0), dt_s=dt,
                                   com_xy_m=(.015,-.015) if mass else (0,0))
            result = run_flight(route, safety=SafetyState(False, True, mass),
                                config=cfg, observe=samples.append)
            self.assertEqual(result.phase, FlightPhase.COMPLETED, result)
            self.assertGreater(result.max_tilt_rad, .03)
            self.assertLess(result.max_tilt_rad, cfg.max_tilt_rad)
            self.assertGreater(result.peak_rotor_rad_s, 0)
            self.assertLessEqual(result.peak_rotor_rad_s, DEFAULT.max_rotor_speed_rad_s)
            self.assertLess(math.dist(result.position_m, (-2,3,0)), .05)
            self.assertTrue(any(max(s.command_rad_s) - min(s.command_rad_s) > 1 for s in samples))
            for w in route:
                self.assertTrue(any(math.dist(s.state.position_m,w.position_m) <= w.acceptance_radius_m
                                    and math.hypot(*s.state.velocity_m_s) <= cfg.settled_speed_m_s
                                    for s in samples))
            self.assertEqual(result.events.count("hover_stable"), 1)

    def test_cancel_during_cruise(self):
        trace = []
        r = run_flight((Waypoint((40,0,1)),), cancel_at_s=9, observe=trace.append)
        self.assertEqual(r.phase, FlightPhase.CANCELLED)
        self.assertEqual(r.reached_waypoints, 0)
        self.assertGreater(r.position_m[0], 1)
        self.assertLess(abs(r.position_m[0] - next(s.state.position_m[0] for s in trace if s.time_s >= 9)), .10)
        self.assertEqual(r.position_m[2], 0)
