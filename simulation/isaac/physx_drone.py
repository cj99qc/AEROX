"""Experimental single-body PhysX interface for an AEROX X quadrotor.

The controller supplies four rotor speeds in FL, FR, RR, RL order. Isaac
PhysX integrates the resulting forces and moments on a dynamic rigid body.
"""
from __future__ import annotations
import math
import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdPhysics

from aerox_core.models.config import DEFAULT


class PhysXDrone:
    """Apply AEROX rotor thrusts and report a prim's ground-truth state."""
    def __init__(self, prim, *, payload_kg=0.0):
        if not 0 <= payload_kg <= DEFAULT.max_payload_kg:
            raise ValueError("payload outside AEROX acceptance limits")
        self.prim = prim
        self.payload_kg = float(payload_kg)
        self.mass_kg = DEFAULT.empty_mass_kg + payload_kg
        self.mass_api = UsdPhysics.MassAPI.Apply(prim)
        self.mass_api.CreateMassAttr(self.mass_kg)
        self.mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(*DEFAULT.inertia_kg_m2))
        self.mass_api.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
        self.body = UsdPhysics.RigidBodyAPI.Apply(prim)
        self.body.CreateRigidBodyEnabledAttr(True)
        PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(False)
        self.speed = np.zeros(4, dtype=np.float64)
        arm = DEFAULT.arm_length_m / math.sqrt(2)
        self.positions = np.asarray(((arm, arm, 0), (arm, -arm, 0),
                                     (-arm, -arm, 0), (-arm, arm, 0)))

    def set_rotors(self, view, commands_rad_s, dt_s, params, state, wind):
        """Apply motor-lagged upward forces and X-frame reaction moments."""
        commands = np.asarray(commands_rad_s, dtype=np.float64)
        if commands.shape != (4,) or not np.isfinite(commands).all() or (commands < 0).any():
            raise ValueError("four finite nonnegative rotor speeds required")
        if not math.isfinite(dt_s) or not 0 < dt_s <= .1:
            raise ValueError("dt must be in (0, 0.1]")
        alpha = -math.expm1(-dt_s / params.motor_time_constant_s)
        self.speed += alpha * (np.minimum(commands, DEFAULT.max_rotor_speed_rad_s) - self.speed)
        thrust = params.thrust_coefficient * self.speed**2
        torque = np.zeros(3)
        torque[0] = np.sum(self.positions[:, 1] * thrust)
        torque[1] = -np.sum(self.positions[:, 0] * thrust)
        torque[2] = params.yaw_moment_coefficient * (self.speed[0]**2-self.speed[1]**2+self.speed[2]**2-self.speed[3]**2)
        from aerox_core.geometry import quaternion_from_yaw_pitch_roll, rotate_vector
        torque -= np.array(params.angular_damping_nms) * state.angular_rate_rad_s
        q = quaternion_from_yaw_pitch_roll(*reversed(state.attitude_rad))
        air = np.array(state.velocity_m_s) - wind
        force = np.array(rotate_vector(q, (0.,0.,float(thrust.sum()))))
        force -= params.drag_coefficient * air * abs(air)
        view.apply_forces_and_torques_at_pos(
            forces=force.astype(np.float32)[None,:],
            torques=np.array([rotate_vector(q, torque.tolist())], dtype=np.float32),
            is_global=True)


class FlightPlant:
    """PhysX collision proxy under the visual airframe, with a 50 Hz controller."""
    def __init__(self, payload):
        from isaacsim.core.api import World
        from isaacsim.core.prims import RigidPrim
        from pxr import UsdGeom
        self.world = World(stage_units_in_meters=1., physics_dt=.02, rendering_dt=.02,
                           device="cpu", backend="numpy")
        stage = self.world.stage
        for path, size, height in [("/FloorProxy", (46.,46.,.1), -.05),
                                   ("/BodyProxy", (.22,.16,.16), .08)]:
            shape = UsdGeom.Cube.Define(stage, path)
            shape.CreateSizeAttr(1.)
            shape.AddTranslateOp().Set(Gf.Vec3d(0,0,height))
            shape.AddScaleOp().Set(Gf.Vec3f(*size))
            shape.MakeInvisible()
            UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
        self.motor = PhysXDrone(shape.GetPrim(), payload_kg=payload)
        api = PhysxSchema.PhysxRigidBodyAPI.Apply(shape.GetPrim())
        api.CreateAngularDampingAttr(0.)
        api.CreateLinearDampingAttr(0.)
        self.view = self.world.scene.add(RigidPrim("/BodyProxy"))
        self.world.get_physics_context().set_gravity(-9.80665)
        self.world.reset()
        self.mass = None

    def __call__(self, state, params, commands, dt, *, wind_m_s):
        from aerox_core.geometry import quaternion_to_yaw_pitch_roll, rotate_vector
        from aerox_core.models.physics import QuadrotorState
        if dt != .02:
            raise ValueError("PhysX requires a 20 ms tick")
        if self.mass != params.mass_kg:
            self.view.set_masses(np.array([params.mass_kg], dtype=np.float32))
            self.view.set_inertias(np.diag(params.inertia_kg_m2).astype(np.float32).reshape(1,9))
            self.mass = params.mass_kg
        self.motor.speed[:] = state.rotor_speed_rad_s
        self.motor.set_rotors(self.view, commands, dt, params, state, wind_m_s)
        self.world.step(render=False)
        positions, orientations = self.view.get_world_poses()
        x,y,z = positions[0].tolist()
        q = orientations[0].tolist()
        angles = quaternion_to_yaw_pitch_roll(q)
        rates = rotate_vector((-q[0], *q[1:]), self.view.get_angular_velocities()[0].tolist())
        if z < .05:
            raise RuntimeError("airframe penetrated floor")
        return QuadrotorState((x,y,max(0.,z-.08)), tuple(self.view.get_linear_velocities()[0].tolist()),
                              tuple(self.motor.speed.tolist()), tuple(reversed(angles)), rates)
