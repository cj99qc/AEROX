"""Bounded six degree of freedom quadrotor rigid-body model (ENU, radians).

Rotor order is front-left, front-right, rear-right, rear-left.  The model uses
first-order motor lag, rigid symmetric arms, quadratic ENU air-relative drag, and
small-step semi-implicit Euler integration. It omits blade flapping, ground
effect, inflow, battery voltage, and rotor gyroscopic coupling; use a
validated simulator for vehicle performance or safety claims.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from .config import DEFAULT, validate_inertia


@dataclass(frozen=True)
class QuadrotorParameters:
    mass_kg: float
    gravity_m_s2: float = 9.80665
    drag_coefficient: float = 0.15
    motor_time_constant_s: float = 0.08
    thrust_coefficient: float = 1.0e-5
    arm_length_m: float = DEFAULT.arm_length_m
    yaw_moment_coefficient: float = 1.5e-7
    inertia_kg_m2: tuple[float, float, float] = (0.015, 0.015, 0.025)
    angular_damping_nms: tuple[float, float, float] = (0.035, 0.035, 0.025)

    com_xy_m: tuple[float, float] = (0.0, 0.0)
    max_rotor_speed_rad_s: float = DEFAULT.max_rotor_speed_rad_s

    def __post_init__(self) -> None:
        validate_inertia(self.inertia_kg_m2)
        if len(self.com_xy_m) != 2 or len(self.angular_damping_nms) != 3:
            raise ValueError("expected two CoM offsets and three damping coefficients")
        positive = (self.mass_kg, self.gravity_m_s2, self.motor_time_constant_s,
                    self.thrust_coefficient, self.arm_length_m, self.max_rotor_speed_rad_s)
        nonnegative = (self.drag_coefficient, self.yaw_moment_coefficient, *self.angular_damping_nms)
        _finite(positive + nonnegative + self.com_xy_m, "aircraft parameters")
        if min(positive) <= 0 or min(nonnegative) < 0 or math.hypot(*self.com_xy_m) >= self.arm_length_m:
            raise ValueError("invalid aircraft parameters or centre of mass")


@dataclass(frozen=True)
class QuadrotorState:
    position_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    velocity_m_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotor_speed_rad_s: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    attitude_rad: tuple[float, float, float] = (0.0, 0.0, 0.0)  # roll, pitch, yaw
    angular_rate_rad_s: tuple[float, float, float] = (0.0, 0.0, 0.0)  # body p,q,r


def validate_payload(payload_mass_kg: float, max_payload_kg: float = DEFAULT.max_payload_kg) -> bool:
    if not math.isfinite(payload_mass_kg) or payload_mass_kg < 0: raise ValueError("payload mass must be non-negative")
    if not math.isfinite(max_payload_kg) or max_payload_kg <= 0: raise ValueError("max payload must be positive")
    return payload_mass_kg <= max_payload_kg


def hover_rotor_speed(params: QuadrotorParameters) -> float:
    return math.sqrt(params.mass_kg * params.gravity_m_s2 / (4 * params.thrust_coefficient))


def _finite(values: tuple[float, ...], name: str) -> None:
    if not all(math.isfinite(v) for v in values): raise ValueError(f"{name} must contain finite values")


def step_quadrotor(state: QuadrotorState, params: QuadrotorParameters, commanded_rotor_speed: tuple[float, float, float, float], dt_s: float, *,
                   wind_m_s: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> QuadrotorState:
    """Advance rotor/rigid-body state; rotor order FL, FR, RR, RL; ENU world."""
    if not math.isfinite(dt_s) or dt_s <= 0 or dt_s > 0.10:
        raise ValueError("dt_s must be in (0, 0.10] for bounded integration error")
    if len(commanded_rotor_speed) != 4 or any(v < 0 or not math.isfinite(v) for v in commanded_rotor_speed):
        raise ValueError("four finite non-negative rotor speed commands are required")
    if tuple(map(len, (state.position_m, state.velocity_m_s, state.rotor_speed_rad_s,
                       state.attitude_rad, state.angular_rate_rad_s, wind_m_s))) != (3, 3, 4, 3, 3, 3):
        raise ValueError("invalid state or wind dimensions")
    _finite(wind_m_s, "wind")
    _finite(state.position_m + state.velocity_m_s + state.rotor_speed_rad_s + state.attitude_rad + state.angular_rate_rad_s, "state")
    if abs(state.attitude_rad[0]) >= 1.45 or abs(state.attitude_rad[1]) >= 1.45:
        raise ValueError("Euler model state exceeded its 1.45 rad bounded attitude envelope")
    alpha = -math.expm1(-dt_s / params.motor_time_constant_s)
    speeds = tuple(old + alpha * (min(cmd, params.max_rotor_speed_rad_s) - old)
                   for old, cmd in zip(state.rotor_speed_rad_s, commanded_rotor_speed))
    thrusts = tuple(params.thrust_coefficient * s * s for s in speeds)
    total = sum(thrusts)
    # X configuration, rotor locations (+x,+y), (+x,-y), (-x,-y), (-x,+y).
    l = params.arm_length_m / math.sqrt(2.0)
    # FLU body, r cross (0,0,T) = (y*T,-x*T,0), relative to loaded CoM.
    cx, cy = params.com_xy_m
    roll_torque = l * (thrusts[0] + thrusts[3] - thrusts[1] - thrusts[2]) - cy * total
    pitch_torque = l * (thrusts[2] + thrusts[3] - thrusts[0] - thrusts[1]) + cx * total
    # FL/RR spin clockwise viewed from above and exert positive reaction yaw.
    yaw_torque = params.yaw_moment_coefficient * (speeds[0]**2 - speeds[1]**2 + speeds[2]**2 - speeds[3]**2)
    roll, pitch, yaw = state.attitude_rad
    p, q, r = state.angular_rate_rad_s
    ix, iy, iz = params.inertia_kg_m2
    dx, dy, dz = params.angular_damping_nms
    rates = ((roll_torque + (iy - iz) * q * r - dx * p) / ix,
             (pitch_torque + (iz - ix) * p * r - dy * q) / iy,
             (yaw_torque + (ix - iy) * p * q - dz * r) / iz)
    p, q, r = (w + a * dt_s for w, a in zip((p, q, r), rates))
    # Body rates to ZYX Euler derivatives, evaluated at the previous attitude.
    yaw_rate = (q * math.sin(roll) + r * math.cos(roll)) / math.cos(pitch)
    pitch_rate = q * math.cos(roll) - r * math.sin(roll)
    roll += (p + yaw_rate * math.sin(pitch)) * dt_s
    pitch += pitch_rate * dt_s
    yaw = (yaw + yaw_rate * dt_s + math.pi) % (2 * math.pi) - math.pi
    if max(abs(roll), abs(pitch)) >= 1.45:
        raise ValueError("attitude envelope exceeded")
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    # Body +Z thrust rotated into ENU world.
    ax = total / params.mass_kg * (cy * sp * cr + sy * sr)
    ay = total / params.mass_kg * (sy * sp * cr - cy * sr)
    az = total / params.mass_kg * cp * cr - params.gravity_m_s2
    air = tuple(v - w for v, w in zip(state.velocity_m_s, wind_m_s))
    velocity = tuple(v + (a - params.drag_coefficient * u * abs(u) / params.mass_kg) * dt_s
                     for v, a, u in zip(state.velocity_m_s, (ax, ay, az), air))
    position = tuple(state.position_m[i] + velocity[i] * dt_s for i in range(3))
    return QuadrotorState(position, velocity, speeds, (roll, pitch, yaw), (p, q, r))
