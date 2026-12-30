"""Conventional cascaded controller for the AEROX simulation plant only."""
from __future__ import annotations

from dataclasses import dataclass
import math

from aerox_core.models.config import DEFAULT, positive
from aerox_core.models.physics import QuadrotorParameters, QuadrotorState

Vector = tuple[float, float, float]


@dataclass(frozen=True)
class NavigationConfig:
    dt_s: float = 0.02
    max_duration_s: float = 120.0
    max_speed_m_s: float = DEFAULT.safety.max_speed_m_s
    response_time_s: float = 0.65
    max_acceleration_m_s2: float = 2.0
    position_gain: float = 0.72
    hover_height_m: float = 1.0
    landing_speed_m_s: float = 0.35
    settled_speed_m_s: float = 0.12
    mass_kg: float = DEFAULT.empty_mass_kg  # before loading
    attitude_gain: float = 64.0
    rate_gain: float = 12.0
    max_tilt_rad: float = DEFAULT.safety.max_tilt_rad
    hover_s: float = 1.0
    com_xy_m: tuple[float, float] = (0.0, 0.0)
    wind_m_s: Vector = (0.0, 0.0, 0.0)
    yaw_rad: float = 0.0

    def __post_init__(self):
        if not all(positive(x) for k, x in vars(self).items()
                   if k not in ("wind_m_s", "com_xy_m", "yaw_rad")):
            raise ValueError("finite positive navigation limits required")
        if len(self.com_xy_m) != 2 or len(self.wind_m_s) != 3 or not all(
                math.isfinite(x) for x in (*self.wind_m_s, *self.com_xy_m, self.yaw_rad)):
            raise ValueError("invalid wind, CoM offset or heading")
        if max(map(abs, self.com_xy_m)) > 0.015:
            raise ValueError("CoM offset outside modelled range")
        if (self.dt_s > 0.05 or self.max_tilt_rad > DEFAULT.safety.max_tilt_rad
                or self.hover_height_m > DEFAULT.safety.max_altitude_m):
            raise ValueError("navigation configuration outside modelled envelope")

    def aircraft(self, payload_kg: float) -> QuadrotorParameters:
        # Diagonal approximation to added mass 8 cm below the nominal origin.
        ix, iy, iz = DEFAULT.inertia_kg_m2
        delta = payload_kg * 0.08**2
        return QuadrotorParameters(
            self.mass_kg + payload_kg, DEFAULT.gravity_m_s2, DEFAULT.drag_coefficient,
            DEFAULT.motor_time_constant_s, DEFAULT.thrust_coefficient,
            inertia_kg_m2=(ix + delta, iy + delta, iz), com_xy_m=self.com_xy_m)


def limit_xy(x: float, y: float, maximum: float) -> tuple[float, float]:
    scale = maximum / max(maximum, math.hypot(x, y))
    return x * scale, y * scale


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(value, limit))


def mix(params: QuadrotorParameters, thrust: float, torque: Vector) -> tuple[float, ...]:
    """Invert the FL, FR, RR, RL X mixer including the loaded CoM offset."""
    if thrust < 0 or not all(math.isfinite(x) for x in (thrust, *torque)):
        raise ValueError("invalid requested wrench")
    arm = params.arm_length_m / math.sqrt(2)
    cx, cy = params.com_xy_m
    roll = (torque[0] + cy * thrust) / (4 * arm)
    pitch = (torque[1] - cx * thrust) / (4 * arm)
    yaw = (torque[2] * params.thrust_coefficient / (4 * params.yaw_moment_coefficient)
           if params.yaw_moment_coefficient else 0.0)
    base = thrust / 4
    commands = (base + roll - pitch + yaw, base - roll - pitch - yaw,
                base - roll + pitch + yaw, base + roll + pitch - yaw)
    return tuple(min(params.max_rotor_speed_rad_s, math.sqrt(max(0, f) / params.thrust_coefficient))
                 for f in commands)


def velocity_reference(position: Vector, target: Vector, cfg: NavigationConfig, landing: bool) -> Vector:
    x, y, z = (cfg.position_gain * (t - p) for p, t in zip(position, target))
    x, y = limit_xy(x, y, min(cfg.max_speed_m_s, DEFAULT.safety.max_speed_m_s))
    vz = min(cfg.max_speed_m_s, DEFAULT.safety.max_climb_m_s)
    return x, y, clamp(z, min(cfg.landing_speed_m_s, vz) if landing else vz)


def control(state: QuadrotorState, params: QuadrotorParameters, cfg: NavigationConfig,
            reference: Vector, wind_estimate: Vector = (0.0, 0.0, 0.0)) -> tuple[float, ...]:
    """Velocity proportional feedback, drag feedforward, attitude PD and thrust allocation."""
    if not all(math.isfinite(x) for x in (*reference, *wind_estimate)):
        raise ValueError("non-finite command or wind estimate")
    vx, vy = limit_xy(*reference[:2], min(cfg.max_speed_m_s, DEFAULT.safety.max_speed_m_s))
    vz = clamp(reference[2], DEFAULT.safety.max_climb_m_s)
    acc = []
    for ref, v, w in zip((vx, vy, vz), state.velocity_m_s, wind_estimate):
        drag = params.drag_coefficient * (v - w) * abs(v - w) / params.mass_kg
        acc.append(clamp((ref - v) / cfg.response_time_s + drag, cfg.max_acceleration_m_s2))
    up = max(0.1, params.gravity_m_s2 + acc[2])
    ax, ay = limit_xy(*acc[:2], min(cfg.max_acceleration_m_s2, up * math.tan(cfg.max_tilt_rad)))
    roll, pitch, yaw = state.attitude_rad
    forward = math.cos(yaw) * ax + math.sin(yaw) * ay
    left = -math.sin(yaw) * ax + math.cos(yaw) * ay
    targets = (math.atan2(-left, math.hypot(up, forward)), math.atan2(forward, up), cfg.yaw_rad)
    angle_error = tuple(math.remainder(t - a, math.tau) for t, a in zip(targets, state.attitude_rad))
    p, q, r = state.angular_rate_rad_s
    ix, iy, iz = params.inertia_kg_m2
    torque = (ix * (cfg.attitude_gain * angle_error[0] - cfg.rate_gain * p),
              iy * (cfg.attitude_gain * angle_error[1] - cfg.rate_gain * q),
              iz * (4 * clamp(2 * angle_error[2], DEFAULT.safety.max_yaw_rate_rad_s) - 4 * r))
    return mix(params, params.mass_kg * up / max(0.7, math.cos(roll) * math.cos(pitch)), torque)
