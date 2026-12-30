"""One JSON-subset YAML file for the simulation, with strict SI-unit validation."""
from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, fields
from pathlib import Path

DEFAULT_PATH = Path(__file__).resolve().parents[2] / "config" / "aerox.yaml"
if not DEFAULT_PATH.exists():
    DEFAULT_PATH = Path(sys.prefix) / "share" / "aerox" / "config" / "aerox.yaml"


def positive(value: float) -> bool:
    return type(value) in (int, float) and math.isfinite(value) and value > 0


def validate_inertia(inertia):
    if (len(inertia) != 3 or not all(map(positive, inertia))
            or max(inertia) * 2 > sum(inertia)):
        raise ValueError("principal inertias must be positive and obey the triangle inequality")


@dataclass(frozen=True)
class Limits:
    max_tilt_rad: float
    max_speed_m_s: float
    max_climb_m_s: float
    max_yaw_rate_rad_s: float
    max_wind_m_s: float
    max_altitude_m: float
    geofence_radius_m: float
    pad_radius_m: float

    def __post_init__(self):
        if not all(map(positive, vars(self).values())) or self.max_tilt_rad >= 1.45:
            raise ValueError("invalid safety limits")


@dataclass(frozen=True)
class AeroxConfig:
    empty_mass_kg: float
    max_payload_kg: float
    rotor_count: int
    rotor_radius_m: float
    gravity_m_s2: float
    air_density_kg_m3: float
    battery_capacity_wh: float
    reserve_fraction: float
    motor_efficiency: float
    avionics_power_w: float
    motor_time_constant_s: float
    drag_coefficient: float
    arm_length_m: float
    inertia_kg_m2: tuple[float, float, float]
    thrust_coefficient: float
    max_rotor_speed_rad_s: float
    resource_profile: str
    safety: Limits

    def validate(self) -> None:
        validate_inertia(self.inertia_kg_m2)
        if self.resource_profile not in ("LOW_RESOURCE", "STANDARD", "HIGH_PERFORMANCE"):
            raise ValueError("unknown resource profile")
        for item in fields(self):
            if item.name in ("safety", "resource_profile", "inertia_kg_m2"):
                continue
            if not positive(getattr(self, item.name)):
                raise ValueError(f"{item.name} must be positive and finite")
        if type(self.rotor_count) is not int or self.rotor_count != 4:
            raise ValueError("MVP requires four rotors")
        if self.reserve_fraction >= 1 or self.motor_efficiency > 1:
            raise ValueError("invalid reserve or motor efficiency")
        if self.arm_length_m * math.sqrt(2) <= 2 * self.rotor_radius_m:
            raise ValueError("overlapping rotor disks")
        thrust = self.rotor_count * self.thrust_coefficient * self.max_rotor_speed_rad_s**2
        if thrust < 2 * (self.empty_mass_kg + self.max_payload_kg) * self.gravity_m_s2:
            raise ValueError("insufficient thrust margin at configured maximum payload")


def load_config(path: str | Path = DEFAULT_PATH) -> AeroxConfig:
    path = Path(path)
    if path.name == "aerox.json" and not path.exists():
        path = path.with_suffix(".yaml")  # pre-0.2 project path
    raw = json.loads(path.read_text(encoding="utf-8"))
    try:
        if raw["schema_version"] != "0.1":
            raise ValueError("unsupported configuration version")
        aircraft = raw["aircraft"]
        aircraft["inertia_kg_m2"] = tuple(aircraft["inertia_kg_m2"])
        config = AeroxConfig(**aircraft, **raw["environment"], **raw["energy"],
                             resource_profile=raw["resource_profile"], safety=Limits(**raw["safety"]))
        config.validate()
    except (KeyError, TypeError) as exc:
        raise ValueError(f"malformed configuration: {exc}") from exc
    return config


DEFAULT = load_config()
