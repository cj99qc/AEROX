"""Seeded synthetic missions with jointly disjoint route, weather, payload and scenario groups."""

from __future__ import annotations

from dataclasses import dataclass
from itertools import product
import math
import random

from aerox_core.models.energy import EnergyBudget, EnergyModel, Segment, battery_current_a


@dataclass(frozen=True)
class Mission:
    """Only values observable to the simulated planner at prediction time."""

    payload_kg: float
    distance_m: float
    heading_rad: float = 0.0
    wind_east_m_s: float = 0.0
    wind_north_m_s: float = 2.0
    wind_up_m_s: float = 0.0
    temperature_c: float = 20.0
    health: float = 0.95
    cruise_speed_m_s: float = 8.0
    altitude_m: float = 15.0
    handling_time_s: float = 45.0
    waiting_time_s: float = 0.0
    repositioning_distance_m: float = 0.0
    return_payload_kg: float = 0.0

    def nominal_plan(self, model: EnergyModel) -> EnergyBudget:
        """Compare consumption only. Never use this research plan for dispatch."""
        return model.budget(
            self.payload_kg, self.distance_m, heading_rad=self.heading_rad,
            wind_enu_m_s=(self.wind_east_m_s, self.wind_north_m_s, self.wind_up_m_s),
            temperature_c=self.temperature_c, health=self.health,
            cruise_speed_m_s=self.cruise_speed_m_s, altitude_m=self.altitude_m,
            handling_time_s=self.handling_time_s, waiting_time_s=self.waiting_time_s,
            repositioning_distance_m=self.repositioning_distance_m,
            return_payload_kg=self.return_payload_kg, diversion_distance_m=0, uncertainty_fraction=0,
        )


@dataclass(frozen=True)
class Sample:
    seed: int
    split: str
    route: str
    weather: str
    scenario: str
    mission: Mission
    physics_wh: float
    simulated_wh: float

    @property
    def groups(self) -> dict[str, str]:
        return {"route": self.route, "weather": self.weather,
                "payload_kg": str(self.mission.payload_kg), "scenario": self.scenario}


# Each tuple holds routes (one-way metres, degrees CCW from east), weather
# (forecast ENU m/s and °C), outbound fractions of the configured payload limit,
# and scenarios (ground seconds, hover seconds, reposition metres, return fraction).
DESIGN = {
    "train": (
        ((300, 0), (600, 45), (1000, 130), (1450, 220), (1800, 310)),
        (("calm", 0, 0, 0, 25), ("westerly", 3, 0, 0, 20),
         ("warm_cross", -2, 3, 0.2, 31), ("cool_breeze", 1, -4, -0.2, 8)),
        (0, 0.3, 0.6, 1.0),
        (("quick", 20, 0, 0, 0), ("queue", 60, 30, 0, 0),
         ("pickup", 90, 0, 140, 0.7), ("transfer", 40, 12, 250, 0.2)),
    ),
    "calibration": (
        ((450, 60), (850, 180), (1600, 255)),
        (("light", -1, 1, 0, 26), ("variable", 2, 3, -0.1, 15), ("chilly", -4, -2, 0.1, 5)),
        (0.1, 0.5, 0.8),
        (("short_stop", 30, 5, 0, 0), ("collect", 80, 10, 100, 0.5),
         ("wait_pad", 50, 25, 210, 0)),
    ),
    "test": (
        ((550, 30), (1200, 120), (2000, 275)),
        (("mild_cross", 0, 2, 0, 22), ("quartering", -3, 2, 0.1, 12),
         ("cold_windy", 5, -4, -0.4, -6)),
        (0.2, 0.7, 0.9),
        (("routine", 45, 0, 0, 0), ("return_box", 70, 15, 80, 0.6),
         ("delayed", 100, 40, 200, 0)),
    ),
}


def _reference_wh(model: EnergyModel, mission: Mission, schedule: tuple[Segment, ...],
                  rng: random.Random) -> float:
    """Synthetic reference integrator. Share kinematics, never the predicted watts.

    Include perturbed airframe parameters, gusts, forward inflow, pack heating
    and voltage drift that the constant-velocity analytical predictor omits.
    """
    area = model.rotor_count * math.pi * model.rotor_radius_m**2
    rho = model.air_density_kg_m3 * 288.15 / (273.15 + mission.temperature_c)
    drag_factor = 0.5 * rho * model.drag_area_m2 * rng.uniform(0.9, 1.15)
    efficiency = model.motor_efficiency * model.esc_efficiency * rng.uniform(0.94, 1.0)
    temperature = mission.temperature_c
    energy = 0.0
    for segment in schedule:
        count = math.ceil(segment.duration_s / 5.0)
        dt = segment.duration_s / count
        vx, vy, vz = segment.velocity_enu_m_s
        weight = segment.total_mass_kg * model.gravity_m_s2
        for _ in range(count):
            load = model.avionics_power_w
            if segment.mode != "disarmed":
                ux = vx - mission.wind_east_m_s - rng.gauss(0, 0.6)
                uy = vy - mission.wind_north_m_s - rng.gauss(0, 0.6)
                uz = vz - mission.wind_up_m_s - rng.gauss(0, 0.15)
                horizontal_sq = ux * ux + uy * uy
                thrust = math.hypot(weight, drag_factor * horizontal_sq)
                vi = math.sqrt(thrust / (2 * rho * area))
                ratio = horizontal_sq / (2 * vi * vi)
                inflow = vi / math.sqrt(math.hypot(1, ratio) + ratio)
                induced = 1.15 * thrust * inflow
                profile = model.profile_power_w * (1 + 3 * horizontal_sq / 110**2)
                drag = drag_factor * (horizontal_sq + uz * uz)**1.5
                load += (induced + profile + drag + weight * max(0, uz)) / efficiency
            cold = max(0, 25 - temperature)
            resistance = model.internal_resistance_ohm * (2 - mission.health) * (1 + 0.025 * cold)
            fraction_used = energy / (model.battery_capacity_wh * mission.health)
            voltage = model.open_circuit_voltage_v * (1.04 - 0.12 * fraction_used)
            current = battery_current_a(load, voltage, resistance)
            energy += voltage * current * dt / 3600
            # Lumped thermal capacity 450 J/K and heat transfer 1.5 W/K.
            temperature += (current**2 * resistance - 1.5 * (temperature - mission.temperature_c)) * dt / 450
    return energy


def generate_dataset(seed: int, model: EnergyModel = EnergyModel()) -> tuple[Sample, ...]:
    """Full factorial per split. Each seed repeats all cells with new disturbances."""
    if type(seed) is not int or seed < 0:
        raise ValueError("expected a non-negative integer seed")
    if model.max_payload_kg == 0:
        raise ValueError("grouped payload experiments need a positive payload limit")
    rng = random.Random(seed)
    rows = []
    for split, factors in DESIGN.items():
        for route, weather, fraction, scenario in product(*factors):
            distance, degrees = route
            name, east, north, up, ambient = weather
            task, handling, wait, reposition, returning = scenario
            mission = Mission(
                payload_kg=fraction * model.max_payload_kg, distance_m=distance,
                heading_rad=math.radians(degrees), wind_east_m_s=east, wind_north_m_s=north,
                wind_up_m_s=up, temperature_c=ambient, health=rng.uniform(0.85, 1),
                cruise_speed_m_s=rng.uniform(7, 9), altitude_m=rng.uniform(10, 20),
                handling_time_s=handling, waiting_time_s=wait, repositioning_distance_m=reposition,
                return_payload_kg=returning * model.max_payload_kg,
            )
            plan = mission.nominal_plan(model)
            target = _reference_wh(model, mission, plan.segments, rng)
            rows.append(Sample(seed, split, f"{distance}m_{degrees}deg", name, task,
                               mission, plan.total_wh, target))
    return tuple(rows)


def check_groups(rows: tuple[Sample, ...]) -> None:
    """Reject leakage of any group across training, calibration or test."""
    owners: dict[tuple[str, str], str] = {}
    if {row.split for row in rows} != set(DESIGN):
        raise ValueError("expected train, calibration and test splits")
    for row in rows:
        for axis, group in row.groups.items():
            if owners.setdefault((axis, group), row.split) != row.split:
                raise ValueError(f"{axis} group {group} leaks between splits")
