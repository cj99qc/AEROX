"""Deterministic, simulation-only aircraft energy estimates. Defaults are DESIGN ASSUMPTIONS."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math

from .config import AeroxConfig

Vector = tuple[float, float, float]
ZERO: Vector = (0.0, 0.0, 0.0)


def _finite(**values: float) -> None:
    for name, value in values.items():
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"{name} must be a finite number")


def _vector(value: Vector) -> None:
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError("expected an ENU vector with three components")
    _finite(east=value[0], north=value[1], up=value[2])


def battery_current_a(load_w: float, voltage_v: float, resistance_ohm: float) -> float:
    """Stable low-current root of P = I(V_oc - I R), also valid at R = 0."""
    _finite(load_w=load_w, voltage_v=voltage_v, resistance_ohm=resistance_ohm)
    if load_w < 0 or voltage_v <= 0 or resistance_ohm < 0:
        raise ValueError("invalid battery load, voltage or resistance")
    discriminant = voltage_v * voltage_v - 4 * resistance_ohm * load_w
    if not math.isfinite(discriminant) or discriminant < 0:
        raise ValueError("battery cannot supply demanded power at modeled voltage and resistance")
    return 2 * load_w / (voltage_v + math.sqrt(discriminant))


@dataclass(frozen=True)
class EnergyEstimate:
    total_wh: float
    reserve_wh: float
    feasible: bool
    induced_power_w: float
    explanation: str


@dataclass(frozen=True)
class PowerDraw:
    """Mechanical components, DC bus load and pack operating point."""

    induced_w: float
    profile_w: float
    drag_w: float
    vertical_w: float
    load_w: float
    terminal_voltage_v: float
    current_a: float
    loss_w: float

    @property
    def battery_w(self) -> float:
        return self.load_w + self.loss_w


@dataclass(frozen=True)
class Segment:
    phase: str
    mode: str
    duration_s: float
    total_mass_kg: float
    velocity_enu_m_s: Vector
    power: PowerDraw

    @property
    def energy_wh(self) -> float:
        return self.power.battery_w * self.duration_s / 3600.0


@dataclass(frozen=True)
class EnergyBudget:
    """Round trip ledger. Diversion, uncertainty and reserve are held separately."""

    segments: tuple[Segment, ...]
    uncertainty_wh: float
    reserve_wh: float
    available_wh: float

    def _phase_wh(self, phase: str) -> float:
        return math.fsum(s.energy_wh for s in self.segments if s.phase == phase)

    @property
    def outbound_wh(self) -> float:
        return self._phase_wh("outbound")

    @property
    def handling_wh(self) -> float:
        return self._phase_wh("handling")

    @property
    def return_wh(self) -> float:
        return self._phase_wh("return")

    @property
    def waiting_wh(self) -> float:
        return self._phase_wh("waiting")

    @property
    def repositioning_wh(self) -> float:
        return self._phase_wh("repositioning")

    @property
    def diversion_wh(self) -> float:
        return self._phase_wh("diversion")

    @property
    def total_wh(self) -> float:
        """Expected pack depletion on the nominal mission, including all I²R losses."""
        return math.fsum(s.energy_wh for s in self.segments if s.phase != "diversion")

    @property
    def required_wh(self) -> float:
        return self.total_wh + self.diversion_wh + self.uncertainty_wh + self.reserve_wh

    @property
    def margin_wh(self) -> float:
        return self.available_wh - self.required_wh

    @property
    def feasible(self) -> bool:
        return self.margin_wh >= 0

    @property
    def explanation(self) -> str:
        verdict = "within" if self.feasible else "exceeds"
        return (f"{verdict} battery budget including diversion, uncertainty and reserve "
                f"({self.required_wh:.3f} Wh required, {self.available_wh:.3f} Wh available)")


@dataclass(frozen=True)
class EnergyModel:
    # Keep the original seven positional constructor arguments in this order.
    battery_capacity_wh: float = 120.0
    reserve_fraction: float = 0.20
    air_density_kg_m3: float = 1.225
    rotor_radius_m: float = 0.127
    rotor_count: int = 4
    motor_efficiency: float = 0.85
    avionics_power_w: float = 18.0
    empty_mass_kg: float = 1.796
    max_payload_kg: float = 0.50
    gravity_m_s2: float = 9.80665
    esc_efficiency: float = 0.96
    profile_power_w: float = 30.0
    drag_area_m2: float = 0.08
    open_circuit_voltage_v: float = 22.2
    internal_resistance_ohm: float = 0.05
    climb_speed_m_s: float = 2.0
    descent_speed_m_s: float = 1.0

    def __post_init__(self) -> None:
        _finite(**vars(self))
        if type(self.rotor_count) is not int or self.rotor_count != 4:
            raise ValueError("a four-rotor aircraft is required")
        if min(self.battery_capacity_wh, self.air_density_kg_m3, self.rotor_radius_m,
               self.empty_mass_kg, self.gravity_m_s2, self.open_circuit_voltage_v,
               self.climb_speed_m_s, self.descent_speed_m_s) <= 0:
            raise ValueError("physical scales must be positive")
        if min(self.max_payload_kg, self.avionics_power_w, self.profile_power_w,
               self.drag_area_m2, self.internal_resistance_ohm) < 0:
            raise ValueError("payload limit, power, drag area and resistance cannot be negative")
        if not 0 < self.motor_efficiency <= 1 or not 0 < self.esc_efficiency <= 1:
            raise ValueError("efficiencies must be in (0, 1]")
        if not 0 <= self.reserve_fraction < 1:
            raise ValueError("reserve_fraction must be in [0, 1)")

    @classmethod
    def from_config(cls, config: AeroxConfig) -> EnergyModel:
        """Use the same aircraft, payload limit and energy parameters as the core."""
        config.validate()
        return cls(
            battery_capacity_wh=config.battery_capacity_wh,
            reserve_fraction=config.reserve_fraction,
            air_density_kg_m3=config.air_density_kg_m3,
            rotor_radius_m=config.rotor_radius_m,
            rotor_count=config.rotor_count,
            motor_efficiency=config.motor_efficiency,
            avionics_power_w=config.avionics_power_w,
            empty_mass_kg=config.empty_mass_kg,
            max_payload_kg=config.max_payload_kg,
            gravity_m_s2=config.gravity_m_s2,
        )

    def induced_power_w(self, total_mass_kg: float) -> float:
        _finite(total_mass_kg=total_mass_kg)
        if total_mass_kg <= 0:
            raise ValueError("total mass must be positive")
        area = self.rotor_count * math.pi * self.rotor_radius_m ** 2
        return (total_mass_kg * self.gravity_m_s2) ** 1.5 / math.sqrt(
            2 * self.air_density_kg_m3 * area
        )

    def power(
        self, total_mass_kg: float, velocity_enu_m_s: Vector = ZERO,
        wind_enu_m_s: Vector = ZERO, *, temperature_c: float = 25.0,
        health: float = 1.0, airborne: bool = True,
    ) -> PowerDraw:
        """Constant-velocity operating point. Wind points toward its ENU destination."""
        _vector(velocity_enu_m_s)
        _vector(wind_enu_m_s)
        _finite(temperature_c=temperature_c, health=health)
        if temperature_c <= -273.15 or not 0 <= health <= 1:
            raise ValueError("invalid temperature or battery health")
        if type(airborne) is not bool or (not airborne and any(velocity_enu_m_s)):
            raise ValueError("disarmed handling requires zero velocity")
        hover = self.induced_power_w(total_mass_kg)
        induced = profile = drag = vertical = 0.0
        if airborne:
            induced = hover
            profile = self.profile_power_w
            airspeed = math.dist(velocity_enu_m_s, wind_enu_m_s)
            drag = 0.5 * self.air_density_kg_m3 * self.drag_area_m2 * airspeed ** 3
            # No regenerative credit during descent.
            vertical = total_mass_kg * self.gravity_m_s2 * max(
                0.0, velocity_enu_m_s[2] - wind_enu_m_s[2]
            )
        shaft = induced + profile + drag + vertical
        load = shaft / (self.motor_efficiency * self.esc_efficiency) + self.avionics_power_w
        cold = max(0.0, 25.0 - temperature_c)
        resistance = self.internal_resistance_ohm * (2 - health) * (1 + 0.02 * cold)
        voltage = self.open_circuit_voltage_v
        current = battery_current_a(load, voltage, resistance)
        return PowerDraw(induced, profile, drag, vertical, load, voltage - current * resistance,
                         current, current * current * resistance)

    def budget(
        self, payload_kg: float, distance_m: float, *, return_payload_kg: float = 0.0,
        soc: float = 1.0, health: float = 1.0, temperature_c: float = 25.0,
        wind_enu_m_s: Vector = ZERO, heading_rad: float = 0.0,
        cruise_speed_m_s: float = 8.0, altitude_m: float = 15.0,
        handling_time_s: float = 45.0, waiting_time_s: float = 0.0,
        repositioning_distance_m: float = 0.0, diversion_distance_m: float = 250.0,
        uncertainty_fraction: float = 0.10,
    ) -> EnergyBudget:
        """Evaluate before scoring. Reject ValueError and infeasible budgets.

        Distance is one way. Heading is counterclockwise from east. Waiting is
        loaded hover, handling is disarmed. Repositioning and the contingency
        diversion include separate climbs and landings when requested.
        """
        _vector(wind_enu_m_s)
        _finite(payload_kg=payload_kg, return_payload_kg=return_payload_kg, soc=soc,
                distance_m=distance_m, heading_rad=heading_rad, cruise_speed_m_s=cruise_speed_m_s,
                altitude_m=altitude_m, handling_time_s=handling_time_s, waiting_time_s=waiting_time_s,
                repositioning_distance_m=repositioning_distance_m,
                diversion_distance_m=diversion_distance_m, uncertainty_fraction=uncertainty_fraction)
        if not 0 <= payload_kg <= self.max_payload_kg or not 0 <= return_payload_kg <= self.max_payload_kg:
            raise ValueError("outbound or return payload outside configured limits")
        if not 0 <= soc <= 1 or cruise_speed_m_s <= 0 or altitude_m <= 0:
            raise ValueError("soc must be in [0, 1], cruise speed and altitude must be positive")
        if min(distance_m, handling_time_s, waiting_time_s, diversion_distance_m,
               repositioning_distance_m, uncertainty_fraction) < 0:
            raise ValueError("distances, durations and uncertainty must be non-negative")

        segments: list[Segment] = []

        def add(phase: str, mode: str, mass: float, duration: float, velocity: Vector) -> None:
            if duration == 0:
                return
            draw = self.power(mass, velocity, wind_enu_m_s, temperature_c=temperature_c,
                              health=health, airborne=mode != "disarmed")
            segments.append(Segment(phase, mode, duration, mass, velocity, draw))

        def leg(phase: str, payload: float, distance: float, heading: float) -> None:
            mass = self.empty_mass_kg + payload
            add(phase, "takeoff", mass, altitude_m / self.climb_speed_m_s, (0, 0, self.climb_speed_m_s))
            add(phase, "cruise", mass, distance / cruise_speed_m_s,
                (cruise_speed_m_s * math.cos(heading), cruise_speed_m_s * math.sin(heading), 0))
            if phase == "outbound":
                add("waiting", "hover", mass, waiting_time_s, ZERO)
            add(phase, "landing", mass, altitude_m / self.descent_speed_m_s, (0, 0, -self.descent_speed_m_s))

        # Unknown auxiliary routes use the worst horizontal wind orientation.
        upwind = math.atan2(-wind_enu_m_s[1], -wind_enu_m_s[0])
        if repositioning_distance_m:
            leg("repositioning", 0.0, repositioning_distance_m, upwind)
        leg("outbound", payload_kg, distance_m, heading_rad)
        add("handling", "disarmed", self.empty_mass_kg + payload_kg, handling_time_s, ZERO)
        leg("return", return_payload_kg, distance_m, heading_rad + math.pi)
        if diversion_distance_m:
            leg("diversion", max(payload_kg, return_payload_kg), diversion_distance_m, upwind)
        expenditure = math.fsum(s.energy_wh for s in segments)
        cold_factor = max(0.0, 1 - 0.005 * max(0.0, 25.0 - temperature_c))
        available = self.battery_capacity_wh * soc * health * cold_factor
        budget = EnergyBudget(tuple(segments), expenditure * uncertainty_fraction,
                              self.battery_capacity_wh * self.reserve_fraction, available)
        _finite(required_wh=budget.required_wh, available_wh=budget.available_wh)
        return budget

    def estimate(self, total_mass_kg: float, distance_m: float, cruise_speed_m_s: float = 8.0,
                 wind_m_s: float = 0.0, handling_time_s: float = 45.0) -> EnergyEstimate:
        """Legacy fixed-mass round trip. Positive scalar wind opposes outbound cruise."""
        _finite(wind_m_s=wind_m_s)
        # This API has no parcel split. Keep the supplied gross mass on both legs.
        fixed_mass = replace(self, empty_mass_kg=total_mass_kg)
        budget = fixed_mass.budget(0.0, distance_m, cruise_speed_m_s=cruise_speed_m_s,
                                   wind_enu_m_s=(-wind_m_s, 0, 0), handling_time_s=handling_time_s)
        return EnergyEstimate(budget.total_wh, budget.reserve_wh, budget.feasible,
                              self.induced_power_w(total_mass_kg), budget.explanation)

