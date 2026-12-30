"""Deterministic checks for simulated routine commands and emergency priority."""
from __future__ import annotations

from dataclasses import dataclass
import math

from aerox_core.models.config import DEFAULT


@dataclass(frozen=True)
class SafetyState:
    armed: bool
    compartment_secured: bool
    payload_mass_kg: float
    max_payload_kg: float = DEFAULT.max_payload_kg
    battery_fraction: float = 1.0
    reserve_fraction: float = DEFAULT.reserve_fraction
    blocking_faults: tuple[str, ...] = ()
    valid_telemetry: bool = True
    landed: bool = True
    pad_clear: bool = True
    motors_stopped: bool = True
    gust_m_s: float = 0.0
    estop_active: bool = False


def evaluate_interlocks(state: SafetyState, command: str) -> tuple[bool, str]:
    if command == "ESTOP":
        return True, "priority hold or controlled landing"
    if command not in ("TAKEOFF", "UNLOCK"):
        return False, "unknown routine command"
    if state.estop_active is not False:
        return False, "emergency stop active"
    if state.valid_telemetry is not True:
        return False, "telemetry is invalid or stale"
    if state.blocking_faults:
        return False, f"blocking faults: {', '.join(state.blocking_faults)}"
    if state.armed is not False or state.motors_stopped is not True or state.landed is not True:
        return False, "requires landing, disarm and stopped motors"
    if state.pad_clear is not True or state.compartment_secured is not True:
        return False, "requires clear pad and secured compartment"
    if not all(type(x) in (int, float) and math.isfinite(x) for x in
               (state.payload_mass_kg, state.max_payload_kg, state.battery_fraction,
                state.reserve_fraction, state.gust_m_s)):
        return False, "invalid numeric telemetry or limit"
    if state.max_payload_kg <= 0 or not 0 <= state.payload_mass_kg <= state.max_payload_kg:
        return False, "OVERWEIGHT or invalid payload"
    if command == "TAKEOFF":
        if not 0 < state.reserve_fraction < state.battery_fraction <= 1:
            return False, "battery at or below reserve or invalid"
        if not 0 <= state.gust_m_s <= DEFAULT.safety.max_wind_m_s:
            return False, "wind outside simulated envelope"
    return True, "preconditions met"
