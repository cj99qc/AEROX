"""Conservative maintenance status from deterministic counters."""
from dataclasses import dataclass
from enum import Enum

class MaintenanceState(str, Enum): READY="READY"; WATCH="WATCH"; GROUNDED="GROUNDED"

@dataclass(frozen=True)
class Health:
    flight_hours: float
    battery_cycles: int
    battery_soh: float
    motor_temperature_c: float
    active_critical_fault: bool = False

def assess_health(h: Health) -> MaintenanceState:
    if h.active_critical_fault or h.battery_soh < 0.65 or h.motor_temperature_c >= 90: return MaintenanceState.GROUNDED
    if h.battery_soh < 0.80 or h.battery_cycles >= 300 or h.motor_temperature_c >= 75: return MaintenanceState.WATCH
    return MaintenanceState.READY

