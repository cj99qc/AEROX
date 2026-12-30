"""Fault injection and deterministic threshold monitoring."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

class FaultCategory(str, Enum):
    BATTERY_VOLTAGE_SAG = "battery_voltage_sag"
    MOTOR_ABNORMALITY = "motor_abnormality"
    GNSS_DEGRADATION = "gnss_degradation"
    SENSOR_FAILURE = "sensor_failure"
    WIND_DISTURBANCE = "wind_disturbance"
    COMMUNICATION_LOSS = "communication_loss"
    COMPARTMENT_LID_FAULT = "compartment_lid_fault"

@dataclass(frozen=True)
class FaultEvent:
    category: FaultCategory
    timestamp: float
    severity: float
    active: bool = True

class FaultMonitor:
    def __init__(self) -> None:
        self._active: dict[FaultCategory, FaultEvent] = {}

    def inject(self, event: FaultEvent) -> None:
        self._active[event.category] = event

    def clear(self, category: FaultCategory) -> None:
        self._active.pop(category, None)

    def active_faults(self) -> tuple[FaultEvent, ...]:
        return tuple(self._active.values())

    def blocking_fault_names(self) -> tuple[str, ...]:
        return tuple(event.category.value for event in self._active.values() if event.severity >= 0.8)

