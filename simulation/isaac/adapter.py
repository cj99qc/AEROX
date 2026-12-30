"""Read-only Isaac evaluation boundary. Importing it needs neither Kit nor ROS."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, Sequence

from aerox_core.contracts import (
    BatteryState, ChargerReservation, CompartmentState, DockState, FaultFlags,
    FlightMode, IntruderTrack, Job, MaintenanceState, MissionEnvelope,
    TelemetryGate, Wind, make_snapshot,
)
from aerox_core.models.config import DEFAULT
from aerox_core.time import seconds


class RigidBody(Protocol):
    """One prim, SI units, ENU world, FLU body, scalar-first orientation."""

    def get_world_pose(self) -> tuple[Sequence[float], Sequence[float]]: ...
    def get_linear_velocity(self) -> Sequence[float]: ...


@dataclass(frozen=True)
class MissionInputs:
    """Non-kinematic fields supplied by the simulation at the same physics tick."""

    timestamp: float
    sequence_number: int
    data_freshness_s: float
    flight_mode: FlightMode
    battery_state: BatteryState
    payload_mass: float
    wind: Wind
    fault_flags: FaultFlags
    compartment_state: CompartmentState
    job: Job
    charger_reservation: ChargerReservation | None
    dock_state: DockState
    intruder_track: IntruderTrack | None
    maintenance_state: MaintenanceState


def _components(values):
    # Convert array scalars to native numbers without accepting numeric strings.
    if hasattr(values, "tolist"):
        return values.tolist()
    return values


class IsaacAdapter:
    """Bind one simulated body and mission to a simulation-time evaluation stream."""

    def __init__(self, body: RigidBody, *, drone_id: str, mission_id: str,
                 frame: str, meters_per_unit: float, max_age_s: float,
                 max_payload_kg: float = DEFAULT.max_payload_kg):
        if frame != "ENU" or type(meters_per_unit) not in (int, float) or meters_per_unit != 1:
            raise ValueError("configure the stage for ENU and one metre per unit")
        self.body = body
        self.drone_id = drone_id
        self.mission_id = mission_id
        self.max_payload_kg = max_payload_kg
        self._gate = TelemetryGate(max_age_s=max_age_s, allow_legacy=False)

    def observe(self, inputs: MissionInputs, *, simulation_time_s: float) -> MissionEnvelope:
        """Call synchronously after physics, before the next step. No flight commands."""
        now = seconds(simulation_time_s, "simulation_time_s")
        if not isinstance(inputs, MissionInputs) or inputs.timestamp != now:
            raise ValueError("mission fields and body must share the same simulation tick")
        position, orientation = self.body.get_world_pose()
        envelope = make_snapshot(
            drone_id=self.drone_id, source_id="isaac_ground_truth", mission_id=self.mission_id,
            position=_components(position), attitude=_components(orientation),
            velocity=_components(self.body.get_linear_velocity()), max_payload_kg=self.max_payload_kg,
            **vars(inputs),
        )
        accepted, reason = self._gate.accept(envelope, now, "ENU")
        if not accepted:
            raise ValueError(reason)
        return envelope
