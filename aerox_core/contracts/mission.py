"""Page 6 payload and its independently versioned provenance envelope."""

from __future__ import annotations

from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any, Mapping, get_args

from aerox_core.geometry import WORLD_FRAMES, Quaternion, Vector3, unit_quaternion, vector3
from aerox_core.time import CLOCK_DOMAINS, seconds

from ._wire import decode, encode, record, wire
from .fields import (
    BatteryState, ChargerReservation, CompartmentState, CompartmentStatus,
    DockState, DockStatus, FaultFlags, FlightMode, IntruderTrack, Job,
    MaintenanceState, MaintenanceStatus, Wind, count, identifier, number,
)
from .uncertainty import validate_uncertainty

SCHEMA_VERSION = "1.0"
LEGACY_VERSION = "0.1"

CONTRACT_FIELDS = (
    "position", "velocity", "attitude", "flight_mode", "battery_state",
    "payload_mass", "wind", "fault_flags", "compartment_state", "job",
    "charger_reservation", "dock_state", "intruder_track", "maintenance_state",
)

_RECORDS = {
    "battery_state": BatteryState, "wind": Wind, "fault_flags": FaultFlags,
    "compartment_state": CompartmentState, "job": Job, "charger_reservation": ChargerReservation,
    "dock_state": DockState, "intruder_track": IntruderTrack, "maintenance_state": MaintenanceState,
}


@dataclass(frozen=True)
class MissionContract:
    position: Vector3
    velocity: Vector3
    attitude: Quaternion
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

    def __post_init__(self) -> None:
        object.__setattr__(self, "position", vector3(self.position, "position"))
        object.__setattr__(self, "velocity", vector3(self.velocity, "velocity"))
        object.__setattr__(self, "attitude", unit_quaternion(self.attitude))
        # Retain the unrounded reading for the configurable pre-arm comparison.
        number(self.payload_mass, "payload_mass", 0, 3.4028234663852886e38)
        if self.is_legacy:
            self._validate_legacy()
            return
        if self.flight_mode not in get_args(FlightMode):
            raise ValueError("unknown flight_mode")
        for name, model in _RECORDS.items():
            value = getattr(self, name)
            if value is None and name in ("charger_reservation", "intruder_track"):
                continue
            if type(value) is not model:
                object.__setattr__(self, name, record(model, value))

    @property
    def is_legacy(self) -> bool:
        return isinstance(self.compartment_state, str)

    def _validate_legacy(self) -> None:
        """Keep the original 0.1 examples readable without inventing missing sensors."""
        if not (
            self.flight_mode in tuple(mode.upper() for mode in get_args(FlightMode))
            and self.compartment_state in (*get_args(CompartmentStatus), "SECURED")
            and self.dock_state in get_args(DockStatus)
            and self.maintenance_state in get_args(MaintenanceStatus)
            and isinstance(self.battery_state, Mapping) and set(self.battery_state) <= {"soc"}
            and isinstance(self.job, Mapping) and set(self.job) <= {"id"}
            and self.charger_reservation is None and self.intruder_track in ([], ())
            and isinstance(self.fault_flags, (list, tuple))
        ):
            raise ValueError("invalid or mixed legacy mission fields")
        if "soc" in self.battery_state:
            number(self.battery_state["soc"], "soc", 0, 1)
        if "id" in self.job:
            identifier(self.job["id"], "id")
        for label in self.fault_flags:
            identifier(label, "fault label")
        object.__setattr__(self, "battery_state", MappingProxyType(dict(self.battery_state)))
        object.__setattr__(self, "job", MappingProxyType(dict(self.job)))
        object.__setattr__(self, "wind", vector3(self.wind, "wind"))
        object.__setattr__(self, "fault_flags", tuple(self.fault_flags))
        object.__setattr__(self, "intruder_track", ())

    def to_dict(self) -> dict[str, Any]:
        return wire(self)

    def to_json(self) -> str:
        return encode(self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> MissionContract:
        return record(cls, data)

    @classmethod
    def from_json(cls, text: str) -> MissionContract:
        return cls.from_dict(decode(text))


@dataclass(frozen=True)
class MissionEnvelope:
    contract: MissionContract
    schema_version: str
    drone_id: str
    source_id: str
    mission_id: str
    sequence_number: int
    timestamp: float
    clock_domain: str = "simulation"
    coordinate_frame: str = "ENU"
    data_validity: str = "VALID"
    measurement_uncertainty: Mapping[str, float] = field(default_factory=dict)
    data_freshness_s: float = 0.0
    covariance: Mapping[str, tuple[float, ...]] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not isinstance(self.contract, MissionContract):
            raise ValueError("contract must be a MissionContract")
        expected_version = LEGACY_VERSION if self.contract.is_legacy else SCHEMA_VERSION
        if self.schema_version != expected_version:
            raise ValueError(f"unsupported schema_version for payload, expected {expected_version}")
        identifier(self.drone_id, "drone_id")
        identifier(self.source_id, "source_id")
        identifier(self.mission_id, "mission_id")
        count(self.sequence_number, "sequence_number")
        seconds(self.timestamp, "timestamp")
        seconds(self.data_freshness_s, "data_freshness")
        if self.clock_domain not in CLOCK_DOMAINS:
            raise ValueError("clock_domain must be simulation or monotonic")
        if self.coordinate_frame not in WORLD_FRAMES:
            raise ValueError("coordinate_frame must be ENU or NED")
        if self.data_validity not in ("VALID", "DEGRADED", "STALE", "MISSING", "INVALID"):
            raise ValueError("unknown data_validity")
        reservation = self.contract.charger_reservation
        if reservation is not None and reservation.drone_id != self.drone_id:
            raise ValueError("reservation drone_id does not match envelope")
        uncertainty, covariance = validate_uncertainty(
            self.measurement_uncertainty, self.covariance,
            has_track=isinstance(self.contract.intruder_track, IntruderTrack),
        )
        object.__setattr__(self, "measurement_uncertainty", uncertainty)
        object.__setattr__(self, "covariance", covariance)

    @property
    def data_freshness(self) -> float:
        """Age in seconds of the oldest contributing measurement at timestamp."""
        return self.data_freshness_s

    def to_dict(self) -> dict[str, Any]:
        result = wire(self)
        if self.schema_version == SCHEMA_VERSION:
            result["data_freshness"] = result.pop("data_freshness_s")
        return result

    def to_json(self) -> str:
        return encode(self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> MissionEnvelope:
        if not isinstance(data, Mapping):
            raise ValueError("mission envelope must be an object")
        values = dict(data)
        if values.get("schema_version") == SCHEMA_VERSION:
            if "data_freshness" not in values or "data_freshness_s" in values:
                raise ValueError("schema 1.0 requires data_freshness in seconds")
            values["data_freshness_s"] = values.pop("data_freshness")
        values["contract"] = MissionContract.from_dict(values.get("contract"))
        return record(cls, values)

    @classmethod
    def from_json(cls, text: str) -> MissionEnvelope:
        return cls.from_dict(decode(text))


def contract_from_dict(data: Mapping[str, Any]) -> MissionContract:
    return MissionContract.from_dict(data)


def envelope_from_dict(data: Mapping[str, Any]) -> MissionEnvelope:
    return MissionEnvelope.from_dict(data)


def make_snapshot(
    *, drone_id: str, source_id: str, mission_id: str, sequence_number: int,
    timestamp: float, position: Vector3, velocity: Vector3, attitude: Quaternion,
    flight_mode: FlightMode, battery_state: BatteryState, payload_mass: float,
    wind: Wind, fault_flags: FaultFlags, compartment_state: CompartmentState,
    job: Job, dock_state: DockState, maintenance_state: MaintenanceState,
    charger_reservation: ChargerReservation | None = None,
    intruder_track: IntruderTrack | None = None,
    clock_domain: str = "simulation", coordinate_frame: str = "ENU",
    data_validity: str = "VALID", data_freshness_s: float = 0.0,
    measurement_uncertainty: Mapping[str, float] | None = None,
    covariance: Mapping[str, tuple[float, ...]] | None = None,
    max_payload_kg: float = 0.50,
) -> MissionEnvelope:
    """Build one typed step without generating sensor data or authorizing flight.

    Preserve a measured overload in the log and add its flag. The separate
    pre-arm interlock must still refuse takeoff using the same configured limit.
    """
    number(max_payload_kg, "max_payload_kg", 0)
    number(payload_mass, "payload_mass", 0)
    if not isinstance(fault_flags, FaultFlags):
        raise ValueError("make_snapshot requires typed FaultFlags")
    if payload_mass > max_payload_kg and "OVERWEIGHT" not in fault_flags.labels:
        fault_flags = FaultFlags.from_labels((*fault_flags.labels, "OVERWEIGHT"))
    contract = MissionContract(
        position=position, velocity=velocity, attitude=attitude, flight_mode=flight_mode,
        battery_state=battery_state, payload_mass=payload_mass, wind=wind,
        fault_flags=fault_flags, compartment_state=compartment_state, job=job,
        charger_reservation=charger_reservation, dock_state=dock_state,
        intruder_track=intruder_track, maintenance_state=maintenance_state,
    )
    return MissionEnvelope(
        contract=contract, schema_version=SCHEMA_VERSION, drone_id=drone_id,
        source_id=source_id, mission_id=mission_id, sequence_number=sequence_number,
        timestamp=timestamp, clock_domain=clock_domain, coordinate_frame=coordinate_frame,
        data_validity=data_validity, data_freshness_s=data_freshness_s,
        measurement_uncertainty={} if measurement_uncertainty is None else measurement_uncertainty,
        covariance={} if covariance is None else covariance,
    )

