"""Immutable records and scalar constraints for the page 6 flight contract."""
from __future__ import annotations

from dataclasses import dataclass
from sys import float_info
from types import MappingProxyType
from typing import Iterable, Literal, get_args

from aerox_core.geometry import Vector3, vector3
from aerox_core.time import seconds

FlightMode = Literal["hover", "takeoff", "cruise", "land"]
CompartmentStatus = Literal["LOCKED", "UNLOCKED", "OPEN", "FAULT"]
ReservationStatus = Literal["HELD", "ACTIVE", "RELEASED", "EXPIRED"]
DockStatus = Literal["FREE", "RESERVED", "CHARGING", "FAULT"]
MaintenanceStatus = Literal["READY", "WATCH", "GROUNDED"]


def number(value: float, name: str, low: float = -float_info.max,
           high: float = float_info.max) -> float:
    if type(value) not in (float, int) or not low <= value <= high:
        raise ValueError(f"{name} must be a finite number in [{low}, {high}]")
    return float(value)


def count(value: int, name: str) -> None:
    if type(value) is not int or value < 0:
        raise ValueError(f"{name} must be a non-negative integer")


def identifier(value: str, name: str) -> None:
    if not isinstance(value, str) or not value.strip() or value != value.strip():
        raise ValueError(f"{name} must be a nonempty identifier without outer whitespace")


def _boolean(value: bool, name: str) -> None:
    if type(value) is not bool:
        raise ValueError(f"{name} must be a boolean")


@dataclass(frozen=True)
class BatteryState:
    voltage: float
    current: float
    soc: float
    temp_c: float
    health: float

    def __post_init__(self) -> None:
        number(self.voltage, "voltage", 0)
        number(self.current, "current")  # Signed, so that charging can be recorded.
        number(self.soc, "soc", 0, 1)
        number(self.temp_c, "temp_c", -273.15)
        number(self.health, "health", 0, 1)


@dataclass(frozen=True)
class Wind:
    vx: float
    vy: float
    vz: float
    gust_mps: float

    def __post_init__(self) -> None:
        vector3((self.vx, self.vy, self.vz), "wind")
        number(self.gust_mps, "gust_mps", 0)


# Page 6 lists the categories in this order. Page 20 also requires OVERWEIGHT.
FAULT_BITS = MappingProxyType({
    "sag": 1 << 0, "motor": 1 << 1, "gps": 1 << 2, "sensor": 1 << 3,
    "gust": 1 << 4, "link": 1 << 5, "lid": 1 << 6, "OVERWEIGHT": 1 << 7,
})


def _mask(labels: Iterable[str]) -> int:
    mask = 0
    for label in labels:
        if not isinstance(label, str) or label not in FAULT_BITS:
            raise ValueError(f"unknown fault label {label!r}")
        if mask & FAULT_BITS[label]:
            raise ValueError(f"duplicate fault label {label!r}")
        mask |= FAULT_BITS[label]
    return mask


@dataclass(frozen=True)
class FaultFlags:
    bitmask: int = 0
    labels: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        count(self.bitmask, "bitmask")
        if self.bitmask > 0xFFFFFFFF or not isinstance(self.labels, (tuple, list)):
            raise ValueError("fault_flags requires a uint32 bitmask and label array")
        if self.bitmask != _mask(self.labels):
            raise ValueError("fault bitmask does not match labels")
        object.__setattr__(self, "labels", tuple(self.labels))

    @classmethod
    def from_labels(cls, labels: Iterable[str]) -> FaultFlags:
        if isinstance(labels, str):
            raise ValueError("pass an iterable of labels, not a single string")
        labels = tuple(labels)
        return cls(_mask(labels), labels)


@dataclass(frozen=True)
class CompartmentState:
    status: CompartmentStatus
    lid_closed: bool
    latch_locked: bool
    parcel_temp_c: float

    def __post_init__(self) -> None:
        if self.status not in get_args(CompartmentStatus):
            raise ValueError("unknown compartment status")
        _boolean(self.lid_closed, "lid_closed")
        _boolean(self.latch_locked, "latch_locked")
        number(self.parcel_temp_c, "parcel_temp_c", -273.15)
        # FAULT may legitimately report contradictory contacts.
        expected = {"LOCKED": (True, True), "UNLOCKED": (True, False), "OPEN": (False, False)}
        if self.status != "FAULT" and expected[self.status] != (self.lid_closed, self.latch_locked):
            raise ValueError("lid and latch disagree with compartment status")


@dataclass(frozen=True)
class Job:
    job_id: str
    pickup: Vector3
    dropoff: Vector3
    window_start: float
    window_end: float
    return_item: bool

    def __post_init__(self) -> None:
        identifier(self.job_id, "job_id")
        object.__setattr__(self, "pickup", vector3(self.pickup, "pickup"))
        object.__setattr__(self, "dropoff", vector3(self.dropoff, "dropoff"))
        seconds(self.window_start, "window_start")
        seconds(self.window_end, "window_end")
        if self.window_end < self.window_start:
            raise ValueError("job window is reversed")
        _boolean(self.return_item, "return_item")


@dataclass(frozen=True)
class ChargerReservation:
    res_id: str
    pad_id: str
    drone_id: str
    status: ReservationStatus

    def __post_init__(self) -> None:
        identifier(self.res_id, "res_id")
        identifier(self.pad_id, "pad_id")
        identifier(self.drone_id, "drone_id")
        if self.status not in get_args(ReservationStatus):
            raise ValueError("unknown reservation status")


@dataclass(frozen=True)
class DockState:
    status: DockStatus
    parcel_temp_c: float
    loading_ready: bool

    def __post_init__(self) -> None:
        if self.status not in get_args(DockStatus):
            raise ValueError("unknown dock status")
        number(self.parcel_temp_c, "parcel_temp_c", -273.15)
        _boolean(self.loading_ready, "loading_ready")
        if self.status == "FAULT" and self.loading_ready:
            raise ValueError("faulted dock cannot be ready for loading")


@dataclass(frozen=True)
class IntruderTrack:
    track_id: str
    rel_pos: Vector3
    rel_vel: Vector3
    conf: float

    def __post_init__(self) -> None:
        identifier(self.track_id, "track_id")
        object.__setattr__(self, "rel_pos", vector3(self.rel_pos, "rel_pos"))
        object.__setattr__(self, "rel_vel", vector3(self.rel_vel, "rel_vel"))
        number(self.conf, "conf", 0, 1)


@dataclass(frozen=True)
class MaintenanceState:
    status: MaintenanceStatus
    flight_count: int
    cycles: int
    motor_score: float

    def __post_init__(self) -> None:
        if self.status not in get_args(MaintenanceStatus):
            raise ValueError("unknown maintenance status")
        count(self.flight_count, "flight_count")
        count(self.cycles, "cycles")
        number(self.motor_score, "motor_score", 0, 1)
