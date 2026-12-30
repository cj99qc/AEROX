"""Onboard health evidence and measured inputs to the mission contract."""
from __future__ import annotations

from dataclasses import dataclass
import math

from aerox_core.contracts import BatteryState, CompartmentState, FaultFlags

from .fusion import synchronize_measurements
from .manifest import MANIFEST, SensorSpec
from .models import SensorSample


@dataclass(frozen=True)
class MeasuredFields:
    battery_state: BatteryState
    payload_mass: float
    compartment_state: CompartmentState
    fault_flags: FaultFlags


class SensorHealth:
    """Track original capture times. A gap breaks the identical-value window."""

    def __init__(self, manifest: tuple[SensorSpec, ...] = MANIFEST) -> None:
        self._specs = {spec.sensor_id: spec for spec in manifest}
        self._latest: dict[str, SensorSample] = {}
        self._unchanged_since: dict[str, float] = {}
        self._heartbeat = 0.0
        self._now = 0.0

    def observe(self, event: SensorSample) -> bool:
        name = event.sensor_id
        spec = self._specs.get(name)
        previous = self._latest.get(name)
        if (spec is None or event.frame_id != spec.frame_id
                or not 0 <= event.timestamp <= event.received_at < math.inf
                or event.received_at < self._now
                or type(event.sequence_number) is not int or event.sequence_number < 0
                or (previous and (event.sequence_number <= previous.sequence_number
                                  or event.timestamp <= previous.timestamp))):
            return False
        if event.valid and (len(event.value) != len(spec.channels)
                            or synchronize_measurements((event,), 0.0) is None):
            return False
        self._latest[name] = event
        self._now = event.received_at
        if name == "link_monitor" and event.valid:
            self._heartbeat = event.timestamp
        if name in ("imu", "rangefinder"):
            if (not previous or not previous.valid or not event.valid
                    or event.sequence_number != previous.sequence_number + 1
                    or event.timestamp - previous.timestamp > 2 / spec.rate_hz
                    or previous.value != event.value):
                self._unchanged_since[name] = event.timestamp
        return True

    @property
    def frozen(self) -> tuple[str, ...]:
        return tuple(sorted(name for name, since in self._unchanged_since.items()
                            if self._latest[name].timestamp - since >= 0.4))

    def _fresh(self, name: str, now: float) -> bool:
        event = self._latest.get(name)
        spec = self._specs.get(name)
        return bool(spec and event and event.valid
                    and 0 <= now - event.timestamp <= 1.5 / spec.rate_hz + spec.latency_s)

    def flags(self, now: float) -> FaultFlags:
        if not self._now <= now < math.inf:
            raise ValueError("health check must follow delivery time")
        labels = []
        if self.frozen or any(not self._fresh(name, now) for name in ("imu", "rangefinder")):
            labels.append("sensor")
        if now - self._heartbeat >= 0.5:
            labels.append("link")
        if not self._fresh("lid", now) or self._latest["lid"].value != (1.0, 1.0):
            labels.append("lid")
        return FaultFlags.from_labels(labels)

    def measured_fields(self, now: float) -> MeasuredFields | None:
        """No implicit zero mass, safe lid, full battery or replacement of stale data."""
        flags = self.flags(now)
        required = ("battery_vi", "battery_temp", "load_cell", "lid", "parcel_temp")
        if not all(self._fresh(name, now) for name in required):
            return None
        vi, temperature, load, lid, parcel = (self._latest[name].value for name in required)
        if (vi[0] < 0 or not 0 <= vi[2] <= 1 or not 0 <= vi[3] <= 1 or load[0] < 0
                or min(temperature[0], parcel[0]) < -273.15 or any(v not in (0, 1) for v in lid)):
            return None
        battery = BatteryState(vi[0], vi[1], vi[2], temperature[0], vi[3])
        closed, locked = map(bool, lid)
        status = {(True, True): "LOCKED", (True, False): "UNLOCKED",
                  (False, False): "OPEN", (False, True): "FAULT"}[closed, locked]
        compartment = CompartmentState(status, closed, locked, parcel[0])
        return MeasuredFields(battery, load[0], compartment, flags)
