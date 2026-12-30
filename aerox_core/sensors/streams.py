"""Seeded multi-rate sensor sources. Only Scene has access to plant state."""
from __future__ import annotations

from dataclasses import dataclass, replace
from heapq import heappop, heappush, merge
import math
import random
from typing import Callable, Iterator

from .camera import MAX_HEIGHT_M, MIN_HEIGHT_M, belly_frame, front_frame
from .manifest import MANIFEST, RemoteIDStub, SensorSpec
from .models import SensorSample


GRAVITY = 9.80665
SEA_LEVEL_PA = 101325.0
SCALE_HEIGHT_M = 8434.0


@dataclass(frozen=True)
class Scene:
    """Inputs to the synthetic transducers only. Positions are local ENU metres."""

    position_m: tuple[float, float, float] = (0.0, 0.0, 2.0)
    velocity_m_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    specific_force_m_s2: tuple[float, float, float] = (0.0, 0.0, GRAVITY)
    gyro_rad_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    yaw_rad: float = 0.0
    pad_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    pad_blocked: bool = False
    surface_return: bool = True
    visibility: float = 1.0
    depth_m: tuple[float, float, float] = (8.0, 3.0, 8.0)
    multipath_m: tuple[float, float, float] = (0.15, -0.1, 0.0)
    ambient_c: float = 20.0
    pack_c: float = 20.0
    parcel_c: float = 18.0
    current_a: float = 0.5
    soc: float = 0.85
    health: float = 1.0
    motor_rpm: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    armed: bool = False
    payload_kg: float = 0.0
    lid_closed: bool = True
    latch_locked: bool = True
    lid_stuck_open: bool = False
    bounce_probability: float = 0.0
    link_loss: float = 0.0
    link_latency_s: float = 0.025
    rssi_dbm: float = -58.0
    dropout: frozenset[str] = frozenset()
    freeze: frozenset[str] = frozenset()


def _require(condition: bool, reason: str = "invalid_input") -> None:
    if not condition:
        raise ValueError(reason)


def _resistance(scene: Scene) -> float:
    _require(math.isfinite(scene.pack_c) and math.isfinite(scene.current_a))
    return 0.035 * (1 + 0.02 * max(0, 20 - scene.pack_c))


class _Channel:
    """Per-source random streams keep sampling clocks independent of faults."""

    def __init__(self, spec: SensorSpec, seed: int):
        self.spec = spec
        self.rng = random.Random(f"{seed}/{spec.sensor_id}/measurement")
        self.clock = random.Random(f"{seed}/{spec.sensor_id}/clock")
        self.walk = [0.0] * 6
        self.temperature: float | None = None
        self.previous: SensorSample | None = None

    def schedule(self, duration_s: float) -> Iterator[tuple[float, str, int]]:
        for i in range(math.ceil(self.spec.rate_hz * duration_s)):
            stamp = i / self.spec.rate_hz + self.clock.uniform(0, self.spec.jitter_s)
            if stamp < duration_s:
                yield stamp, self.spec.sensor_id, i

    def capture(self, scene: Scene, stamp: float, sequence: int) -> SensorSample:
        spec = self.spec
        name = spec.sensor_id
        event = SensorSample(name, stamp, (), (), received_at=stamp + spec.latency_s,
                             sequence_number=sequence, frame_id=spec.frame_id)
        try:
            _require(name not in scene.dropout and self.rng.random() >= spec.dropout_probability,
                     "dropout")
            if name in scene.freeze and self.previous is not None:
                return replace(event, value=self.previous.value, covariance=self.previous.covariance,
                               image=self.previous.image)
            dt = stamp - self.previous.timestamp if self.previous else 0.0
            if name in ("belly_camera", "front_camera"):
                sample = self._image(event, scene)
            else:
                raw = self._read(scene, dt)
                _require(len(raw) == len(spec.channels) and all(map(math.isfinite, raw)))
                sigma = spec.noise_std
                if name == "load_cell" and scene.armed:
                    sigma = (math.hypot(sigma[0], 0.018),)
                values = [x + self.rng.gauss(0, std) for x, std in zip(raw, sigma)]
                _require(all(map(math.isfinite, values)))
                if name in ("rangefinder", "depth", "barometer"):
                    _require(min(values) > 0, "no_return")
                if name == "battery_vi":
                    _require(values[0] >= 0)
                    values[2:4] = [max(0.0, min(1.0, v)) for v in values[2:4]]
                    values[4:] = [max(0.0, v) for v in values[4:]]
                if name in ("battery_temp", "parcel_temp"):
                    _require(values[0] >= -273.15)
                if name == "load_cell":
                    values[0] = max(0.0, values[0])
                if name == "link_monitor":
                    values[1] = max(0.0, values[1])
                sample = replace(event, value=tuple(values), covariance=tuple(s*s for s in sigma))
        except (ValueError, ArithmeticError) as exc:
            return replace(event, valid=False, reason=str(exc) or "invalid_input")
        self.previous = sample
        return sample

    def _image(self, event: SensorSample, scene: Scene) -> SensorSample:
        _require(0 <= scene.visibility <= 1)
        _require(scene.visibility > 0, "obscured")
        if event.sensor_id == "belly_camera":
            _require(len(scene.pad_m) == len(scene.position_m) == 3)
            dx, dy, dz = (a - b for a, b in zip(scene.pad_m, scene.position_m))
            c, s = math.cos(scene.yaw_rad), math.sin(scene.yaw_rad)
            image = belly_frame(c*dx + s*dy, c*dy - s*dx, -dz, blocked=scene.pad_blocked,
                                visibility=scene.visibility, rng=self.rng)
        else:
            _require(len(scene.depth_m) == len(scene.velocity_m_s) == 3)
            image = front_frame(scene.depth_m[1], math.hypot(*scene.velocity_m_s),
                                scene.visibility, self.rng)
        _require(image is not None)
        return replace(event, image=image)

    def _read(self, scene: Scene, dt: float) -> tuple[float, ...]:
        name = self.spec.sensor_id
        if name == "gnss":
            _require(len(scene.position_m) == len(scene.multipath_m) == len(scene.velocity_m_s) == 3)
            position = tuple(x + b for x, b in zip(scene.position_m, scene.multipath_m))
            return position + scene.velocity_m_s
        if name == "imu":
            _require(len(scene.specific_force_m_s2) == len(scene.gyro_rad_s) == 3)
            signal = scene.specific_force_m_s2 + scene.gyro_rad_s
            _require(all(map(math.isfinite, signal)))
            for i in range(6):
                step = 0.002 if i < 3 else 0.0002
                self.walk[i] += self.rng.gauss(0, step * math.sqrt(dt))
            return tuple(x + b for x, b in zip(signal, self.walk))
        if name == "barometer":
            _require(len(scene.position_m) == 3)
            altitude = scene.position_m[2] + 0.03 * (scene.ambient_c - 20.0)
            _require(math.isfinite(altitude))
            return (SEA_LEVEL_PA * math.exp(-altitude / SCALE_HEIGHT_M),)
        if name == "magnetometer":
            # Level aircraft, local north field 22 microtesla and down field 41.
            return (22 * math.sin(scene.yaw_rad) + 1.2 + 0.05 * scene.current_a,
                    22 * math.cos(scene.yaw_rad) - 0.7, -41.0)
        if name == "rangefinder":
            _require(len(scene.position_m) == len(scene.pad_m) == 3)
            height = scene.position_m[2] - scene.pad_m[2]
            _require(math.isfinite(height))
            _require(scene.surface_return is True and MIN_HEIGHT_M <= height <= MAX_HEIGHT_M,
                     "no_return")
            return (height,)
        if name == "depth":
            _require(0 <= scene.visibility <= 1 and all(map(math.isfinite, scene.depth_m)))
            _require(all(0.05 <= d <= 12 * scene.visibility for d in scene.depth_m), "no_return")
            return scene.depth_m
        if name == "battery_vi":
            _require(0 <= scene.soc <= 1 and 0 <= scene.health <= 1
                     and all(r >= 0 for r in scene.motor_rpm))
            voltage = 19.8 + 5.4 * scene.soc - scene.current_a * _resistance(scene)
            return (voltage, scene.current_a, scene.soc, scene.health, *scene.motor_rpm)
        if name in ("battery_temp", "parcel_temp"):
            if name == "battery_temp":
                initial, tau = scene.pack_c, 60.0
                equilibrium = scene.ambient_c + 0.65 * scene.current_a**2 * _resistance(scene)
            else:
                initial, tau = scene.parcel_c, 240.0
                equilibrium = scene.ambient_c
            _require(all(math.isfinite(v) and v >= -273.15 for v in (initial, equilibrium)))
            previous = initial if self.temperature is None else self.temperature
            self.temperature = previous + (equilibrium - previous) * -math.expm1(-dt / tau)
            return (self.temperature,)
        if name == "load_cell":
            _require(scene.payload_kg >= 0 and isinstance(scene.armed, bool))
            return (scene.payload_kg,)
        if name == "lid":
            _require(all(isinstance(v, bool) for v in (
                scene.lid_closed, scene.latch_locked, scene.lid_stuck_open)))
            _require(0 <= scene.bounce_probability <= 1)
            closed = (scene.lid_closed and not scene.lid_stuck_open
                      and self.rng.random() >= scene.bounce_probability)
            return float(closed), float(closed and scene.latch_locked)
        if name == "link_monitor":
            _require(0 <= scene.link_loss <= 1 and scene.link_latency_s >= 0)
            _require(self.rng.random() >= scene.link_loss, "packet_loss")
            return scene.rssi_dbm, scene.link_latency_s
        raise ValueError("unknown_sensor")


class SensorSuite:
    """A fresh, deterministic replay for each stream. Includes delayed deliveries."""

    def __init__(self, seed: int = 42, manifest: tuple[SensorSpec, ...] = MANIFEST):
        if type(seed) is not int:
            raise ValueError("seed must be an integer")
        self.seed = seed
        self.manifest = manifest
        originals = {item.sensor_id: item for item in MANIFEST}
        if len({item.sensor_id for item in manifest}) != len(manifest):
            raise ValueError("duplicate sensor")
        for item in manifest:
            reference = originals.get(item.sensor_id)
            if (reference is None or item.channels != reference.channels
                    or item.frame_id != reference.frame_id
                    or item.rate_bounds_hz != reference.rate_bounds_hz):
                raise ValueError("unknown sensor or altered channel schema")

    def stream(self, duration_s: float, scene: Scene | Callable[[float], Scene] = Scene()
               ) -> Iterator[SensorSample | RemoteIDStub]:
        """Capture on [0, duration_s) and emit in delivery order, draining the tail."""
        if not math.isfinite(duration_s) or duration_s <= 0:
            raise ValueError("duration must be positive and finite")
        sources = {spec.sensor_id: _Channel(spec, self.seed) for spec in self.manifest}
        clocks = [channel.schedule(duration_s) for channel in sources.values()]
        remote = ((float(i), "remote_id", i) for i in range(math.ceil(duration_s)))
        pending = []
        for stamp, name, sequence in merge(remote, *clocks):
            while pending and pending[0][0] <= stamp:
                yield heappop(pending)[-1]
            if name == "remote_id":
                event = RemoteIDStub(stamp, sequence)
            else:
                state = scene(stamp) if callable(scene) else scene
                event = sources[name].capture(state, stamp, sequence)
            heappush(pending, (event.received_at, name, sequence, event))
        while pending:
            yield heappop(pending)[-1]
