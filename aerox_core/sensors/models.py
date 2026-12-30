"""Deterministic sensor imperfection models for lightweight simulation."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
import random

from .camera import RGBFrame


@dataclass(frozen=True)
class SensorMeasurement:
    sensor_id: str
    timestamp: float
    value: tuple[float, ...]
    covariance: tuple[float, ...]
    valid: bool = True


@dataclass(frozen=True)
class SensorSample(SensorMeasurement):
    """Timestamp is capture time. Invalid events carry no measurement or pixels."""

    received_at: float = 0.0
    sequence_number: int = 0
    frame_id: str = ""
    image: RGBFrame | None = None
    reason: str = ""


@dataclass
class SensorModel:
    sensor_id: str
    noise_std: float = 0.0
    bias: tuple[float, ...] = (0.0,)
    latency_s: float = 0.0
    dropout_probability: float = 0.0
    seed: int = 0

    def __post_init__(self) -> None:
        if (not all(map(isfinite, (self.noise_std, self.latency_s, *self.bias)))
                or self.noise_std < 0 or not 0 <= self.dropout_probability <= 1
                or self.latency_s < 0):
            raise ValueError("invalid sensor imperfection parameter")
        self._rng = random.Random(self.seed)

    def measure(self, truth: tuple[float, ...], timestamp: float) -> SensorMeasurement:
        if len(self.bias) not in (1, len(truth)):
            raise ValueError("bias must be scalar or match truth dimensionality")
        if (not truth or not isfinite(timestamp) or not all(map(isfinite, truth))
                or self._rng.random() < self.dropout_probability):
            return SensorMeasurement(self.sensor_id, timestamp - self.latency_s, (), (), False)
        values = tuple(value + (self.bias[0] if len(self.bias) == 1 else self.bias[i]) + self._rng.gauss(0, self.noise_std) for i, value in enumerate(truth))
        variance = self.noise_std ** 2
        return SensorMeasurement(self.sensor_id, timestamp - self.latency_s, values, tuple(variance for _ in truth), True)

