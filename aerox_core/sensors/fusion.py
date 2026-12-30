"""Independent Gaussian fusion and a two-state vertical Kalman filter."""
from __future__ import annotations

from dataclasses import dataclass
from heapq import heappop, heappush
import math
from typing import Iterable, Iterator

from .manifest import MANIFEST
from .models import SensorMeasurement, SensorSample
from .streams import GRAVITY, SCALE_HEIGHT_M, SEA_LEVEL_PA


@dataclass(frozen=True)
class Estimate:
    mean: tuple[float, ...]
    covariance: tuple[float, ...]
    timestamp: float

    def __post_init__(self) -> None:
        if (not self.mean or len(self.mean) != len(self.covariance)
                or not all(map(math.isfinite, (self.timestamp, *self.mean, *self.covariance)))
                or min(self.covariance) < 0):
            raise ValueError("expected a finite estimate and non-negative diagonal covariance")


def predict_random_walk(estimate: Estimate, process_variance_per_s: float, timestamp: float) -> Estimate:
    dt = timestamp - estimate.timestamp
    if not 0 <= dt < math.inf or not 0 <= process_variance_per_s < math.inf:
        raise ValueError("timestamps must be ordered and process variance non-negative")
    covariance = tuple(p + process_variance_per_s * dt for p in estimate.covariance)
    return Estimate(estimate.mean, covariance, timestamp)


def fuse_diagonal(prior: Estimate, measurement: tuple[float, ...],
                  measurement_variance: tuple[float, ...], timestamp: float) -> Estimate:
    if not len(prior.mean) == len(measurement) == len(measurement_variance):
        raise ValueError("all vectors must have equal dimensions")
    if (not all(map(math.isfinite, (timestamp, *measurement, *measurement_variance)))
            or timestamp < prior.timestamp or min(measurement_variance) <= 0):
        raise ValueError("invalid measurement, covariance or timestamp")
    means, covariance = [], []
    for x, p, z, r in zip(prior.mean, prior.covariance, measurement, measurement_variance):
        gain = p / (p + r)
        means.append(x + gain * (z - x))
        covariance.append(gain * r)
    return Estimate(tuple(means), tuple(covariance), timestamp)


def synchronize_measurements(measurements: Iterable[SensorMeasurement], max_skew_s: float
                             ) -> tuple[SensorMeasurement, ...] | None:
    """Reject invalid input or excess capture-time skew before combining sources."""
    if not 0 <= max_skew_s < math.inf:
        raise ValueError("max_skew_s must be finite and non-negative")
    batch = tuple(measurements)
    if not batch:
        return ()
    if any(not m.valid or not math.isfinite(m.timestamp)
           or (not m.value and not (isinstance(m, SensorSample) and m.image is not None))
           or len(m.value) != len(m.covariance) or not all(map(math.isfinite, m.value))
           or any(not 0 <= v < math.inf for v in m.covariance) for m in batch):
        return None
    stamps = [m.timestamp for m in batch]
    return batch if max(stamps) - min(stamps) <= max_skew_s else None


def buffered_samples(samples: Iterable[SensorSample], lag_s: float = 0.07
                     ) -> Iterator[tuple[SensorSample, float]]:
    """Release in capture order within a fixed lag. Late arrivals keep their true age."""
    if not 0 <= lag_s < math.inf:
        raise ValueError("invalid buffer lag")
    pending = []
    last_delivery = 0.0
    for index, sample in enumerate(samples):
        if (not last_delivery <= sample.received_at < math.inf
                or not 0 <= sample.timestamp <= sample.received_at):
            raise ValueError("expected causal samples in delivery order")
        last_delivery = sample.received_at
        while pending and pending[0][0] <= last_delivery:
            release, _, ready = heappop(pending)
            yield ready, release
        release = max(sample.timestamp + lag_s, sample.received_at)
        heappush(pending, (release, index, sample))
    while pending:
        release, _, ready = heappop(pending)
        yield ready, release


@dataclass(frozen=True)
class VerticalState:
    """ENU height and climb rate. Covariance holds Pzz, Pzv and Pvv."""

    timestamp: float = 0.0
    height_m: float = 0.0
    climb_m_s: float = 0.0
    covariance: tuple[float, float, float] = (100.0, 0.0, 4.0)

    def __post_init__(self) -> None:
        p, c, v = self.covariance
        if (not all(map(math.isfinite, (self.timestamp, self.height_m, self.climb_m_s, p, c, v)))
                or self.timestamp < 0 or min(p, v) < 0 or p * v < c * c):
            raise ValueError("invalid vertical state or covariance")

    def predict(self, timestamp: float, acceleration: float, spectral_density: float) -> VerticalState:
        dt = timestamp - self.timestamp
        if dt < 0 or not math.isfinite(acceleration) or not 0 <= spectral_density < math.inf:
            raise ValueError("invalid motion input")
        p, c, v = self.covariance
        q = spectral_density
        propagated = (p + 2*dt*c + dt*dt*v + q*dt**3/3,
                      c + dt*v + q*dt*dt/2, v + q*dt)
        return VerticalState(timestamp, self.height_m + dt*self.climb_m_s + 0.5*dt*dt*acceleration,
                             self.climb_m_s + dt*acceleration, propagated)

    def correct(self, residual: float, variance: float, h_z: float, h_v: float) -> VerticalState:
        """Scalar observation with Jacobian H = (h_z, h_v)."""
        p, c, v = self.covariance
        a, b = p*h_z + c*h_v, c*h_z + v*h_v
        innovation = h_z*a + h_v*b + variance
        if not 0 < variance < math.inf or not 0 < innovation < math.inf:
            raise ValueError("invalid observation variance")
        kz, kv = a / innovation, b / innovation
        # Joseph form keeps covariance symmetric with small measurement variance.
        l, m, n, o = 1 - kz*h_z, -kz*h_v, -kv*h_z, 1 - kv*h_v
        updated = (l*l*p + 2*l*m*c + m*m*v + kz*kz*variance,
                   l*n*p + (l*o + m*n)*c + m*o*v + kz*kv*variance,
                   n*n*p + 2*n*o*c + o*o*v + kv*kv*variance)
        return VerticalState(self.timestamp, self.height_m + kz*residual,
                             self.climb_m_s + kv*residual, updated)


class VerticalEstimator:
    """Level-flight baseline. Consume samples in capture order after bounded buffering."""

    sources = {s.sensor_id: (s.frame_id, len(s.channels)) for s in MANIFEST
               if s.sensor_id in ("imu", "barometer", "gnss", "rangefinder")}

    def __init__(self, prior: VerticalState = VerticalState(), *, pad_elevation_m: float = 0.0,
                 max_age_s: float = 0.15, spectral_density: float = 0.04):
        if (not math.isfinite(pad_elevation_m) or not 0 <= max_age_s < math.inf
                or not 0 <= spectral_density < math.inf):
            raise ValueError("invalid estimator configuration")
        self.state = prior
        self.pad_elevation_m = pad_elevation_m
        self.max_age_s = max_age_s
        self.spectral_density = spectral_density
        self._last: dict[str, tuple[int, float]] = {}
        self._acceleration = 0.0

    def update(self, sample: SensorSample, now: float) -> bool:
        """Rejected updates leave the previous estimate and sequence history intact."""
        name, t = sample.sensor_id, sample.timestamp
        previous_seq, previous_time = self._last.get(name, (-1, -1.0))
        if (self.sources.get(name) != (sample.frame_id, len(sample.value))
                or not t <= sample.received_at <= now or not 0 <= now - t <= self.max_age_s
                or t < self.state.timestamp or t <= previous_time
                or type(sample.sequence_number) is not int or sample.sequence_number <= previous_seq
                or synchronize_measurements((sample,), 0.0) is None):
            return False
        x, r = sample.value, sample.covariance
        if name in ("barometer", "rangefinder") and x[0] <= 0:
            return False
        try:
            # Stop integrating an old acceleration if the IMU has dropped out.
            imu_time = self._last.get("imu", (-1, -math.inf))[1]
            acceleration = self._acceleration if t - imu_time <= self.max_age_s else 0.0
            state = self.state.predict(t, acceleration, self.spectral_density)
            if name == "imu":
                self._acceleration = x[2] - GRAVITY
            elif name == "rangefinder":
                state = state.correct(x[0] + self.pad_elevation_m - state.height_m, r[0], 1, 0)
            elif name == "gnss":
                state = state.correct(x[2] - state.height_m, r[2], 1, 0)
                state = state.correct(x[5] - state.climb_m_s, r[5], 0, 1)
            elif name == "barometer":
                pressure = SEA_LEVEL_PA * math.exp(-state.height_m / SCALE_HEIGHT_M)
                state = state.correct(x[0] - pressure, r[0], -pressure / SCALE_HEIGHT_M, 0)
        except (ValueError, ArithmeticError):
            return False
        self.state = state
        self._last[name] = sample.sequence_number, t
        return True

