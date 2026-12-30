"""Streaming deterministic checks and two offline advisory comparisons."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from statistics import fmean
from typing import Iterable

from aerox_core.contracts import FaultFlags
from aerox_core.models.config import DEFAULT

from .fault_signals import FAULT_BITS, Signals, fault_flags
from .faults import FaultCategory as Fault


RESERVE = DEFAULT.reserve_fraction
HEARTBEAT_TIMEOUT_S = 0.5
FREEZE_S = 0.4


@dataclass(frozen=True)
class Detection:
    deterministic: frozenset[Fault]
    residuals: tuple[float, ...]

    @property
    def residual(self) -> frozenset[Fault]:
        return frozenset(f for f, score in zip(FAULT_BITS, self.residuals) if score > 4.5)

    @property
    def fault_flags(self) -> FaultFlags:
        return fault_flags(self.deterministic)


def _spread(values: list[float]) -> float:
    mean = fmean(values)
    return math.sqrt(fmean((x - mean) ** 2 for x in values))


def _sag(s: Signals) -> float:
    return 19.8 + 5.4 * s.soc - 0.04 * s.current_a - s.voltage_v


class SignalMonitor:
    """Each flight has its own monitor. No injected labels or model inputs."""

    def __init__(self) -> None:
        self._window: deque[Signals] = deque()
        self._heartbeat_s: float | None = None

    def update(self, sample: Signals) -> Detection:
        t = sample.timestamp_s
        if self._window and t <= self._window[-1].timestamp_s:
            raise ValueError("timestamps must increase strictly")
        if sample.heartbeat or self._heartbeat_s is None:
            self._heartbeat_s = t
        age = t - self._heartbeat_s
        # A gap is not evidence of a stuck value. Retain a complete time window.
        if self._window and t - self._window[-1].timestamp_s > 0.15:
            self._window.clear()
        self._window.append(sample)
        while len(self._window) > 1 and t - self._window[1].timestamp_s >= FREEZE_S - 1e-9:
            self._window.popleft()
        frozen = False
        quiet = 0.0
        if t - self._window[0].timestamp_s >= FREEZE_S - 1e-9:
            gyro = [s.gyro_rad_s for s in self._window]
            heights = [s.range_m for s in self._window]
            frozen = min(gyro) == max(gyro) or min(heights) == max(heights)
            quiet = max(0, 1 - min(_spread(gyro) / 0.01, _spread(heights) / 0.02))

        sag = _sag(sample)
        growing_drop = sag > 0.5 and sag - _sag(self._window[0]) >= 0.5
        loss = 0.0
        slowest = min(sample.rotors_rad_s)
        if slowest < sample.command_rad_s:
            loss = 1 - (slowest / sample.command_rad_s) ** 2
        missing = sample.gnss_x_m is None
        innovation = 0.0 if missing else abs(sample.gnss_x_m - sample.odometry_x_m)
        wind = abs(sample.crosswind_m_s)
        unsecured = not (sample.lid_closed and sample.latch_locked)

        flags = set()
        if sample.voltage_v <= 19.8 or sample.soc <= RESERVE or sag >= 1 or growing_drop:
            flags.add(Fault.BATTERY_VOLTAGE_SAG)
        if loss >= 0.12 or (loss >= 0.08 and abs(sample.gyro_rad_s) > 0.1):
            flags.add(Fault.MOTOR_ABNORMALITY)
        if missing or innovation > 5 or sample.hdop >= 3:
            flags.add(Fault.GNSS_DEGRADATION)
        if frozen:
            flags.add(Fault.SENSOR_FAILURE)
        wind_limit = DEFAULT.safety.max_wind_m_s
        if wind > wind_limit or (wind > 0.75 * wind_limit and abs(sample.roll_rad) > 0.22):
            flags.add(Fault.WIND_DISTURBANCE)
        if age >= HEARTBEAT_TIMEOUT_S - 1e-9:
            flags.add(Fault.COMMUNICATION_LOSS)
        if unsecured:
            flags.add(Fault.COMPARTMENT_LID_FAULT)

        # Positive deviations in assumed noise units or scaled discrete evidence.
        scores = (
            max(0, sag) / 0.05, loss / 0.008,
            10.0 if missing else max(innovation / 0.56, (sample.hdop - 1) * 2),
            quiet * 5, wind / 1.4, age / 0.05, 6.0 * unsecured,
        )
        return Detection(frozenset(flags), scores)


def _dot(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return sum(x * y for x, y in zip(a, b))


@dataclass(frozen=True)
class ResidualAutoencoder:
    """Experimental rank-one linear autoencoder, trained by PCA on clean data."""

    mean: tuple[float, ...]
    axis: tuple[float, ...]
    limits: tuple[float, ...]

    @classmethod
    def fit(cls, clean: Iterable[tuple[float, ...]]) -> ResidualAutoencoder:
        rows = list(clean)
        if not rows or any(len(row) != len(FAULT_BITS) for row in rows):
            raise ValueError("expected clean seven-channel residual vectors")
        mean = tuple(map(fmean, zip(*rows)))
        centered = [tuple(x - m for x, m in zip(row, mean)) for row in rows]
        columns = list(zip(*centered))
        scatter = [tuple(_dot(a, b) for b in columns) for a in columns]
        axis = (1.0,) * len(mean)
        for _ in range(40):  # power iteration on X^T X
            axis = tuple(_dot(row, axis) for row in scatter)
            length = math.hypot(*axis)
            if length == 0:
                raise ValueError("no variation in clean calibration data")
            axis = tuple(x / length for x in axis)
        model = cls(mean, axis, ())
        errors = [model.errors(row) for row in rows]
        # Empirical upper tail with a minimum margin for binary/constant inputs.
        limits = tuple(max(1.0, sorted(col)[int(0.999 * len(rows))]) for col in zip(*errors))
        return cls(mean, axis, limits)

    def errors(self, row: tuple[float, ...]) -> tuple[float, ...]:
        centered = tuple(x - m for x, m in zip(row, self.mean))
        code = _dot(centered, self.axis)
        return tuple(abs(x - code * a) for x, a in zip(centered, self.axis))

    def predict(self, row: tuple[float, ...]) -> frozenset[Fault]:
        return frozenset(f for f, e, limit in zip(FAULT_BITS, self.errors(row), self.limits)
                         if e > limit)
