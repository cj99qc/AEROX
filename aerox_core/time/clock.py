"""Clock abstractions prevent wall-clock leakage into simulation logic."""

from __future__ import annotations

from abc import ABC, abstractmethod
from sys import float_info
import time

CLOCK_DOMAINS = ("simulation", "monotonic")


def seconds(value: float, name: str) -> float:
    """Require a non-negative finite timestamp or duration, without coercing text."""
    if type(value) not in (int, float) or not 0 <= value <= float_info.max:
        raise ValueError(f"{name} must be finite non-negative seconds")
    return float(value)


class Clock(ABC):
    domain = "unknown"

    @abstractmethod
    def now(self) -> float: ...


class SimulationClock(Clock):
    """Explicitly advanced seconds from a simulation epoch, including pauses."""

    domain = "simulation"

    def __init__(self, initial_s: float = 0.0) -> None:
        self._time = seconds(initial_s, "initial_s")

    def now(self) -> float:
        return self._time

    def advance(self, dt_s: float) -> float:
        # Validate the sum before committing so overflow cannot poison the clock.
        self._time = seconds(self._time + seconds(dt_s, "dt_s"), "simulation time")
        return self._time


class MonotonicClock(Clock):
    """Local elapsed-time reference. Never compare readings across clock origins."""

    domain = "monotonic"

    def now(self) -> float:
        return time.monotonic()

