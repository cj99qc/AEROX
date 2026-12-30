"""Seeded, paired clean and faulty telemetry for the Part 5 simulation."""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Collection, Iterator

from aerox_core.contracts import FAULT_BITS as WIRE_BITS, FaultFlags
from aerox_core.models.config import DEFAULT

from .faults import FaultCategory as Fault


# Translate the legacy category names to the shared page 6 wire labels.
LABELS = {
    Fault.BATTERY_VOLTAGE_SAG: "sag",
    Fault.MOTOR_ABNORMALITY: "motor",
    Fault.GNSS_DEGRADATION: "gps",
    Fault.SENSOR_FAILURE: "sensor",
    Fault.WIND_DISTURBANCE: "gust",
    Fault.COMMUNICATION_LOSS: "link",
    Fault.COMPARTMENT_LID_FAULT: "lid",
}
FAULT_BITS = {f: WIRE_BITS[label] for f, label in LABELS.items()}


def fault_flags(faults: Collection[Fault]) -> FaultFlags:
    return FaultFlags.from_labels(label for f, label in LABELS.items() if f in faults)


MODES = {
    Fault.BATTERY_VOLTAGE_SAG: ("load", "cold"),
    Fault.MOTOR_ABNORMALITY: ("drag",),
    Fault.GNSS_DEGRADATION: ("jump", "dropout", "hdop"),
    Fault.SENSOR_FAILURE: ("imu", "range"),
    Fault.WIND_DISTURBANCE: ("gust",),
    Fault.COMMUNICATION_LOSS: ("silence",),
    Fault.COMPARTMENT_LID_FAULT: ("open", "unlatched"),
}


@dataclass(frozen=True)
class Injection:
    category: Fault
    start_s: float
    end_s: float
    mode: str = ""
    thrust_loss: float = 0.35

    def __post_init__(self) -> None:
        if not isinstance(self.category, Fault):
            raise ValueError("injections need a FaultCategory")
        if not (0 <= self.start_s < self.end_s < math.inf):
            raise ValueError("expected a finite, nonempty injection interval")
        if not self.mode:
            object.__setattr__(self, "mode", MODES[self.category][0])
        if self.mode not in MODES[self.category]:
            raise ValueError("unknown injection mode for category")
        if not 0.15 <= self.thrust_loss <= 1:
            raise ValueError("single-rotor thrust loss must be 15–100%")

    def active(self, t: float) -> bool:
        return self.start_s <= t < self.end_s


@dataclass(frozen=True)
class Signals:
    """One 10 Hz monitor snapshot. No scenario, severity or truth fields."""

    timestamp_s: float
    voltage_v: float
    current_a: float
    soc: float
    command_rad_s: float
    rotors_rad_s: tuple[float, ...]
    gyro_rad_s: float
    range_m: float
    gnss_x_m: float | None
    odometry_x_m: float
    hdop: float
    crosswind_m_s: float
    roll_rad: float
    heartbeat: bool
    lid_closed: bool
    latch_locked: bool

    def __post_init__(self) -> None:
        readings = (self.timestamp_s, self.voltage_v, self.current_a, self.soc,
                    self.command_rad_s, *self.rotors_rad_s, self.gyro_rad_s, self.range_m,
                    self.odometry_x_m, self.hdop, self.crosswind_m_s, self.roll_rad)
        if self.gnss_x_m is not None:
            readings += (self.gnss_x_m,)
        if (not all(type(v) in (int, float) and math.isfinite(v) for v in readings)
                or self.timestamp_s < 0):
            raise ValueError("invalid telemetry or timestamp")
        if len(self.rotors_rad_s) != 4 or min(self.command_rad_s, *self.rotors_rad_s) < 0:
            raise ValueError("expected four nonnegative rotor speeds and a command")
        if not 0 <= self.soc <= 1 or self.hdop < 0:
            raise ValueError("invalid battery fraction or HDOP")
        if not all(isinstance(v, bool) for v in (self.heartbeat, self.lid_closed, self.latch_locked)):
            raise ValueError("heartbeat, lid and latch must be boolean")


def signal_stream(seed: int, injections: tuple[Injection, ...] = (), *,
                  duration_s: float = 10.0, prearm: bool = False) -> Iterator[Signals]:
    """Corrupt measurements in [start, end). Draw noise even during dropouts."""
    if type(seed) is not int:
        raise ValueError("an integer flight seed is required")
    if not 0 < duration_s < math.inf:
        raise ValueError("duration must be positive and finite")
    rng = random.Random(seed)
    rotor = rng.randrange(4)
    direction = rng.choice((-1, 1))
    previous = None
    soc = rng.uniform(0.60, 0.75)
    for tick in range(math.ceil(duration_s * 10)):
        t = tick / 10
        active = {event.mode: event for event in injections if event.active(t)}
        current = (1 if prearm else 13 + math.sin(t)) + rng.gauss(0, 0.15)
        resistance = 0.04
        if "load" in active:
            current += 15
            resistance = 0.14
        if "cold" in active:
            resistance = 0.35
        voltage = 19.8 + 5.4 * soc - current * resistance + rng.gauss(0, 0.05)
        command = 0 if prearm else 720 + 10 * math.sin(t)
        speeds = [command * (1 + rng.gauss(0, 0.004)) for _ in range(4)]
        gyro = rng.gauss(0, 0.01)
        if "drag" in active:
            loss = active["drag"].thrust_loss
            speeds[rotor] *= math.sqrt(1 - loss)  # T proportional to omega squared
            gyro += direction * loss
        height = (0.1 if prearm else 2.0) + rng.gauss(0, 0.02)
        if previous is not None:
            if "imu" in active:
                gyro = previous.gyro_rad_s
            if "range" in active:
                height = previous.range_m
        x = 0 if prearm else 3 + 1.5 * t
        gnss = x + rng.gauss(0, 0.55)
        odometry = x + rng.gauss(0, 0.1)
        if "jump" in active:
            gnss += direction * 12
        hdop = 5.0 if "hdop" in active else 1.0
        wind = rng.gauss(0, 1.4) + (direction * 11 if "gust" in active else 0)
        roll = 0.025 * wind + rng.gauss(0, 0.01)
        heartbeat = rng.random() >= 0.02 and "silence" not in active
        previous = Signals(
            t, voltage, current, soc, command, tuple(speeds), gyro, height,
            None if "dropout" in active else gnss, odometry, hdop, wind, roll,
            heartbeat, "open" not in active, "unlatched" not in active,
        )
        yield previous
        soc = max(0.0, soc - current * voltage * 0.1 / (DEFAULT.battery_capacity_wh * 3600))
