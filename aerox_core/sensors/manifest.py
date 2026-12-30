"""Part 2 rates and lightweight modelling assumptions, in simulation seconds."""
from __future__ import annotations

from dataclasses import dataclass, field
from math import isfinite

from .camera import RANGE_STD_M


@dataclass(frozen=True)
class SensorSpec:
    sensor_id: str
    rate_hz: int
    rate_bounds_hz: tuple[int, int]
    frame_id: str
    latency_s: float
    channels: tuple[str, ...]
    noise_std: tuple[float, ...]
    jitter_s: float = 0.0005
    dropout_probability: float = 0.0

    def __post_init__(self) -> None:
        low, high = self.rate_bounds_hz
        if not isinstance(self.rate_hz, int) or not 0 < low <= self.rate_hz <= high:
            raise ValueError("sensor rate outside manifest bounds")
        if (len(self.noise_std) != len(self.channels)
                or not all(isfinite(x) and x >= 0 for x in (*self.noise_std, self.latency_s))
                or not 0 <= self.jitter_s < 1 / self.rate_hz
                or not 0 <= self.dropout_probability <= 1):
            raise ValueError("invalid sensor noise or timing")


# DESIGN ASSUMPTION. Cameras carry RGB8 images separately from numeric channels.
# RPM travels with the electrical stream, preserving the PDF's 14 physical sources.
MANIFEST = (
    SensorSpec("gnss", 10, (5, 10), "ENU", 0.060,
               ("east_m", "north_m", "up_m", "ve_m_s", "vn_m_s", "vu_m_s"),
               (0.8, 0.8, 1.2, 0.08, 0.08, 0.12)),
    SensorSpec("imu", 200, (200, 400), "body", 0.002,
               ("ax_m_s2", "ay_m_s2", "az_m_s2", "p_rad_s", "q_rad_s", "r_rad_s"),
               (0.04, 0.04, 0.04, 0.003, 0.003, 0.003)),
    SensorSpec("barometer", 25, (20, 50), "ENU", 0.015, ("pressure_pa",), (3.6,)),
    SensorSpec("magnetometer", 25, (20, 50), "body", 0.008,
               ("bx_uT", "by_uT", "bz_uT"), (0.15,) * 3),
    SensorSpec("front_camera", 15, (15, 30), "front_optical", 0.035, (), ()),
    SensorSpec("belly_camera", 20, (15, 30), "belly_optical", 0.030, (), ()),
    SensorSpec("rangefinder", 40, (20, 50), "nadir", 0.010, ("range_m",), (RANGE_STD_M,)),
    SensorSpec("depth", 10, (10, 20), "front_optical", 0.020,
               ("left_m", "centre_m", "right_m"), (0.03,) * 3),
    SensorSpec("battery_vi", 10, (10, 20), "body", 0.010,
               ("voltage", "current", "soc", "health", "fl_rpm", "fr_rpm", "rr_rpm", "rl_rpm"),
               (0.05, 0.2, 0.002, 0.002, 4.0, 4.0, 4.0, 4.0)),
    SensorSpec("battery_temp", 2, (1, 2), "body", 0.050, ("temp_c",), (0.5,)),
    SensorSpec("load_cell", 10, (5, 10), "bay", 0.025, ("payload_mass",), (0.005,)),
    SensorSpec("lid", 10, (10, 10), "bay", 0.005, ("lid_closed", "latch_locked"), (0.0, 0.0)),
    SensorSpec("parcel_temp", 1, (1, 1), "bay", 0.050, ("parcel_temp_c",), (0.3,)),
    SensorSpec("link_monitor", 10, (5, 10), "radio", 0.010,
               ("rssi_dbm", "latency_s"), (1.0, 0.003)),
)


@dataclass(frozen=True)
class RemoteIDStub:
    """In-memory status only. No radio, identification payload or network I/O."""

    timestamp: float
    sequence_number: int
    status: str = field(default="SIM_ONLY_NO_RF", init=False)
    rf_broadcast: bool = field(default=False, init=False)
    real_hardware_required: bool = field(default=True, init=False)

    @property
    def received_at(self) -> float:
        return self.timestamp
