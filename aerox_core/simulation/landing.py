"""Closed-loop simulated visual approach and fictional passive charging pad."""
from dataclasses import dataclass, field
import math

from aerox_core.models.config import DEFAULT
from aerox_core.models.physics import QuadrotorState
from aerox_core.sensors.camera import landing_observation


@dataclass
class PadApproach:
    centre: tuple[float, float]
    seed: int
    blocked: bool = False
    visibility: float = 1.0
    observations: list[dict] = field(default_factory=list, init=False)
    last_solution: tuple[float, float, float] | None = field(default=None, init=False)
    first_frame: bytes | None = field(default=None, init=False)

    def __call__(self, now: float, aircraft: QuadrotorState):
        # 1/0.06 Hz at 50 Hz simulation. Never reuse an invalid observation.
        if self.observations and now - self.observations[-1]["time_s"] < 0.05:
            return self.last_solution
        x, y, z = aircraft.position_m
        # Stabilised, north-up belly camera, mounted 12 cm above skid contact.
        obs = landing_observation(self.centre[0] - x, self.centre[1] - y, z + 0.12,
                                  blocked=self.blocked, visibility=self.visibility,
                                  seed=self.seed + len(self.observations), timestamp=now)
        if obs.frame and self.first_frame is None:
            self.first_frame = obs.frame.rgb
        self.observations.append(dict(time_s=now, range_m=obs.range_m, offset_m=obs.offset_m,
                                      blocked=obs.blocked, valid=obs.valid))
        if obs.blocked or not obs.valid:
            self.last_solution = None
            return None
        east, north = obs.offset_m
        aligned = math.hypot(east, north) <= min(0.08, DEFAULT.safety.pad_radius_m / 2)
        # Hold height until the measured offset is small, then flare over the pad.
        self.last_solution = (x + east, y + north, 0.0 if aligned else z)
        return self.last_solution

    def error(self, position):
        return math.dist(self.centre, position[:2])

    def seated(self, state: QuadrotorState) -> bool:
        return (bool(self.observations) and self.last_solution is not None and not self.blocked
                and state.position_m[2] == 0 and self.error(state.position_m) <= DEFAULT.safety.pad_radius_m
                and all(rpm == 0 for rpm in state.rotor_speed_rad_s))


def dock_status(pad: PadApproach, state: QuadrotorState, *, battery_temp_c: float = 25.0,
                contact: bool = True, latch_locked: bool = True) -> dict:
    """ESP32/BMS stub. A reservation alone cannot energise simulated contacts."""
    seated = pad.seated(state)
    enabled = seated and contact is True and latch_locked is True and 5 <= battery_temp_c <= 45
    return {"pad_id": "PAD_A", "fictional": True, "aligned": seated,
            "contact": seated and contact is True, "bms_enabled": enabled,
            "battery_temp_c": battery_temp_c, "status": "CHARGING" if enabled else "FAULT"}
