"""Deterministic pairwise separation guard independent of AI/learned control."""

from __future__ import annotations

from dataclasses import dataclass
import math


Vector3 = tuple[float, float, float]


@dataclass(frozen=True)
class DroneTrack:
    drone_id: str
    position_enu_m: Vector3
    velocity_enu_m_s: Vector3
    timestamp_s: float
    frame_id: str

    def __post_init__(self) -> None:
        if not isinstance(self.drone_id, str) or not self.drone_id.strip():
            raise ValueError("drone_id must be a non-empty string")
        if not isinstance(self.frame_id, str) or not self.frame_id.strip():
            raise ValueError("frame_id must be a non-empty string")
        if (len(self.position_enu_m) != 3 or len(self.velocity_enu_m_s) != 3
                or not all(math.isfinite(value) for value in
                           (*self.position_enu_m, *self.velocity_enu_m_s,
                            self.timestamp_s))):
            raise ValueError("track vectors and timestamp must be finite 3D values")


@dataclass(frozen=True)
class GuardDecision:
    action: str
    velocity_command_enu_m_s: Vector3
    current_distance_m: float | None
    predicted_min_distance_m: float | None
    reason: str


def separation_guard(
    own: DroneTrack,
    intruder: DroneTrack | None,
    *,
    now_s: float,
    minimum_separation_m: float,
    max_track_age_s: float = 0.5,
    lookahead_s: float = 5.0,
) -> GuardDecision:
    """Return CLEAR, YIELD_HOLD, or conservative HOLD on uncertain telemetry.

    Samples are advanced to ``now_s`` by their own timestamps before a
    constant-velocity closest-approach estimate over a bounded lookahead.
    Missing, future, stale, or mismatched-frame tracks fail closed
    to a zero-velocity command. This helper does not command a vehicle.
    """
    for name, value in (("now_s", now_s), ("minimum_separation_m", minimum_separation_m),
                        ("max_track_age_s", max_track_age_s), ("lookahead_s", lookahead_s)):
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
    if minimum_separation_m <= 0 or max_track_age_s < 0 or lookahead_s < 0:
        raise ValueError("separation must be positive and age/lookahead non-negative")
    if intruder is None:
        return GuardDecision("CONSERVATIVE_HOLD", (0.0, 0.0, 0.0), None, None,
                             "intruder track missing")
    own_age = now_s - own.timestamp_s
    intruder_age = now_s - intruder.timestamp_s
    if (own_age < 0 or intruder_age < 0 or own_age > max_track_age_s
            or intruder_age > max_track_age_s):
        return GuardDecision("CONSERVATIVE_HOLD", (0.0, 0.0, 0.0), None, None,
                             "track stale or timestamp is from the future")
    if own.frame_id != intruder.frame_id:
        return GuardDecision("CONSERVATIVE_HOLD", (0.0, 0.0, 0.0), None, None,
                             "track coordinate frames do not match")

    own_position_now = tuple(p + own_age * v for p, v in
                             zip(own.position_enu_m, own.velocity_enu_m_s))
    intruder_position_now = tuple(p + intruder_age * v for p, v in
                                  zip(intruder.position_enu_m,
                                      intruder.velocity_enu_m_s))
    relative_position = tuple(b - a for a, b in zip(own_position_now,
                                                      intruder_position_now))
    relative_velocity = tuple(b - a for a, b in zip(own.velocity_enu_m_s,
                                                      intruder.velocity_enu_m_s))
    current = math.sqrt(math.fsum(value * value for value in relative_position))
    speed_sq = math.fsum(value * value for value in relative_velocity)
    closest_time = 0.0 if speed_sq == 0 else max(
        0.0, min(lookahead_s,
                 -math.fsum(p * v for p, v in zip(relative_position,
                                                  relative_velocity)) / speed_sq))
    closest = tuple(p + closest_time * v
                    for p, v in zip(relative_position, relative_velocity))
    predicted = math.sqrt(math.fsum(value * value for value in closest))
    if current < minimum_separation_m or predicted < minimum_separation_m:
        return GuardDecision("YIELD_HOLD", (0.0, 0.0, 0.0), current, predicted,
                             "current or predicted separation is below the minimum")
    return GuardDecision("CLEAR", own.velocity_enu_m_s, current, predicted,
                         "tracks remain outside the separation threshold")
