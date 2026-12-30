"""CPU fleet-level common-frame separation and deterministic give-way baseline."""

from __future__ import annotations

from dataclasses import dataclass
import math
from itertools import combinations

from .separation import DroneTrack, Vector3, separation_guard


@dataclass(frozen=True)
class PairAssessment:
    drone_a: str
    drone_b: str
    action: str
    current_distance_m: float | None
    predicted_min_distance_m: float | None
    give_way_drone: str | None
    reason: str


@dataclass(frozen=True)
class FleetSeparationResult:
    actions: dict[str, str]
    velocity_commands_enu_m_s: dict[str, Vector3]
    pair_assessments: tuple[PairAssessment, ...]


def coordinate_separation(
    tracks: tuple[DroneTrack, ...] | list[DroneTrack],
    *,
    now_s: float,
    minimum_separation_m: float,
    max_track_age_s: float = 0.5,
    lookahead_s: float = 5.0,
) -> FleetSeparationResult:
    """Assess every pair and hold the higher-ID drone in each conflict.

    Inputs must use one common coordinate frame. Track timestamps are aligned
    by ``separation_guard``. Missing-quality data causes affected aircraft to
    hold; frame inconsistency causes the whole fleet to hold. The result is a
    simulation decision only and does not send vehicle commands.
    """
    tracks = tuple(tracks)
    if not math.isfinite(now_s):
        raise ValueError("now_s must be finite")
    if len({track.drone_id for track in tracks}) != len(tracks):
        raise ValueError("drone IDs must be unique")

    actions = {track.drone_id: "CLEAR" for track in tracks}
    commands = {track.drone_id: track.velocity_enu_m_s for track in tracks}
    frames = {track.frame_id for track in tracks}
    if len(frames) > 1:
        for drone_id in actions:
            actions[drone_id] = "CONSERVATIVE_HOLD"
            commands[drone_id] = (0.0, 0.0, 0.0)
        return FleetSeparationResult(actions, commands, tuple(
            PairAssessment(a.drone_id, b.drone_id, "CONSERVATIVE_HOLD", None,
                           None, None, "fleet tracks do not share a common frame")
            for a, b in combinations(tracks, 2)
        ))

    assessments = []
    for a, b in combinations(sorted(tracks, key=lambda item: item.drone_id), 2):
        guard = separation_guard(
            a, b, now_s=now_s, minimum_separation_m=minimum_separation_m,
            max_track_age_s=max_track_age_s, lookahead_s=lookahead_s,
        )
        give_way = None
        if guard.action == "YIELD_HOLD":
            give_way = max(a.drone_id, b.drone_id)
            actions[give_way] = "YIELD_HOLD"
            commands[give_way] = (0.0, 0.0, 0.0)
        elif guard.action == "CONSERVATIVE_HOLD":
            actions[a.drone_id] = "CONSERVATIVE_HOLD"
            actions[b.drone_id] = "CONSERVATIVE_HOLD"
            commands[a.drone_id] = (0.0, 0.0, 0.0)
            commands[b.drone_id] = (0.0, 0.0, 0.0)
        assessments.append(PairAssessment(
            a.drone_id, b.drone_id, guard.action, guard.current_distance_m,
            guard.predicted_min_distance_m, give_way, guard.reason,
        ))

    return FleetSeparationResult(actions, commands, tuple(assessments))
