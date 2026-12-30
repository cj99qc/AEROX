"""Validated, deterministic dispatch with immutable and JSON-safe audit data."""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
from types import MappingProxyType
from typing import Any, Mapping


@dataclass(frozen=True)
class DroneCandidate:
    drone_id: str
    predicted_energy_wh: float
    arrival_time_s: float
    available: bool = True
    maintenance_state: str = "READY"
    payload_feasible: bool = True
    weather_ok: bool = True
    charging_available: bool = True
    valid_telemetry: bool = True
    blocking_fault: bool = False
    predicted_cost: float | None = None
    route_feasible: bool = True
    reserve_feasible: bool = True


@dataclass(frozen=True)
class CandidateSnapshot:
    """Immutable value snapshot of caller-provided candidate fields."""

    drone_id: str
    predicted_energy_wh: float
    arrival_time_s: float
    available: bool
    maintenance_state: str
    payload_feasible: bool
    weather_ok: bool
    charging_available: bool
    valid_telemetry: bool
    blocking_fault: bool
    predicted_cost: float | None
    route_feasible: bool
    reserve_feasible: bool

    def to_dict(self) -> dict[str, Any]:
        return {
            "drone_id": self.drone_id,
            "predicted_energy_wh": self.predicted_energy_wh,
            "arrival_time_s": self.arrival_time_s,
            "available": self.available,
            "maintenance_state": self.maintenance_state,
            "payload_feasible": self.payload_feasible,
            "weather_ok": self.weather_ok,
            "charging_available": self.charging_available,
            "valid_telemetry": self.valid_telemetry,
            "blocking_fault": self.blocking_fault,
            "predicted_cost": self.predicted_cost,
            "route_feasible": self.route_feasible,
            "reserve_feasible": self.reserve_feasible,
        }


@dataclass(frozen=True)
class CandidateOutcome:
    drone_id: str
    eligible: bool
    reasons: tuple[str, ...]
    score_components: tuple[tuple[str, float | None], ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "drone_id": self.drone_id,
            "eligible": self.eligible,
            "reasons": list(self.reasons),
            "score_components": dict(self.score_components),
        }


@dataclass(frozen=True)
class DispatchDecision:
    # The first five fields retain the legacy decision API.
    selected_drone: str | None
    eligible_drones: tuple[str, ...]
    rejected_drones: Mapping[str, str]
    predicted_energy_wh: float | None
    explanation: str
    candidate_outcomes: tuple[CandidateOutcome, ...] = ()
    input_snapshot: tuple[CandidateSnapshot, ...] = ()
    queue_disposition: str = "QUEUED_NO_ELIGIBLE_DRONE"
    score_order: tuple[str, ...] = ("predicted_energy_wh", "arrival_time_s", "predicted_cost", "drone_id")

    def __post_init__(self) -> None:
        # Keep the legacy mapping lookup API while preventing post-decision edits.
        object.__setattr__(self, "rejected_drones", MappingProxyType(dict(self.rejected_drones)))

    def to_audit_dict(self) -> dict[str, Any]:
        """Return a strict-JSON-compatible audit record with no live input refs."""
        return {
            "selected_drone": self.selected_drone,
            "eligible_drones": list(self.eligible_drones),
            "rejected_drones": dict(self.rejected_drones),
            "predicted_energy_wh": self.predicted_energy_wh,
            "explanation": self.explanation,
            "candidate_outcomes": [outcome.to_dict() for outcome in self.candidate_outcomes],
            "input_snapshot": [candidate.to_dict() for candidate in self.input_snapshot],
            "queue_disposition": self.queue_disposition,
            "score_order": list(self.score_order),
        }

    def to_json(self) -> str:
        return json.dumps(self.to_audit_dict(), allow_nan=False, sort_keys=True, separators=(",", ":"))


def _finite_nonnegative(value: object) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value >= 0


def _validate_candidate(candidate: DroneCandidate) -> None:
    if not isinstance(candidate.drone_id, str) or not candidate.drone_id.strip():
        raise ValueError("drone_id must be a non-empty string")
    if not _finite_nonnegative(candidate.predicted_energy_wh):
        raise ValueError(f"{candidate.drone_id}: predicted_energy_wh must be finite and >= 0")
    if not _finite_nonnegative(candidate.arrival_time_s):
        raise ValueError(f"{candidate.drone_id}: arrival_time_s must be finite and >= 0")
    if candidate.predicted_cost is not None and not _finite_nonnegative(candidate.predicted_cost):
        raise ValueError(f"{candidate.drone_id}: predicted_cost must be finite and >= 0 when supplied")
    bool_fields = ("available", "payload_feasible", "weather_ok", "charging_available", "valid_telemetry",
                   "blocking_fault", "route_feasible", "reserve_feasible")
    if any(type(getattr(candidate, name)) is not bool for name in bool_fields):
        raise ValueError(f"{candidate.drone_id}: eligibility fields must be booleans")
    if not isinstance(candidate.maintenance_state, str) or not candidate.maintenance_state:
        raise ValueError(f"{candidate.drone_id}: maintenance_state must be a non-empty string")


def _snapshot(candidate: DroneCandidate) -> CandidateSnapshot:
    return CandidateSnapshot(**{name: getattr(candidate, name) for name in CandidateSnapshot.__dataclass_fields__})


def dispatch(candidates: tuple[DroneCandidate, ...]) -> DispatchDecision:
    """Apply hard gates, then select by energy, ETA, supplied cost, and ID.

    Cost is only a tie-breaker after equal energy and ETA, and only affects
    ordering when at least one eligible candidate supplied a cost. Candidates
    without cost sort after candidates with cost for that tie. No monetary
    assumptions or implicit costs are introduced.
    """
    if not isinstance(candidates, tuple):
        raise ValueError("candidates must be a tuple")
    for candidate in candidates:
        if not isinstance(candidate, DroneCandidate):
            raise ValueError("every candidate must be a DroneCandidate")
        _validate_candidate(candidate)
    ids = [candidate.drone_id for candidate in candidates]
    if len(ids) != len(set(ids)):
        raise ValueError("drone_id values must be unique within a dispatch request")

    snapshot = tuple(_snapshot(candidate) for candidate in candidates)
    outcomes: list[CandidateOutcome] = []
    eligible: list[DroneCandidate] = []
    checks = (
        ("available", lambda c: c.available, "unavailable"),
        ("maintenance", lambda c: c.maintenance_state == "READY", "maintenance not READY"),
        ("payload", lambda c: c.payload_feasible, "payload infeasible"),
        ("weather", lambda c: c.weather_ok, "weather ineligible"),
        ("charging", lambda c: c.charging_available, "charger unavailable"),
        ("telemetry", lambda c: c.valid_telemetry, "invalid telemetry"),
        ("fault", lambda c: not c.blocking_fault, "blocking fault"),
        ("route", lambda c: c.route_feasible, "route infeasible"),
        ("reserve", lambda c: c.reserve_feasible, "energy reserve infeasible"),
    )
    for candidate in candidates:
        reasons = tuple(reason for _, predicate, reason in checks if not predicate(candidate))
        if not reasons:
            eligible.append(candidate)
        components = (("energy_wh", float(candidate.predicted_energy_wh)),
                      ("eta_s", float(candidate.arrival_time_s)),
                      ("cost", None if candidate.predicted_cost is None else float(candidate.predicted_cost)))
        outcomes.append(CandidateOutcome(candidate.drone_id, not reasons, reasons, components))

    if not eligible:
        rejected = {outcome.drone_id: "; ".join(outcome.reasons) for outcome in outcomes}
        return DispatchDecision(None, (), rejected, None, "dispatch deferred: no eligible drone",
                                tuple(outcomes), snapshot, "QUEUED_NO_ELIGIBLE_DRONE")

    cost_is_active = any(candidate.predicted_cost is not None for candidate in eligible)
    def key(candidate: DroneCandidate) -> tuple[object, ...]:
        cost_key: tuple[object, ...] = ()
        if cost_is_active:
            cost_key = (candidate.predicted_cost is None, candidate.predicted_cost if candidate.predicted_cost is not None else 0.0)
        return (candidate.predicted_energy_wh, candidate.arrival_time_s, *cost_key, candidate.drone_id)

    selected = min(eligible, key=key)
    rejected = {outcome.drone_id: "; ".join(outcome.reasons) for outcome in outcomes if not outcome.eligible}
    order = ("energy_wh", "eta_s", "cost_if_supplied", "drone_id")
    return DispatchDecision(selected.drone_id, tuple(candidate.drone_id for candidate in eligible), rejected,
                            float(selected.predicted_energy_wh),
                            "selected eligible drone by energy, ETA, optional supplied cost, then drone ID",
                            tuple(outcomes), snapshot, "CLAIM_SELECTED_DRONE", order)
