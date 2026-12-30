"""Thread-safe, in-memory mission assignment registry.

The registry serializes claims and lifecycle updates under one lock. Idempotency
keys identify a logical claim: replaying the same key and request returns the
original record, while reusing a key for a different request fails closed.
Terminal records are retained for deterministic replay; only active ownership
indexes are released when a mission reaches a terminal lifecycle state.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from hashlib import sha256
from threading import RLock

from .lifecycle import MissionState, transition as lifecycle_transition


_TERMINAL_STATES = frozenset(
    {MissionState.COMPLETED, MissionState.ABORTED, MissionState.FAILED}
)


class AssignmentConflict(RuntimeError):
    """A drone or job already has an active assignment."""


@dataclass(frozen=True)
class Assignment:
    assignment_id: str
    drone_id: str
    job_id: str
    idempotency_key: str
    state: MissionState = MissionState.ASSIGNED

    @property
    def active(self) -> bool:
        return self.state not in _TERMINAL_STATES


class AssignmentRegistry:
    """Atomic assignment claims and validated mission state transitions.

    This registry is process-local and in-memory. It guarantees concurrency
    safety within one Python process; it does not provide persistence or
    coordination between processes.
    """

    def __init__(self) -> None:
        self._lock = RLock()
        self._records: dict[str, Assignment] = {}
        self._idempotency: dict[str, tuple[str, str, str]] = {}
        self._active_by_drone: dict[str, str] = {}
        self._active_by_job: dict[str, str] = {}

    @staticmethod
    def _required_text(value: str, field: str) -> str:
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"{field} must be a non-empty string")
        if value != value.strip():
            raise ValueError(f"{field} must not have surrounding whitespace")
        return value

    def claim(self, drone_id: str, job_id: str, idempotency_key: str) -> Assignment:
        """Claim one job for one drone, replaying identical requests safely."""
        drone_id = self._required_text(drone_id, "drone_id")
        job_id = self._required_text(job_id, "job_id")
        idempotency_key = self._required_text(idempotency_key, "idempotency_key")

        with self._lock:
            prior = self._idempotency.get(idempotency_key)
            if prior is not None:
                prior_drone, prior_job, assignment_id = prior
                if (prior_drone, prior_job) != (drone_id, job_id):
                    raise ValueError("idempotency key was already used for another claim")
                return self._records[assignment_id]

            owner = self._active_by_drone.get(drone_id)
            if owner is not None:
                raise AssignmentConflict(
                    f"drone {drone_id!r} already owns active assignment {owner!r}"
                )
            owner = self._active_by_job.get(job_id)
            if owner is not None:
                raise AssignmentConflict(
                    f"job {job_id!r} already has active assignment {owner!r}"
                )

            # Stable across process restarts for the same idempotency key. The
            # key itself is not embedded in the public assignment identifier.
            assignment_id = "asg_" + sha256(idempotency_key.encode("utf-8")).hexdigest()
            record = Assignment(assignment_id, drone_id, job_id, idempotency_key)
            self._records[assignment_id] = record
            self._idempotency[idempotency_key] = (drone_id, job_id, assignment_id)
            self._active_by_drone[drone_id] = assignment_id
            self._active_by_job[job_id] = assignment_id
            return record

    def transition(self, assignment_id: str, target: MissionState) -> Assignment:
        """Apply exactly one existing lifecycle transition or change nothing."""
        assignment_id = self._required_text(assignment_id, "assignment_id")
        if not isinstance(target, MissionState):
            raise ValueError("target must be a MissionState")
        with self._lock:
            current = self._records.get(assignment_id)
            if current is None:
                raise KeyError(f"unknown assignment {assignment_id!r}")
            next_state = lifecycle_transition(current.state, target)
            updated = replace(current, state=next_state)
            self._records[assignment_id] = updated
            if next_state in _TERMINAL_STATES:
                self._active_by_drone.pop(current.drone_id, None)
                self._active_by_job.pop(current.job_id, None)
            return updated

    def release(self, assignment_id: str) -> Assignment:
        """Return a terminal assignment; active assignments cannot be released.

        Terminal transition automatically frees drone/job ownership. This
        method is an explicit, idempotent acknowledgement for callers that
        need a release operation; it does not invent a lifecycle transition.
        """
        assignment_id = self._required_text(assignment_id, "assignment_id")
        with self._lock:
            record = self._records.get(assignment_id)
            if record is None:
                raise KeyError(f"unknown assignment {assignment_id!r}")
            if record.state not in _TERMINAL_STATES:
                raise ValueError("assignment can only be released after a terminal state")
            return record

    def get(self, assignment_id: str) -> Assignment:
        """Return the current immutable assignment snapshot."""
        assignment_id = self._required_text(assignment_id, "assignment_id")
        with self._lock:
            try:
                return self._records[assignment_id]
            except KeyError:
                raise KeyError(f"unknown assignment {assignment_id!r}") from None

    def active_assignments(self) -> tuple[Assignment, ...]:
        """Return active assignments in deterministic assignment-ID order."""
        with self._lock:
            records = (self._records[item] for item in self._active_by_job.values())
            return tuple(sorted(records, key=lambda item: item.assignment_id))
