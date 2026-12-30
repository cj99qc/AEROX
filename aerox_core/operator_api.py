"""SQLite event log and trusted application boundary for the CPU simulator.

Local code can supply a Principal directly. The HTTP adapter must derive one
from a bearer token on every request. Stop records have no aircraft authority.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import hashlib
import json
from pathlib import Path
import secrets
import sqlite3
import threading
import time
from typing import Any, Mapping
from weakref import WeakValueDictionary

from aerox_core.chargenet import ChargeNetSite
from aerox_core.contracts import MissionEnvelope
from aerox_core.fleet.dispatch import DispatchDecision
from aerox_core.operator_charging import charging_summary


class AuthenticationError(PermissionError):
    """Missing, expired, revoked or unrecognized credential."""


class AuthorizationError(PermissionError):
    """The trusted principal lacks the required role or customer scope."""


class IdempotencyConflict(ValueError):
    """An idempotency key was reused for a different request."""


class Role(str, Enum):
    CUSTOMER = "customer"
    OPERATOR = "operator"
    ADMIN = "admin"


@dataclass(frozen=True)
class Principal:
    """Trusted identity/role context; this class does not authenticate users."""

    principal_id: str
    role: Role
    customer_id: str | None = None

    def __post_init__(self) -> None:
        _identifier(self.principal_id, "principal_id")
        if not isinstance(self.role, Role):
            raise ValueError("role must be a Role")
        if self.role is Role.CUSTOMER:
            _identifier(self.customer_id, "customer_id")
        elif self.customer_id is not None:
            _identifier(self.customer_id, "customer_id")


@dataclass(frozen=True)
class MissionEvent:
    """Immutable view of one event; ``payload_json`` is canonical strict JSON."""

    schema_version: int
    sequence: int
    event_type: str
    customer_id: str | None
    actor_id: str
    payload_json: str

    @property
    def payload(self) -> dict[str, Any]:
        """Return a fresh decoded object so callers cannot mutate the log."""
        return json.loads(self.payload_json)

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": self.schema_version,
            "sequence": self.sequence,
            "event_type": self.event_type,
            "customer_id": self.customer_id,
            "actor_id": self.actor_id,
            "payload": self.payload,
        }

    def to_json(self) -> str:
        return _json(self.to_dict())


def _identifier(value: object, name: str) -> str:
    if not isinstance(value, str) or not value or value.strip() != value:
        raise ValueError(f"{name} must be a non-empty string without outer whitespace")
    return value


def _json(value: Any) -> str:
    try:
        return json.dumps(value, allow_nan=False, sort_keys=True, separators=(",", ":"))
    except (TypeError, ValueError) as exc:
        raise ValueError(f"event data must be strict JSON: {exc}") from exc


class OperatorService:
    """Pass a SQLite path for persistence. The default isolates in-memory runs."""

    EVENT_SCHEMA_VERSION = 1
    MAX_REPLAY_LIMIT = 1000

    def __init__(self, database_path: str | Path = ":memory:") -> None:
        self._lock = threading.RLock()
        self._db = sqlite3.connect(database_path, check_same_thread=False)
        # Preserve object identity for in-process retries without retaining history.
        self._stops: WeakValueDictionary[int, MissionEvent] = WeakValueDictionary()
        self._db.executescript("""
            CREATE TABLE IF NOT EXISTS operator_events (
                sequence INTEGER PRIMARY KEY,
                schema_version INTEGER NOT NULL,
                event_type TEXT NOT NULL,
                customer_id TEXT,
                actor_id TEXT NOT NULL,
                payload_json TEXT NOT NULL,
                command_id TEXT,
                recorded_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,
                UNIQUE(actor_id, command_id)
            );
            CREATE INDEX IF NOT EXISTS operator_scope
                ON operator_events(customer_id, sequence);
            CREATE INDEX IF NOT EXISTS operator_kind
                ON operator_events(event_type, sequence);
            CREATE TABLE IF NOT EXISTS operator_credentials (
                digest BLOB PRIMARY KEY,
                principal_id TEXT NOT NULL,
                role TEXT NOT NULL,
                customer_id TEXT,
                expires_at INTEGER NOT NULL
            );
        """)

    def close(self) -> None:
        with self._lock:
            self._db.close()

    def __enter__(self) -> OperatorService:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def issue_token(self, principal: Principal, *, ttl_s: int = 28800) -> str:
        """Local provisioning only. Return a random credential once, store its digest."""
        self._require(principal, *Role)
        if type(ttl_s) is not int or not 1 <= ttl_s <= 86400:
            raise ValueError("ttl_s must be between 1 and 86400")
        token = secrets.token_urlsafe(32)
        with self._lock, self._db:
            self._db.execute(
                "INSERT INTO operator_credentials VALUES (?, ?, ?, ?, ?)",
                (hashlib.sha256(token.encode()).digest(), principal.principal_id,
                 principal.role.value, principal.customer_id, int(time.time()) + ttl_s),
            )
        return token

    def authenticate(self, token: str) -> Principal:
        """Use wall time only for credential expiry, independent of paused simulation."""
        if not isinstance(token, str) or len(token) != 43 or not token.isascii():
            raise AuthenticationError("invalid credential")
        with self._lock:
            row = self._db.execute(
                "SELECT principal_id, role, customer_id FROM operator_credentials "
                "WHERE digest = ? AND expires_at > ?",
                (hashlib.sha256(token.encode()).digest(), int(time.time())),
            ).fetchone()
        if row is None:
            raise AuthenticationError("invalid credential")
        return Principal(row[0], Role(row[1]), row[2])

    def revoke_tokens(self, principal_id: str) -> int:
        """Local administrative operation. Invalidate all tokens for one subject."""
        with self._lock, self._db:
            return self._db.execute(
                "DELETE FROM operator_credentials WHERE principal_id = ?",
                (_identifier(principal_id, "principal_id"),),
            ).rowcount

    @staticmethod
    def _require(principal: Principal, *roles: Role) -> None:
        if not isinstance(principal, Principal):
            raise AuthorizationError("a trusted Principal context is required")
        if principal.role not in roles:
            raise AuthorizationError("principal role is not authorized")

    _SELECT = ("SELECT schema_version, sequence, event_type, customer_id, actor_id, "
               "payload_json FROM operator_events ")

    def _append(self, principal: Principal, event_type: str, customer_id: str | None,
                payload: Mapping[str, Any], command_id: str | None = None) -> MissionEvent:
        payload_json = _json(dict(payload))
        actor = principal.principal_id
        with self._lock, self._db:
            # Key and event commit together. NULL command IDs permit regular telemetry.
            inserted = self._db.execute(
                "INSERT INTO operator_events "
                "(schema_version, event_type, customer_id, actor_id, payload_json, command_id) "
                "VALUES (?, ?, ?, ?, ?, ?) ON CONFLICT(actor_id, command_id) DO NOTHING",
                (self.EVENT_SCHEMA_VERSION, event_type, customer_id, actor, payload_json, command_id),
            )
            if inserted.rowcount:
                event = MissionEvent(self.EVENT_SCHEMA_VERSION, inserted.lastrowid, event_type,
                                     customer_id, actor, payload_json)
            else:
                row = self._db.execute(self._SELECT + "WHERE actor_id = ? AND command_id = ?",
                                       (actor, command_id)).fetchone()
                event = MissionEvent(*row)
                if event.payload_json != payload_json or event.event_type != event_type:
                    raise IdempotencyConflict("command_id already used with different content")
            if command_id is not None:
                return self._stops.setdefault(event.sequence, event)
            return event

    def append_mission(self, principal: Principal, customer_id: str,
                       envelope: MissionEnvelope) -> MissionEvent:
        """Append a validated 14-field envelope for an explicitly scoped customer."""
        self._require(principal, Role.OPERATOR, Role.ADMIN)
        _identifier(customer_id, "customer_id")
        if not isinstance(envelope, MissionEnvelope):
            raise ValueError("envelope must be a MissionEnvelope")
        return self._append(principal, "mission.snapshot", customer_id,
                            {"mission_envelope": envelope.to_dict()})

    def append_dispatch_audit(self, principal: Principal, customer_id: str,
                              decision: DispatchDecision) -> MissionEvent:
        """Append a strict JSON snapshot of an explainable dispatch decision."""
        self._require(principal, Role.OPERATOR, Role.ADMIN)
        _identifier(customer_id, "customer_id")
        if not isinstance(decision, DispatchDecision):
            raise ValueError("decision must be a DispatchDecision")
        return self._append(principal, "dispatch.audit", customer_id, decision.to_audit_dict())

    def replay_customer(self, principal: Principal, customer_id: str, *,
                        after_sequence: int = 0, limit: int = 100) -> tuple[MissionEvent, ...]:
        """Replay visible events after an exclusive global sequence cursor.

        Customers see only their mission snapshots. Operators and admins also
        see scoped dispatch audits. Hidden events never consume page slots.
        """
        self._require(principal, Role.CUSTOMER, Role.OPERATOR, Role.ADMIN)
        _identifier(customer_id, "customer_id")
        if principal.role is Role.CUSTOMER and principal.customer_id != customer_id:
            raise AuthorizationError("customer replay is limited to the principal's customer_id")
        return self.replay(principal, customer_id=customer_id, after_sequence=after_sequence,
                           limit=limit)

    def replay(self, principal: Principal, *, customer_id: str | None = None,
               after_sequence: int = 0, limit: int = 100) -> tuple[MissionEvent, ...]:
        """Staff can replay the whole simulation. Customers always get their own missions."""
        self._require(principal, Role.CUSTOMER, Role.OPERATOR, Role.ADMIN)
        if customer_id is not None:
            _identifier(customer_id, "customer_id")
        if type(after_sequence) is not int or not 0 <= after_sequence < 2**63:
            raise ValueError("after_sequence must be a non-negative SQLite integer")
        if type(limit) is not int or not 1 <= limit <= self.MAX_REPLAY_LIMIT:
            raise ValueError(f"limit must be between 1 and {self.MAX_REPLAY_LIMIT}")
        query = self._SELECT + "WHERE sequence > ?"
        params: list[Any] = [after_sequence]
        if principal.role is Role.CUSTOMER:
            if customer_id is not None and principal.customer_id != customer_id:
                raise AuthorizationError("customer replay is limited to the principal's customer_id")
            customer_id = principal.customer_id
            query += " AND event_type = 'mission.snapshot'"
        if customer_id is not None:
            query += " AND customer_id = ?"
            params.append(customer_id)
        with self._lock:
            rows = self._db.execute(query + " ORDER BY sequence LIMIT ?", (*params, limit))
            return tuple(MissionEvent(*row) for row in rows)

    def read_dispatch_audits(self, principal: Principal) -> tuple[MissionEvent, ...]:
        """Read all dispatch audit events; restricted to operator/admin roles."""
        self._require(principal, Role.OPERATOR, Role.ADMIN)
        with self._lock:
            rows = self._db.execute(self._SELECT + "WHERE event_type='dispatch.audit' ORDER BY sequence")
            return tuple(MissionEvent(*row) for row in rows)

    def append_charging(self, principal: Principal,
                        source: ChargeNetSite | Mapping[str, Any]) -> MissionEvent:
        """Publish a read-only view of a fictional site or fleet charging report."""
        self._require(principal, Role.OPERATOR, Role.ADMIN)
        data = source.snapshot() if isinstance(source, ChargeNetSite) else source
        return self._append(principal, "charging.snapshot", None, charging_summary(data))

    def _latest(self, event_type: str) -> MissionEvent | None:
        with self._lock:
            row = self._db.execute(self._SELECT + "WHERE event_type=? ORDER BY sequence DESC LIMIT 1",
                                   (event_type,)).fetchone()
            return MissionEvent(*row) if row else None

    def charging_status(self, principal: Principal) -> MissionEvent | None:
        self._require(principal, Role.OPERATOR, Role.ADMIN)
        return self._latest("charging.snapshot")

    def stop_status(self, principal: Principal) -> MissionEvent | None:
        """A persisted simulation stop request. No acknowledgement from an aircraft."""
        self._require(principal, Role.OPERATOR, Role.ADMIN)
        return self._latest("operator.estop.requested")

    def priority_estop(self, principal: Principal, *, command_id: str,
                       reason: str) -> MissionEvent:
        """Record an idempotent high-priority simulation E-stop request only.

        This method intentionally has no aircraft adapter, transport, or flight
        command side effect. Reusing ``command_id`` with different content fails.
        """
        self._require(principal, Role.OPERATOR, Role.ADMIN)
        _identifier(command_id, "command_id")
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("reason must be a non-empty string")
        payload = {
            "command": "PRIORITY_ESTOP",
            "command_id": command_id,
            "reason": reason,
            "priority": "HIGH",
            "simulation_only": True,
            "flight_authority": False,
        }
        return self._append(principal, "operator.estop.requested", None, payload, command_id)

    @property
    def event_count(self) -> int:
        with self._lock:
            return self._db.execute("SELECT COUNT(*) FROM operator_events").fetchone()[0]
