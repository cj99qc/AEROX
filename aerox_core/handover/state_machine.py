"""Simulation-only, disarm-first handover of one dummy parcel per job."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import hashlib
import hmac
import math
import secrets
from threading import RLock


class HandoverState(str, Enum):
    LANDED = "LANDED"
    DISARMED = "DISARMED"
    VERIFY_CODE = "VERIFY_CODE"
    UNLOCKED = "UNLOCKED"
    PARCEL_REMOVED = "PARCEL_REMOVED"
    RELOCKED = "RELOCKED"
    COOLDOWN = "COOLDOWN"
    TIMED_OUT = "TIMED_OUT"
    ABORTED = "ABORTED"


class CompartmentState(str, Enum):
    """PDF p. 6 compartment_state, separate from the handover phase."""

    LOCKED = "LOCKED"
    UNLOCKED = "UNLOCKED"
    OPEN = "OPEN"
    FAULT = "FAULT"


@dataclass(frozen=True)
class HandoverAuditEvent:
    action: str
    timestamp: float | None
    outcome: str
    reason: str
    state: str
    compartment_state: str
    failed_attempts: int
    operator_alert: bool


@dataclass(frozen=True)
class _Readings:
    armed: bool | None
    motor_rpm: float | None
    pad_clear: bool | None
    power_available: bool | None
    network_available: bool | None
    lid_closed: bool | None
    latch_confirmed: bool | None
    mass: float | None


_ACTIONS = {"DISARM", "VERIFY_CODE", "OPEN", "PARCEL_REMOVED", "RELOCK", "REARM", "TICK"}
_ALERTS = {"COOLDOWN_STARTED", "EXPIRED", "CUSTOMER_TIMEOUT", "HANDOVER_TIMEOUT",
           "LID_TAMPER", "LATCH_UNCONFIRMED", "POWER_LOSS", "NETWORK_LOSS",
           "MOTORS_UNSAFE", "PAD_UNSAFE"}
_ATTEMPT_LIMIT = 5


def _number(value: object) -> bool:
    """Reject bool, non-finite values and integers outside exact simulation range."""
    return ((type(value) is int and abs(value) <= 2**53)
            or (type(value) is float and math.isfinite(value)))


def _digest(salt: bytes, code: str | None) -> bytes | None:
    if type(code) is not str or not 1 <= len(code) <= 256 or not code.strip():
        return None
    try:
        return hashlib.sha256(salt + code.encode("utf-8")).digest()
    except UnicodeEncodeError:
        return None


class HandoverMachine:
    """One in-memory authorization. Give each job its own instance and clock.

    All transitions require fresh explicit readings. Missing values are routed
    through the denial audit. REARM only evaluates the compartment interlock.
    TICK lets the simulator report loss of service or an absent customer.
    """

    def __init__(self, code: str, expires_at: float, *, payload_mass_kg: float,
                 max_payload_kg: float = 0.50, cooldown_s: float = 30.0,
                 timeout_s: float = 120.0) -> None:
        if not all(_number(x) and x > 0 for x in
                   (payload_mass_kg, max_payload_kg, expires_at, cooldown_s, timeout_s)):
            raise ValueError("expected positive finite masses and times")
        if payload_mass_kg > max_payload_kg:
            raise ValueError("parcel exceeds configured payload limit")
        self._salt = secrets.token_bytes(16)
        self._digest = _digest(self._salt, code)
        if self._digest is None:
            raise ValueError("invalid authorization code")
        self._expires_at = expires_at
        self._payload_mass_kg = payload_mass_kg
        self._max_payload_kg = max_payload_kg
        self._cooldown_s = cooldown_s
        self._timeout_s = timeout_s
        self._cooldown_until: float | None = None
        self._deadline: float | None = None
        self._disarm_required = True
        self._last_time = 0.0
        self._state = HandoverState.LANDED
        self._compartment = CompartmentState.LOCKED
        self._failed_attempts = 0
        self._events: list[HandoverAuditEvent] = []
        self._lock = RLock()

    def __copy__(self):
        raise TypeError("a handover authorization cannot be copied")

    def __deepcopy__(self, memo):
        raise TypeError("a handover authorization cannot be copied")

    @classmethod
    def create(cls, code: str, expires_at: float, *, payload_mass_kg: float,
               max_payload_kg: float = 0.50, cooldown_s: float = 30.0,
               timeout_s: float = 120.0) -> HandoverMachine:
        return cls(code, expires_at, payload_mass_kg=payload_mass_kg,
                   max_payload_kg=max_payload_kg, cooldown_s=cooldown_s, timeout_s=timeout_s)

    @property
    def state(self) -> HandoverState:
        with self._lock:
            return self._state

    @property
    def compartment_state(self) -> CompartmentState:
        with self._lock:
            return self._compartment

    @property
    def used(self) -> bool:
        with self._lock:
            return self._digest is None

    @property
    def failed_attempts(self) -> int:
        with self._lock:
            return self._failed_attempts

    @property
    def cooldown_until(self) -> float | None:
        with self._lock:
            return self._cooldown_until

    @property
    def audit_events(self) -> tuple[HandoverAuditEvent, ...]:
        with self._lock:
            return tuple(self._events)

    def transition(self, action: str, now: float, code: str | None = None, *,
                   armed: bool | None = None, motor_rpm: float | None = None,
                   pad_clear: bool | None = None, power_available: bool | None = None,
                   network_available: bool | None = None, lid_closed: bool | None = None,
                   latch_confirmed: bool | None = None,
                   measured_payload_mass_kg: float | None = None) -> HandoverState:
        """Apply one observation atomically, returning its resulting phase.

        motor_rpm is the maximum absolute motor speed. latch_confirmed must
        confirm the required position (released for open-lid observations,
        locked for closed ones). Time is nondecreasing simulation seconds.
        """
        readings = _Readings(armed, motor_rpm, pad_clear, power_available,
                             network_available, lid_closed, latch_confirmed,
                             measured_payload_mass_kg)
        # Never echo arbitrary input (even a code submitted as an action).
        action = action if type(action) is str and action in _ACTIONS else "UNKNOWN"
        stamp = now if _number(now) else None
        with self._lock:
            try:
                reason = self._step(action, stamp, code, readings)
            except (PermissionError, RuntimeError) as error:
                self._audit(action, stamp, "DENIED", str(error))
                raise
            self._audit(action, stamp, "ACCEPTED", reason)
            return self._state

    def _audit(self, action: str, now: float | None, outcome: str, reason: str) -> None:
        self._events.append(HandoverAuditEvent(
            action, now, outcome, reason, self._state.value, self._compartment.value,
            self._failed_attempts, reason in _ALERTS))

    def _secure(self, r: _Readings) -> None:
        # De-energizing a spring latch cannot close a physically open lid.
        self._disarm_required = True
        if r.lid_closed is True and r.latch_confirmed is True:
            self._compartment = CompartmentState.LOCKED
        else:
            self._compartment = CompartmentState.FAULT
        if self._state in (HandoverState.UNLOCKED, HandoverState.PARCEL_REMOVED):
            self._state = HandoverState.ABORTED

    def _check_interlocks(self, r: _Readings) -> None:
        if self._compartment == CompartmentState.LOCKED and r.lid_closed is False:
            self._compartment = CompartmentState.FAULT
            raise PermissionError("LID_TAMPER")
        if r.power_available is not True:
            reason = "POWER_LOSS"
        elif r.network_available is not True:
            reason = "NETWORK_LOSS"
        elif r.armed is not False or not _number(r.motor_rpm) or r.motor_rpm != 0:
            reason = "MOTORS_UNSAFE"
        elif r.pad_clear is not True:
            reason = "PAD_UNSAFE"
        else:
            return
        self._secure(r)
        raise PermissionError(reason)

    def _step(self, action: str, now: float | None, code: str | None, r: _Readings) -> str:
        if now is None or now < self._last_time:
            if self._compartment in (CompartmentState.UNLOCKED, CompartmentState.OPEN):
                self._secure(r)
            raise PermissionError("INVALID_TIME")
        self._last_time = now  # Denials also advance the clock against rollback.
        if self._state in (HandoverState.ABORTED, HandoverState.TIMED_OUT):
            raise PermissionError("SESSION_ENDED")
        if self._compartment == CompartmentState.FAULT:
            raise PermissionError("COMPARTMENT_FAULT")
        if self._deadline is not None and now >= self._deadline:
            self._secure(r)
            self._state = HandoverState.TIMED_OUT
            raise PermissionError("HANDOVER_TIMEOUT" if self.used else "CUSTOMER_TIMEOUT")
        self._check_interlocks(r)
        if action == "VERIFY_CODE" and self.used:
            if self._compartment == CompartmentState.UNLOCKED:
                self._secure(r)
            raise RuntimeError("REPLAY")
        if self._cooldown_until is not None and now >= self._cooldown_until:
            self._cooldown_until = None
            self._failed_attempts = 0
            self._state = HandoverState.DISARMED
        if action == "REARM" and self._state != HandoverState.RELOCKED:
            raise PermissionError("REARM_BLOCKED")
        if action == "VERIFY_CODE" and self._state == HandoverState.COOLDOWN:
            raise PermissionError("COOLDOWN_ACTIVE")
        self._check_order(action)
        if r.latch_confirmed is not True:
            self._compartment = CompartmentState.FAULT
            raise PermissionError("LATCH_UNCONFIRMED")
        expect_closed = (self._compartment != CompartmentState.OPEN if action == "TICK"
                         else action not in ("OPEN", "PARCEL_REMOVED"))
        if r.lid_closed is not expect_closed:
            raise PermissionError("LID_POSITION")
        if not _number(r.mass) or not 0 <= r.mass <= self._max_payload_kg:
            raise PermissionError("INVALID_WEIGHT")
        empty = (action in ("PARCEL_REMOVED", "RELOCK", "REARM")
                 or self._state in (HandoverState.PARCEL_REMOVED, HandoverState.RELOCKED))
        if empty and r.mass != 0:
            raise PermissionError("PARCEL_PRESENT")
        if not empty and r.mass != self._payload_mass_kg:
            raise PermissionError("WEIGHT_MISMATCH")
        if not self.used and now >= self._expires_at:
            raise PermissionError("EXPIRED")

        if action == "DISARM":
            if self._deadline is None:
                self._deadline = now + self._timeout_s
            self._disarm_required = False
            self._state = HandoverState.DISARMED
            return "DISARM_CONFIRMED"
        if action == "VERIFY_CODE":
            return self._verify(code, now)
        if action == "OPEN":
            self._compartment = CompartmentState.OPEN
            return "LID_OPENED"
        if action == "PARCEL_REMOVED":
            self._state = HandoverState.PARCEL_REMOVED
            return "EMPTY_CONFIRMED"
        if action == "RELOCK":
            self._compartment = CompartmentState.LOCKED
            self._state = HandoverState.RELOCKED
            self._deadline = None
            return "RELOCK_CONFIRMED"
        return "REARM_PERMITTED" if action == "REARM" else "OBSERVED"

    def _check_order(self, action: str) -> None:
        if self._state == HandoverState.DISARMED and self._disarm_required:
            if action == "VERIFY_CODE":
                raise PermissionError("DISARM_REQUIRED")
            if action == "DISARM":
                return
        allowed = {
            HandoverState.LANDED: "DISARM",
            HandoverState.DISARMED: "VERIFY_CODE",
            HandoverState.UNLOCKED: ("OPEN" if self._compartment == CompartmentState.UNLOCKED
                                     else "PARCEL_REMOVED"),
            HandoverState.PARCEL_REMOVED: "RELOCK",
            HandoverState.RELOCKED: "REARM",
        }
        if action != "TICK" and action != allowed.get(self._state):
            raise RuntimeError("INVALID_TRANSITION")

    def _verify(self, code: str | None, now: float) -> str:
        self._state = HandoverState.VERIFY_CODE
        candidate = _digest(self._salt, code)
        if candidate is None or not hmac.compare_digest(candidate, self._digest):
            self._failed_attempts += 1
            if self._failed_attempts == _ATTEMPT_LIMIT:
                self._state = HandoverState.COOLDOWN
                self._cooldown_until = now + self._cooldown_s
                raise PermissionError("COOLDOWN_STARTED")
            self._state = HandoverState.DISARMED
            raise PermissionError("WRONG_CODE")
        self._digest = None  # Consume before releasing, inside the same critical section.
        self._state = HandoverState.UNLOCKED
        self._compartment = CompartmentState.UNLOCKED
        return "CODE_CONSUMED"
