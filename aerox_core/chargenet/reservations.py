"""In-memory transactional reservation model; database adapter comes later."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from threading import RLock

class ReservationState(str, Enum):
    HELD = "HELD"
    ACTIVE = "ACTIVE"
    RELEASED = "RELEASED"
    EXPIRED = "EXPIRED"

@dataclass(frozen=True)
class Reservation:
    token: str
    drone_id: str
    pad_id: str
    expires_at: float
    state: ReservationState = ReservationState.HELD

class ReservationBook:
    def __init__(self) -> None:
        self._lock = RLock()
        self._reservations: dict[str, Reservation] = {}
        self._occupied: set[str] = set()

    def set_occupancy(self, pad_id: str, occupied: bool) -> None:
        self._required_text(pad_id, "pad_id")
        if not isinstance(occupied, bool):
            raise ValueError("occupied must be a bool")
        with self._lock:
            if occupied:
                self._occupied.add(pad_id)
            else:
                self._occupied.discard(pad_id)

    @staticmethod
    def _required_text(value: str, field: str) -> str:
        if not isinstance(value, str) or not value.strip() or value != value.strip():
            raise ValueError(f"{field} must be a non-empty trimmed string")
        return value

    @staticmethod
    def _valid_time(value: float, field: str) -> float:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{field} must be finite")
        return float(value)

    def hold(self, token: str, drone_id: str, pad_id: str, expires_at: float, now: float) -> Reservation:
        token = self._required_text(token, "token")
        drone_id = self._required_text(drone_id, "drone_id")
        pad_id = self._required_text(pad_id, "pad_id")
        expires_at = self._valid_time(expires_at, "expires_at")
        now = self._valid_time(now, "now")
        if expires_at <= now:
            raise ValueError("expires_at must be later than now")
        with self._lock:
            self._expire_locked(now)
            prior = self._reservations.get(token)
            if prior is not None:
                if (prior.drone_id, prior.pad_id, prior.expires_at) != (drone_id, pad_id, expires_at):
                    raise ValueError("reservation token was already used for a different request")
                return prior
            if pad_id in self._occupied:
                raise RuntimeError(f"pad {pad_id} is physically occupied")
            for reservation in self._reservations.values():
                if reservation.state not in (ReservationState.HELD, ReservationState.ACTIVE):
                    continue
                if reservation.pad_id == pad_id:
                    raise RuntimeError(f"pad {pad_id} already has an active reservation")
                if reservation.drone_id == drone_id:
                    raise RuntimeError(f"drone {drone_id} already has an active reservation")
            reservation = Reservation(token, drone_id, pad_id, expires_at)
            self._reservations[token] = reservation
            return reservation

    def activate(self, token: str, now: float) -> Reservation:
        token = self._required_text(token, "token")
        now = self._valid_time(now, "now")
        with self._lock:
            self._expire_locked(now)
            reservation = self._reservations[token]
            if reservation.state != ReservationState.HELD:
                raise RuntimeError("only an unexpired HELD reservation can activate")
            if reservation.pad_id in self._occupied:
                raise RuntimeError(f"pad {reservation.pad_id} is physically occupied")
            updated = Reservation(reservation.token, reservation.drone_id, reservation.pad_id, reservation.expires_at, ReservationState.ACTIVE)
            self._reservations[token] = updated
            return updated

    def release(self, token: str) -> Reservation:
        token = self._required_text(token, "token")
        with self._lock:
            reservation = self._reservations[token]
            if reservation.state not in (ReservationState.HELD, ReservationState.ACTIVE):
                raise RuntimeError("reservation is not releasable")
            updated = Reservation(reservation.token, reservation.drone_id, reservation.pad_id, reservation.expires_at, ReservationState.RELEASED)
            self._reservations[token] = updated
            return updated

    def expire(self, now: float) -> None:
        now = self._valid_time(now, "now")
        with self._lock:
            self._expire_locked(now)

    def _expire_locked(self, now: float) -> None:
        for token, reservation in tuple(self._reservations.items()):
            if reservation.state == ReservationState.HELD and now >= reservation.expires_at:
                self._reservations[token] = Reservation(reservation.token, reservation.drone_id, reservation.pad_id, reservation.expires_at, ReservationState.EXPIRED)

    def get(self, token: str) -> Reservation:
        token = self._required_text(token, "token")
        with self._lock:
            return self._reservations[token]

    def active_reservations(self) -> tuple[Reservation, ...]:
        with self._lock:
            return tuple(sorted((r for r in self._reservations.values()
                                 if r.state in (ReservationState.HELD, ReservationState.ACTIVE)),
                                key=lambda item: item.token))

