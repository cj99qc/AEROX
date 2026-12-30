"""Fictional CPU ChargeNet site with server-owned logical ticks and queuing."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from threading import RLock

from .reservations import ReservationBook, ReservationState


class DockState(str, Enum):
    FREE = "FREE"
    RESERVED = "RESERVED"
    CHARGING = "CHARGING"
    FAULT = "FAULT"


class RequestState(str, Enum):
    HELD = "HELD"
    ACTIVE = "ACTIVE"
    WAITING = "WAITING"
    QUEUED = "QUEUED"
    RELEASED = "RELEASED"
    EXPIRED = "EXPIRED"
    FAULT_HOLD = "FAULT_HOLD"


@dataclass(frozen=True)
class SiteRequest:
    token: str
    drone_id: str
    soc: float
    requested_tick: int
    state: RequestState
    resource_id: str | None


class ChargeNetSite:
    """Atomic two-pad + one waiting-position fictional service model.

    Calls advance an integer server-side logical clock. Drone wall clocks are
    not inputs. A waiting queue is sorted by state of charge (lowest first),
    then request order and drone ID. Hardware fault never clears occupancy;
    only an explicit physically-clear signal can clear a faulted pad.
    """

    def __init__(self, pad_ids: tuple[str, ...] = ("PAD_A", "PAD_B"),
                 waiting_id: str = "WAIT_1", lease_ticks: int = 10) -> None:
        if not pad_ids or len(set(pad_ids)) != len(pad_ids) or waiting_id in pad_ids:
            raise ValueError("site needs unique pad IDs and a separate waiting ID")
        if type(lease_ticks) is not int or lease_ticks <= 0:
            raise ValueError("lease_ticks must be a positive integer")
        if any(not isinstance(item, str) or not item.strip() for item in (*pad_ids, waiting_id)):
            raise ValueError("resource IDs must be non-empty strings")
        self.pad_ids = tuple(pad_ids)
        self.waiting_id = waiting_id
        self.lease_ticks = lease_ticks
        self._lock = RLock()
        self._book = ReservationBook()
        self._tick = 0
        self._sequence = 0
        self._states = {pad: DockState.FREE for pad in self.pad_ids}
        self._requests: dict[str, SiteRequest] = {}
        self._by_drone: dict[str, str] = {}
        self._wait_holder: str | None = None
        self._events: list[dict[str, object]] = []
        self._pending_expired: list[SiteRequest] = []

    @property
    def server_tick(self) -> int:
        with self._lock:
            return self._tick

    def request(self, drone_id: str, soc: float) -> SiteRequest:
        if not isinstance(drone_id, str) or not drone_id.strip() or drone_id != drone_id.strip():
            raise ValueError("drone_id must be a non-empty trimmed string")
        if isinstance(soc, bool) or not isinstance(soc, (int, float)) or not 0 <= soc <= 1:
            raise ValueError("soc must be between 0 and 1")
        with self._lock:
            self._tick += 1
            self._reconcile_locked()
            prior_token = self._by_drone.get(drone_id)
            if prior_token is not None:
                prior = self._requests[prior_token]
                if prior.soc != float(soc):
                    raise ValueError("drone already has an active request with a different SoC")
                return prior
            self._sequence += 1
            token = f"cn-{self._sequence:08d}"
            free_pad = self._free_pad_locked()
            if free_pad is not None:
                request = self._hold_locked(token, drone_id, float(soc), free_pad)
            else:
                request = SiteRequest(token, drone_id, float(soc), self._sequence,
                                      RequestState.QUEUED, None)
                self._requests[token] = request
                self._by_drone[drone_id] = token
                self._place_waiter_locked()
            self._events.append({"tick": self._tick, "kind": "request", "token": token,
                                 "drone_id": drone_id, "soc": float(soc),
                                 "state": request.state.value,
                                 "resource_id": request.resource_id})
            return request

    def land_and_charge(self, drone_id: str) -> SiteRequest:
        with self._lock:
            self._tick += 1
            token = self._token_for_locked(drone_id)
            request = self._requests[token]
            if request.state != RequestState.HELD or request.resource_id not in self._states:
                raise RuntimeError("drone does not own a held pad reservation")
            reservation = self._book.activate(token, now=self._tick)
            if reservation.state != ReservationState.ACTIVE:
                raise RuntimeError("reservation activation failed")
            self._states[request.resource_id] = DockState.CHARGING
            self._book.set_occupancy(request.resource_id, True)
            active = SiteRequest(token, request.drone_id, request.soc,
                                 request.requested_tick, RequestState.ACTIVE,
                                 request.resource_id)
            self._requests[token] = active
            self._events.append({"tick": self._tick, "kind": "land_and_charge",
                                 "token": token, "drone_id": drone_id,
                                 "resource_id": request.resource_id})
            return active

    def depart(self, drone_id: str) -> SiteRequest:
        """Record confirmed physical departure, then release its reservation."""
        with self._lock:
            self._tick += 1
            token = self._token_for_locked(drone_id)
            request = self._requests[token]
            if request.state not in (RequestState.HELD, RequestState.ACTIVE):
                raise RuntimeError("drone has no releasable pad reservation")
            assert request.resource_id is not None
            self._book.set_occupancy(request.resource_id, False)
            self._book.release(token)
            if self._states[request.resource_id] != DockState.FAULT:
                self._states[request.resource_id] = DockState.FREE
            released = SiteRequest(token, request.drone_id, request.soc,
                                   request.requested_tick, RequestState.RELEASED,
                                   request.resource_id)
            self._requests[token] = released
            self._by_drone.pop(drone_id, None)
            self._events.append({"tick": self._tick, "kind": "confirmed_departure",
                                 "token": token, "drone_id": drone_id,
                                 "resource_id": request.resource_id})
            self._reconcile_locked()
            return released

    def fault_pad(self, pad_id: str) -> tuple[SiteRequest, ...]:
        if pad_id not in self._states:
            raise KeyError(pad_id)
        with self._lock:
            self._tick += 1
            self._states[pad_id] = DockState.FAULT
            changed: list[SiteRequest] = []
            for token, request in tuple(self._requests.items()):
                if request.resource_id != pad_id or request.state not in (RequestState.HELD, RequestState.ACTIVE):
                    continue
                self._book.release(token)
                if request.state == RequestState.ACTIVE:
                    # Preserve occupancy until a physical clear/departure signal.
                    self._book.set_occupancy(pad_id, True)
                    updated = SiteRequest(token, request.drone_id, request.soc,
                                          request.requested_tick, RequestState.FAULT_HOLD,
                                          pad_id)
                else:
                    updated = SiteRequest(token, request.drone_id, request.soc,
                                          request.requested_tick, RequestState.QUEUED,
                                          None)
                self._requests[token] = updated
                changed.append(updated)
            self._events.append({"tick": self._tick, "kind": "pad_fault", "pad_id": pad_id})
            self._reconcile_locked()
            return tuple(changed)

    def clear_fault(self, pad_id: str, *, physically_clear: bool) -> None:
        if pad_id not in self._states:
            raise KeyError(pad_id)
        if physically_clear is not True:
            raise RuntimeError("faulted pad requires explicit physical-clear confirmation")
        with self._lock:
            self._tick += 1
            if self._states[pad_id] != DockState.FAULT:
                raise RuntimeError("pad is not faulted")
            self._book.set_occupancy(pad_id, False)
            self._states[pad_id] = DockState.FREE
            for token, request in tuple(self._requests.items()):
                if request.resource_id == pad_id and request.state == RequestState.FAULT_HOLD:
                    self._requests[token] = SiteRequest(
                        token, request.drone_id, request.soc, request.requested_tick,
                        RequestState.RELEASED, pad_id)
                    self._by_drone.pop(request.drone_id, None)
            self._events.append({"tick": self._tick, "kind": "pad_fault_cleared",
                                 "pad_id": pad_id})
            self._reconcile_locked()

    def advance_server_ticks(self, ticks: int = 1) -> tuple[SiteRequest, ...]:
        if type(ticks) is not int or ticks <= 0:
            raise ValueError("ticks must be a positive integer")
        with self._lock:
            self._tick += ticks
            self._reconcile_locked()
            expired = tuple(self._pending_expired)
            self._pending_expired.clear()
            self._events.append({"tick": self._tick, "kind": "server_watchdog_tick",
                                 "expired_tokens": [item.token for item in expired]})
            return expired

    def request_for(self, drone_id: str) -> SiteRequest | None:
        with self._lock:
            token = self._by_drone.get(drone_id)
            if token is None:
                return None
            return self._requests[token]

    def queue_order(self) -> tuple[str, ...]:
        with self._lock:
            return tuple(item.drone_id for item in self._queued_locked())

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            return {
                "label": "SIMULATION RESULTS",
                "server_tick": self._tick,
                "pads": {pad: self._states[pad].value for pad in sorted(self._states)},
                "waiting_spot": {"id": self.waiting_id,
                                 "holder": self._wait_holder},
                "queue_order": list(item.drone_id for item in self._queued_locked()),
                "requests": [
                    {"token": item.token, "drone_id": item.drone_id,
                     "soc": item.soc, "requested_tick": item.requested_tick,
                     "state": item.state.value, "resource_id": item.resource_id}
                    for item in sorted(self._requests.values(),
                                       key=lambda value: value.requested_tick)
                ],
                "events": [dict(event) for event in self._events],
            }

    def _hold_locked(self, token: str, drone_id: str, soc: float,
                     pad_id: str) -> SiteRequest:
        try:
            prior_reservation = self._book.get(token)
        except KeyError:
            prior_reservation = None
        if prior_reservation is not None:
            if prior_reservation.state in (ReservationState.HELD, ReservationState.ACTIVE):
                raise RuntimeError("drone already owns a live reservation token")
            prior_request = self._requests[token]
            self._requests[token] = SiteRequest(
                token, prior_request.drone_id, prior_request.soc,
                prior_request.requested_tick, RequestState.RELEASED,
                prior_request.resource_id)
            self._sequence += 1
            token = f"cn-{self._sequence:08d}"
        self._book.hold(token, drone_id, pad_id,
                        expires_at=self._tick + self.lease_ticks, now=self._tick)
        self._states[pad_id] = DockState.RESERVED
        request = SiteRequest(token, drone_id, soc, self._sequence,
                              RequestState.HELD, pad_id)
        self._requests[token] = request
        self._by_drone[drone_id] = token
        return request

    def _free_pad_locked(self) -> str | None:
        return next((pad for pad in self.pad_ids if self._states[pad] == DockState.FREE), None)

    def _queued_locked(self) -> list[SiteRequest]:
        return sorted((item for item in self._requests.values()
                       if item.state in (RequestState.QUEUED, RequestState.WAITING)),
                      key=lambda item: (item.soc, item.requested_tick, item.drone_id))

    def _place_waiter_locked(self) -> None:
        queued = self._queued_locked()
        self._wait_holder = queued[0].drone_id if queued else None
        for request in queued:
            state = (RequestState.WAITING if request.drone_id == self._wait_holder
                     else RequestState.QUEUED)
            self._requests[request.token] = SiteRequest(
                request.token, request.drone_id, request.soc, request.requested_tick,
                state, self.waiting_id if state == RequestState.WAITING else None)

    def _reconcile_locked(self) -> None:
        self._book.expire(self._tick)
        for token, request in tuple(self._requests.items()):
            reservation = None
            try:
                reservation = self._book.get(token)
            except KeyError:
                pass
            if reservation is not None and reservation.state == ReservationState.EXPIRED:
                if request.state == RequestState.HELD:
                    expired = SiteRequest(
                        token, request.drone_id, request.soc, request.requested_tick,
                        RequestState.EXPIRED, request.resource_id)
                    self._requests[token] = expired
                    self._pending_expired.append(expired)
                    self._events.append({"tick": self._tick,
                                         "kind": "stale_held_expired",
                                         "token": token, "drone_id": request.drone_id})
                    self._by_drone.pop(request.drone_id, None)
                    if request.resource_id and self._states[request.resource_id] == DockState.RESERVED:
                        self._states[request.resource_id] = DockState.FREE
        while self._free_pad_locked() is not None:
            queued = self._queued_locked()
            if not queued:
                break
            request = queued[0]
            pad = self._free_pad_locked()
            assert pad is not None
            if request.resource_id == self.waiting_id:
                self._wait_holder = None
            self._hold_locked(request.token, request.drone_id, request.soc, pad)
        self._place_waiter_locked()

    def _token_for_locked(self, drone_id: str) -> str:
        try:
            return self._by_drone[drone_id]
        except KeyError:
            raise KeyError(f"no active ChargeNet request for {drone_id!r}") from None
