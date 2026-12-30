"""Read-only projection of fictional ChargeNet state. Never copy reservation tokens."""
from __future__ import annotations

from math import isfinite
from typing import Any, Mapping

from aerox_core.chargenet import DockState, RequestState


def _name(value: object) -> str:
    if not isinstance(value, str) or not value.strip() or value.strip() != value:
        raise ValueError("missing charging identifier")
    return value


def _number(value: object, maximum: float = float("inf")) -> float:
    if type(value) not in (int, float) or not 0 <= value <= maximum or not isfinite(value):
        raise ValueError("invalid charging measurement")
    return float(value)


def charging_summary(data: Mapping[str, Any]) -> dict[str, Any]:
    """Accept ChargeNetSite.snapshot() or a run_fleet_charging_scenario result."""
    if not isinstance(data, Mapping) or data.get("label") != "SIMULATION RESULTS":
        raise ValueError("a labeled simulated ChargeNet snapshot is required")
    site = data.get("charge_site", data)
    if not isinstance(site, Mapping) or site.get("label") != "SIMULATION RESULTS":
        raise ValueError("invalid charge_site")
    tick, pads = site.get("server_tick"), site.get("pads")
    waiting, queue = site.get("waiting_spot"), site.get("queue_order")
    requests = site.get("requests")
    if (type(tick) is not int or tick < 0 or not isinstance(pads, Mapping) or not pads
            or not isinstance(waiting, Mapping) or not isinstance(queue, list)
            or not isinstance(requests, list)):
        raise ValueError("incomplete charge site")
    states = {_name(key): DockState(value).value for key, value in pads.items()}
    queue = [_name(drone) for drone in queue]
    if len(set(queue)) != len(queue) or waiting.get("holder") != (queue[0] if queue else None):
        raise ValueError("inconsistent waiting queue")
    active = []
    occupied = set()
    queued = set()
    for item in requests:
        if not isinstance(item, Mapping):
            raise ValueError("invalid site request")
        state = RequestState(item.get("state"))
        if state in (RequestState.RELEASED, RequestState.EXPIRED):
            continue
        drone = _name(item.get("drone_id"))
        resource = item.get("resource_id")
        if state in (RequestState.QUEUED, RequestState.WAITING):
            queued.add(drone)
            if state is RequestState.WAITING:
                if resource != waiting.get("id") or drone != waiting.get("holder"):
                    raise ValueError("inconsistent waiting spot")
            elif resource is not None:
                raise ValueError("queued request cannot hold a pad")
        else:
            expected = {RequestState.ACTIVE: "CHARGING", RequestState.HELD: "RESERVED",
                        RequestState.FAULT_HOLD: "FAULT"}[state]
            if states.get(_name(resource)) != expected or resource in occupied:
                raise ValueError("inconsistent pad assignment")
            occupied.add(resource)
        active.append({"drone_id": drone, "state": state.value, "resource_id": resource,
                       "soc": _number(item.get("soc"), 1)})
    if queued != set(queue) or len({row["drone_id"] for row in active}) != len(active):
        raise ValueError("inconsistent drone assignments")
    sessions = []
    records = data.get("records", [])
    if not isinstance(records, list):
        raise ValueError("invalid charging records")
    for row in records:
        if not isinstance(row, Mapping):
            raise ValueError("invalid charging record")
        battery = row.get("battery")
        if not isinstance(battery, Mapping) or "charge_duration_s" not in battery:
            continue
        sessions.append({
            "drone_id": _name(row.get("drone_id")), "job_id": _name(row.get("job_id")),
            "soc_on_return": _number(battery.get("soc_on_return"), 1),
            "soc_after_charge": _number(battery.get("soc_after_charge"), 1),
            "charge_duration_s": _number(battery["charge_duration_s"]),
            "charge_energy_wh": _number(battery.get("charge_energy_wh")),
        })
    return {"label": "SIMULATION RESULTS", "fictional": True, "server_tick": tick,
            "pads": states, "waiting_spot": {"id": _name(waiting.get("id")),
                                             "holder": waiting.get("holder")},
            "queue_order": queue, "requests": active, "sessions": sessions}
