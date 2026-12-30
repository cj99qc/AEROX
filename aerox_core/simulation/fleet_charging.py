"""Deterministic CPU fleet, parcel-return, battery, and ChargeNet scenario.

The discrete-event scheduler composes existing dispatch, assignment, flight,
handover, energy, and ChargeNet models. It is simulation-only and in-memory.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

from aerox_core.chargenet import ChargeNetSite, RequestState
from aerox_core.fleet.assignment import AssignmentRegistry
from aerox_core.fleet.dispatch import DroneCandidate, dispatch
from aerox_core.fleet.lifecycle import MissionState
from aerox_core.models.config import DEFAULT
from aerox_core.models.energy import EnergyModel
from aerox_core.simulation.integrated_mission import run_integrated_delivery


@dataclass(frozen=True)
class FleetJob:
    """One customer delivery; ``return_item_kg`` requests a loaded return leg."""

    job_id: str
    payload_kg: float
    route_distance_m: float
    return_item_kg: float | None = None
    blocked_destination: bool = False
    gust_abort_at_s: float | None = None


@dataclass
class _PendingCharge:
    end_s: float
    drone_id: str
    assignment_id: str
    record: dict[str, Any]


def run_fleet_charging_scenario(
    jobs: tuple[FleetJob, ...],
    *,
    drone_ids: tuple[str, ...] = ("drone-a", "drone-b"),
    battery_wh: float = 120.0,
    initial_soc: float = 0.8,
    charge_rate_w: float = 120.0,
    target_soc: float = 0.8,
    charge_site: ChargeNetSite | None = None,
    seed: int = 42,
) -> dict[str, Any]:
    """Run deterministic dispatch, flight, optional return-item, and charging.

    Jobs that cannot claim a charger remain queued. Active charging proceeds
    while later flights run; the virtual clock completes due charges and retries
    queued jobs. Charging uses constant ideal power, with no thermal or taper
    model. A failed delivery releases its aircraft and does not start charging.
    """
    if not isinstance(jobs, tuple) or any(not isinstance(job, FleetJob) for job in jobs):
        raise ValueError("jobs must be a tuple of FleetJob values")
    if (not isinstance(drone_ids, tuple) or not drone_ids
            or any(not isinstance(item, str) or not item.strip() or item != item.strip()
                   for item in drone_ids)
            or len(set(drone_ids)) != len(drone_ids)):
        raise ValueError("drone_ids must be a non-empty tuple of unique trimmed IDs")
    if type(seed) is not int:
        raise ValueError("seed must be an integer")
    for name, value in (("battery_wh", battery_wh), ("initial_soc", initial_soc),
                        ("charge_rate_w", charge_rate_w), ("target_soc", target_soc)):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{name} must be finite")
    if battery_wh <= 0 or charge_rate_w <= 0:
        raise ValueError("battery capacity and charge rate must be positive")
    if not 0 < initial_soc <= 1 or not 0 < target_soc <= 1:
        raise ValueError("initial_soc and target_soc must be in (0, 1]")

    seen: set[str] = set()
    for job in jobs:
        if not isinstance(job.job_id, str) or not job.job_id.strip() or job.job_id != job.job_id.strip():
            raise ValueError("job IDs must be non-empty trimmed strings")
        if job.job_id in seen:
            raise ValueError("job IDs must be unique")
        seen.add(job.job_id)
        for name, value in (("payload_kg", job.payload_kg),
                            ("route_distance_m", job.route_distance_m)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{job.job_id}: {name} must be finite")
        if not 0 <= job.payload_kg <= DEFAULT.max_payload_kg:
            raise ValueError(f"{job.job_id}: outbound payload outside configured limit")
        if not 0 < job.route_distance_m < DEFAULT.safety.geofence_radius_m:
            raise ValueError(f"{job.job_id}: route outside configured geofence")
        if job.return_item_kg is not None and (
                isinstance(job.return_item_kg, bool)
                or not isinstance(job.return_item_kg, (int, float))
                or not math.isfinite(job.return_item_kg)
                or not 0 < job.return_item_kg <= DEFAULT.max_payload_kg):
            raise ValueError(f"{job.job_id}: invalid return_item_kg")
        if type(job.blocked_destination) is not bool:
            raise ValueError(f"{job.job_id}: blocked_destination must be boolean")
        if job.gust_abort_at_s is not None and (
                isinstance(job.gust_abort_at_s, bool)
                or not isinstance(job.gust_abort_at_s, (int, float))
                or not math.isfinite(job.gust_abort_at_s) or job.gust_abort_at_s < 0):
            raise ValueError(f"{job.job_id}: invalid gust_abort_at_s")

    site = charge_site if charge_site is not None else ChargeNetSite()
    registry = AssignmentRegistry()
    available = set(drone_ids)
    soc_by_drone = {drone_id: float(initial_soc) for drone_id in drone_ids}
    model = EnergyModel(battery_capacity_wh=float(battery_wh))
    events: list[dict[str, Any]] = []
    rows: dict[str, dict[str, Any]] = {}
    pending: list[_PendingCharge] = []
    virtual_time_s = 0.0

    def finish_due_charges() -> None:
        nonlocal pending
        due = sorted((item for item in pending if item.end_s <= virtual_time_s),
                     key=lambda item: (item.end_s, item.drone_id))
        for item in due:
            site.depart(item.drone_id)
            registry.transition(item.assignment_id, MissionState.COMPLETED)
            available.add(item.drone_id)
            item.record["mission_state"] = MissionState.COMPLETED.value
            item.record["disposition"] = "COMPLETED_AND_CHARGED"
            item.record["battery"]["soc_after_charge"] = float(target_soc)
            item.record["events"].extend(("charging_completed", "assignment_released"))
            events.append({"time_s": item.end_s, "kind": "charging_completed",
                           "job_id": item.record["job_id"], "drone_id": item.drone_id,
                           "pad_id": item.record["charge_request"]["resource_id"]})
        pending = [item for item in pending if item.end_s > virtual_time_s]

    def process(job: FleetJob, index: int) -> bool:
        nonlocal virtual_time_s
        finish_due_charges()
        free_pad = any(value == "FREE" for value in site.snapshot()["pads"].values())
        budget = model.budget(
            float(job.payload_kg), float(job.route_distance_m),
            return_payload_kg=float(job.return_item_kg or 0.0),
            soc=min((soc_by_drone[item] for item in available), default=float(initial_soc)),
            diversion_distance_m=250.0,
        )
        candidates = tuple(DroneCandidate(
            drone_id=drone_id,
            predicted_energy_wh=budget.total_wh,
            arrival_time_s=job.route_distance_m / 5.0,
            available=drone_id in available,
            payload_feasible=True,
            charging_available=free_pad,
            route_feasible=True,
            reserve_feasible=budget.feasible and soc_by_drone[drone_id] > 0,
        ) for drone_id in drone_ids)
        decision = dispatch(candidates)
        record = rows.setdefault(job.job_id, {
            "job_id": job.job_id, "mission_state": "QUEUED", "events": [],
            "dispatch_attempts": [],
        })
        record["dispatch_attempts"].append(decision.to_audit_dict())
        record["dispatch"] = decision.to_audit_dict()
        record["energy_estimate_wh"] = budget.total_wh
        if decision.selected_drone is None:
            record["disposition"] = decision.queue_disposition
            record["mission_state"] = "QUEUED"
            events.append({"time_s": virtual_time_s, "kind": "dispatch_deferred",
                           "job_id": job.job_id, "reasons": dict(decision.rejected_drones)})
            return False

        drone_id = decision.selected_drone
        soc_before = soc_by_drone[drone_id]
        assignment = registry.claim(drone_id, job.job_id, f"fleet-charging:{job.job_id}")
        available.remove(drone_id)
        record["drone_id"] = drone_id
        record["assignment_id"] = assignment.assignment_id
        record["events"].append("assignment_claimed")
        registry.transition(assignment.assignment_id, MissionState.PREPARING)
        registry.transition(assignment.assignment_id, MissionState.IN_PROGRESS)
        record["events"].extend(("mission_preparing", "flight_started"))
        events.append({"time_s": virtual_time_s, "kind": "flight_started",
                       "job_id": job.job_id, "drone_id": drone_id})

        mission = run_integrated_delivery(
            payload_kg=float(job.payload_kg),
            route_distance_m=float(job.route_distance_m),
            battery_wh=float(battery_wh),
            blocked_destination=job.blocked_destination,
            gust_abort_at_s=(None if job.gust_abort_at_s is None
                             else float(job.gust_abort_at_s)),
            return_payload_kg=float(job.return_item_kg or 0.0),
            seed=seed + index,
        )
        flight_time = (mission.outbound.elapsed_s if mission.outbound else 0.0)
        flight_time += mission.return_leg.elapsed_s if mission.return_leg else 0.0
        return_leg: dict[str, Any] | None = None
        if job.return_item_kg is not None:
            return_flight = mission.return_leg
            return_events = [event for event in mission.events
                             if event in {"return_item_loaded", "return_compartment_relocked",
                                          "return_item_delivered", "return_item_delivery_failed",
                                          "aircraft_disarmed"}
                             or event.startswith("return:")]
            return_leg = {
                "success": bool(mission.success and return_flight is not None),
                "mass_kg": float(job.return_item_kg),
                "events": return_events,
                "flight_state": return_flight.phase.value if return_flight else "NOT_STARTED",
                "reason": return_flight.reason if return_flight else mission.reason,
                "flight_elapsed_s": return_flight.elapsed_s if return_flight else 0.0,
            }
        mission_ok = mission.success
        virtual_time_s += flight_time
        finish_due_charges()
        energy_used = min(float(battery_wh) * soc_before, budget.total_wh)
        soc_on_return = max(0.0, soc_before - energy_used / float(battery_wh))
        soc_by_drone[drone_id] = soc_on_return
        record["flight"] = mission.to_dict()
        if return_leg is not None:
            record["return_item"] = return_leg
        record["battery"] = {"capacity_wh": float(battery_wh),
                             "soc_before": soc_before,
                             "energy_used_wh": energy_used,
                             "soc_on_return": soc_on_return,
                             "target_soc": float(target_soc),
                             "charge_rate_w": float(charge_rate_w)}
        if not mission_ok:
            registry.transition(assignment.assignment_id, MissionState.FAILED)
            available.add(drone_id)
            record["mission_state"] = MissionState.FAILED.value
            record["disposition"] = "MISSION_FAILED"
            record["events"].append("mission_failed")
            events.append({"time_s": virtual_time_s, "kind": "mission_failed",
                           "job_id": job.job_id, "drone_id": drone_id,
                           "reason": (return_leg or {}).get("reason", mission.reason)})
            return True

        for state in (MissionState.ARRIVED, MissionState.HANDOVER, MissionState.RETURNING):
            registry.transition(assignment.assignment_id, state)
        record["events"].extend(("delivery_completed", "return_home_completed"))
        charge_request = site.request(drone_id, soc_on_return)
        record["charge_request"] = {"token": charge_request.token,
                                     "state": charge_request.state.value,
                                     "held_state": RequestState.HELD.value,
                                     "resource_id": charge_request.resource_id}
        if charge_request.state != RequestState.HELD:
            registry.transition(assignment.assignment_id, MissionState.FAILED)
            available.add(drone_id)
            record["mission_state"] = MissionState.FAILED.value
            record["disposition"] = "CHARGER_CAPACITY_UNAVAILABLE"
            record["events"].append("charger_capacity_unavailable")
            return True

        registry.transition(assignment.assignment_id, MissionState.CHARGING)
        active = site.land_and_charge(drone_id)
        charge_energy = max(0.0, (float(target_soc) - soc_on_return) * float(battery_wh))
        duration = charge_energy / float(charge_rate_w) * 3600.0
        record["battery"].update({"charge_energy_wh": charge_energy,
                                  "charge_duration_s": duration,
                                  "soc_after_charge": soc_on_return})
        record["mission_state"] = MissionState.CHARGING.value
        record["events"].append("charging_started")
        record["charge_request"]["state"] = active.state.value
        events.append({"time_s": virtual_time_s, "kind": "charging_started",
                       "job_id": job.job_id, "drone_id": drone_id,
                       "pad_id": active.resource_id, "duration_s": duration,
                       "energy_wh": charge_energy})
        pending.append(_PendingCharge(virtual_time_s + duration, drone_id,
                                      assignment.assignment_id, record))
        return True

    queued = list(enumerate(jobs))
    deferred: list[tuple[int, FleetJob]] = []
    while queued:
        index, job = queued.pop(0)
        if not process(job, index):
            deferred.append((index, job))
    while deferred and pending:
        virtual_time_s = max(virtual_time_s, min(item.end_s for item in pending))
        finish_due_charges()
        queued, deferred = deferred, []
        while queued:
            index, job = queued.pop(0)
            if not process(job, index):
                deferred.append((index, job))
    for item in pending:
        virtual_time_s = max(virtual_time_s, item.end_s)
        finish_due_charges()

    ordered_rows = [rows[job.job_id] for job in jobs]
    return {
        "label": "SIMULATION RESULTS",
        "scenario": "cpu_fleet_dispatch_delivery_chargenetwork",
        "seed": seed,
        "jobs_submitted": len(jobs),
        "jobs_completed": sum(row["mission_state"] == MissionState.COMPLETED.value
                               for row in ordered_rows),
        "jobs_failed": sum(row["mission_state"] == MissionState.FAILED.value
                           for row in ordered_rows),
        "jobs_queued": sum(row["mission_state"] == "QUEUED" for row in ordered_rows),
        "virtual_elapsed_s": virtual_time_s,
        "records": ordered_rows,
        "events": events,
        "charge_site": site.snapshot(),
        "charging_model": {"rate_w": float(charge_rate_w), "target_soc": float(target_soc),
                           "initial_soc": float(initial_soc),
                           "duration": "constant-rate idealized simulation"},
        "limitations": ["sequential CPU event scheduler; flights do not run concurrently",
                        "in-memory assignment and ChargeNet state only",
                        "constant charging power; no temperature, taper, or aging model",
                        "no ROS/PX4/Isaac or physical charger integration"],
    }
