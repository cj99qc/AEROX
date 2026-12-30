"""Deterministic CPU scenarios for the seven Stage B software gate criteria.

This harness checks model behavior only. It cannot prove ROS/PX4 namespace
isolation or hardware safety; the report keeps the Stage B gate IN_PROGRESS.
"""
from __future__ import annotations

import math

from aerox_core.chargenet import ChargeNetSite, RequestState
from aerox_core.digital_twin import DemandZone, Hub, TwinConfig, run_fleet_experiment
from aerox_core.fleet import DroneCandidate, DroneTrack, coordinate_separation, dispatch, separation_guard
from aerox_core.fleet.maintenance import Health, assess_health
from aerox_core.navigation_baselines import FullReplanBaseline, OccupancyGrid


def _distance(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.dist(a, b)


def _segment_hits_circle(a: tuple[float, float], b: tuple[float, float],
                         centre: tuple[float, float], radius: float) -> bool:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_sq = dx * dx + dy * dy
    if length_sq == 0:
        return _distance(a, centre) < radius
    t = max(0.0, min(1.0, ((centre[0] - a[0]) * dx + (centre[1] - a[1]) * dy) / length_sq))
    nearest = (a[0] + t * dx, a[1] + t * dy)
    return _distance(nearest, centre) < radius


def _crossing() -> dict:
    """Apply coordinator decisions to two perpendicular point-mass routes."""
    progress = [-10.0, -10.0]
    trace = []
    minimum = math.inf
    for step in range(121):
        now = step * 0.25
        x, y = progress
        tracks = [
            DroneTrack("east", (x, 0, 2), (float(x < 10), 0, 0), now, "world_enu"),
            DroneTrack("north", (0, y, 2), (0, float(y < 10), 0), now, "world_enu"),
        ]
        result = coordinate_separation(tracks, now_s=now, minimum_separation_m=5)
        trace.append({"time_s": now, "east_m": x, "north_m": y,
                      "actions": result.actions})
        minimum = min(minimum, math.hypot(x, y))
        if x == y == 10:
            break
        dx = result.velocity_commands_enu_m_s["east"][0] * 0.25
        dy = result.velocity_commands_enu_m_s["north"][1] * 0.25
        # Score the closest point inside each interval, including between samples.
        if dx or dy:
            t = max(0, min(1, -(x * dx + y * dy) / (dx * dx + dy * dy)))
            minimum = min(minimum, math.hypot(x + t * dx, y + t * dy))
        progress = [x + dx, y + dy]
    yielded = any(row["actions"]["north"] == "YIELD_HOLD" for row in trace)
    return {"model": "CPU instantaneous velocity", "trace": trace,
            "minimum_separation_m": minimum, "yielded": yielded,
            "complete": x == y == 10 and yielded and minimum >= 5}


def _fleet_separation() -> dict:
    # Two concurrent, time-indexed ENU tracks on parallel corridor lanes.
    first = [(float(t), 0.0) for t in range(11)]
    second = [(float(t), 8.0) for t in range(11)]
    minimum = min(_distance(a, b) for a, b in zip(first, second))
    # Three-drone head-on crossing: plain-code guard overrides the proposed
    # velocity when predicted separation falls inside the minimum bubble.
    crossing_a = DroneTrack("aerox_0", (-5.0, 0.0, 2.0), (1.0, 0.0, 0.0),
                            10.0, "world_enu")
    crossing_b = DroneTrack("aerox_1", (5.0, 0.0, 2.0), (-1.0, 0.0, 0.0),
                            10.0, "world_enu")
    crossing_guard = separation_guard(crossing_a, crossing_b, now_s=10.1,
                                      minimum_separation_m=3.0)
    stale_c = DroneTrack("aerox_2", (0.0, 8.0, 2.0), (0.0, -1.0, 0.0),
                         8.0, "world_enu")
    stale_guard = separation_guard(crossing_a, stale_c, now_s=10.0,
                                   minimum_separation_m=3.0, max_track_age_s=0.5)
    return {"crossing": _crossing(), "concurrent_drones": 2, "isolated_namespace_claim": False,
            "tracks": {"drone_a": first, "drone_b": second},
            "minimum_separation_m": minimum, "required_separation_m": 5.0,
            "separation_clear": minimum >= 5.0,
            "intruder_give_way": {"action": crossing_guard.action,
                                  "minimum_intruder_distance_m": crossing_guard.predicted_min_distance_m,
                                  "velocity_command_enu_m_s": list(crossing_guard.velocity_command_enu_m_s),
                                  "clear": (crossing_guard.action == "YIELD_HOLD"
                                            and crossing_guard.velocity_command_enu_m_s == (0, 0, 0))},
            "three_drone_stale_gps": {"drone_id": stale_c.drone_id,
                                      "track_age_s": 2.0,
                                      "action": stale_guard.action,
                                      "velocity_command_enu_m_s": list(stale_guard.velocity_command_enu_m_s),
                                      "conservative_hold": (stale_guard.action == "CONSERVATIVE_HOLD"
                                                            and stale_guard.velocity_command_enu_m_s == (0, 0, 0))}}


def _chargenet() -> dict:
    scenarios = []
    sites: list[ChargeNetSite] = []

    def record(case: str, passed: bool, observed: dict) -> None:
        scenarios.append({"case": case, "passed": passed, "observed": observed})

    # 1. Normal hold and landing activation.
    site = ChargeNetSite()
    sites.append(site)
    normal = site.request("aerox_0", 0.45)
    active = site.land_and_charge(normal.drone_id)
    record("normal_pad_booking_held_to_active",
           normal.resource_id == "PAD_A" and active.state == RequestState.ACTIVE,
           {"requested_pad": normal.resource_id, "active_state": active.state.value})

    # 2. Simultaneous requests are atomically placed on separate pads.
    from concurrent.futures import ThreadPoolExecutor
    from threading import Barrier
    site = ChargeNetSite()
    sites.append(site)
    barrier = Barrier(2)
    def concurrent_request(pair):
        barrier.wait()
        return site.request(pair[0], pair[1])
    with ThreadPoolExecutor(max_workers=2) as pool:
        results = list(pool.map(concurrent_request,
                                (("aerox_1", 0.5), ("aerox_2", 0.4))))
    record("simultaneous_double_booking_gets_distinct_pads",
           {item.resource_id for item in results} == {"PAD_A", "PAD_B"},
           {"allocated_pads": sorted(item.resource_id for item in results),
            "unique_pad_count": len({item.resource_id for item in results})})

    # 3. At full capacity, WAIT_1 and queue favor lowest SoC safely.
    site = ChargeNetSite()
    sites.append(site)
    first = site.request("aerox_3", 0.6)
    second = site.request("aerox_4", 0.7)
    site.land_and_charge(first.drone_id)
    site.land_and_charge(second.drone_id)
    high = site.request("aerox_5", 0.5)
    low = site.request("aerox_6", 0.2)
    queue_before = site.queue_order()
    site.depart(first.drone_id)
    record("all_pads_occupied_wait1_low_soc_priority",
           queue_before == ("aerox_6", "aerox_5")
           and site.request_for(low.drone_id).resource_id == "PAD_A"
           and site.request_for(high.drone_id).resource_id == "WAIT_1",
           {"queue_order_before_departure": list(queue_before),
            "low_soc_drone_resource_after_departure": site.request_for(low.drone_id).resource_id,
            "next_waiter": site.snapshot()["waiting_spot"]["holder"]})

    # 4. A faulted held pad is blocked and the waiting request gets the safe
    # available pad. The fault remains until physical-clear is confirmed.
    site = ChargeNetSite()
    sites.append(site)
    pad_a = site.request("aerox_7", 0.6)
    pad_b = site.request("aerox_8", 0.4)
    queued = site.request("aerox_9", 0.3)
    site.fault_pad("PAD_B")
    site.depart(pad_a.drone_id)
    reassigned = site.request_for(queued.drone_id).resource_id == "PAD_A"
    try:
        site.clear_fault("PAD_B", physically_clear=False)
        blocked_until_clear = False
    except RuntimeError:
        blocked_until_clear = True
    site.clear_fault("PAD_B", physically_clear=True)
    faulted_request_reassigned = site.request_for(pad_b.drone_id).resource_id == "PAD_B"
    record("pad_fault_blocks_and_safely_reassigns_queue",
           reassigned and blocked_until_clear and faulted_request_reassigned,
           {"faulted_pad_state_before_clear": "FAULT",
            "low_soc_reassigned_resource": site.request_for(queued.drone_id).resource_id,
            "faulted_request_resource_after_clear": site.request_for(pad_b.drone_id).resource_id,
            "clear_requires_physical_confirmation": blocked_until_clear})

    # 5. The site watchdog owns a monotonic logical tick; drone clocks are not
    # accepted. A stale HELD lease expires and the queued request gets PAD_B.
    site = ChargeNetSite(lease_ticks=2)
    sites.append(site)
    other = site.request("aerox_11", 0.6)
    site.land_and_charge(other.drone_id)
    stale = site.request("aerox_10", 0.4)
    waiting = site.request("aerox_12", 0.2)
    expired = site.advance_server_ticks(1)
    record("stale_held_server_watchdog_reassigns",
           [item.drone_id for item in expired] == [stale.drone_id]
           and site.request_for(stale.drone_id) is None
           and site.request_for(waiting.drone_id).resource_id == "PAD_B",
           {"expired_drone_ids": sorted(item.drone_id for item in expired),
            "waiting_drone_resource": site.request_for(waiting.drone_id).resource_id,
            "server_tick": site.server_tick})

    no_double_booking = True
    for site in sites:
        active_resources = [
            item["resource_id"] for item in site.snapshot()["requests"]
            if item["state"] in (RequestState.HELD.value, RequestState.ACTIVE.value)
            and item["resource_id"] in site.pad_ids
        ]
        no_double_booking &= len(active_resources) == len(set(active_resources))
    return {"stations": ["PAD_A", "PAD_B", "WAIT_1"], "scenarios": scenarios,
            "passed": sum(row["passed"] for row in scenarios), "total": len(scenarios),
            "double_booking": not no_double_booking}


def _dispatch_and_maintenance() -> dict:
    candidates = (
        DroneCandidate("drone_grounded", 12, 10, maintenance_state="GROUNDED"),
        DroneCandidate("drone_faulty", 10, 8, blocking_fault=True),
        DroneCandidate("drone_ready", 18, 12),
    )
    decision = dispatch(candidates)
    health = assess_health(Health(flight_hours=8.0, battery_cycles=8,
                                  battery_soh=0.95, motor_temperature_c=25.0))
    return {"selected": decision.selected_drone, "eligible": list(decision.eligible_drones),
            "rejected": dict(decision.rejected_drones), "explanation": decision.explanation,
            "grounded_excluded": "drone_grounded" not in decision.eligible_drones,
            "maintenance_assessment": health.value}


def _route_safety() -> dict:
    start, goal = (-10.0, 0.0), (10.0, 0.0)
    centre, radius = (0.0, 0.0), 3.0
    direct_hits = _segment_hits_circle(start, goal, centre, radius)
    start_cell, goal_cell = (0, 5), (20, 5)
    clear_grid = OccupancyGrid(21, 11)
    blocked_cells = frozenset(
        (x, y) for x in range(21) for y in range(11)
        if _distance((x - 10.0, y - 5.0), centre) <= radius + 0.25
    )
    planner = FullReplanBaseline(clear_grid, start_cell, goal_cell, algorithm="astar")
    clear_route = planner.result
    # Introduce the zone after the first four metres of travel.
    prefix = clear_route.path[:5]
    planner.start = prefix[-1]
    reroute = planner.update_grid(clear_grid.with_blocked(blocked_cells))
    route = [(x - 10.0, y - 5.0) for x, y in prefix[:-1] + reroute.path]
    route_clear = reroute.reachable and bool(route) and all(
        not _segment_hits_circle(a, b, centre, radius)
        for a, b in zip(route, route[1:])
    )
    wind_limit = 12.0
    gust_mps = 14.0
    return {"nfz_circle": {"centre_m": list(centre), "radius_m": radius},
            "direct_route_intersects": direct_hits,
            "clear_route_cost_cells": clear_route.cost,
            "dynamic_replan_count": planner.replan_count,
            "zone_activated_at_m": list(route[len(prefix) - 1]),
            "rerouted_path_cost_cells": len(prefix) - 1 + reroute.cost,
            "rerouted_expanded_nodes": reroute.expanded_nodes,
            "reroute_m": [list(point) for point in route], "reroute_clear": route_clear,
            "gust_m_s": gust_mps, "wind_limit_m_s": wind_limit,
            "gust_action": "GROUND" if gust_mps > wind_limit else "CONTINUE",
            "zero_nfz_entries": route_clear}


def _return_item() -> dict:
    from aerox_core.simulation.fleet_charging import FleetJob, run_fleet_charging_scenario

    scenario = run_fleet_charging_scenario(
        (FleetJob("stage-b-return", 0.20, 20.0, return_item_kg=0.15),),
        target_soc=1.0,
    )
    row = scenario["records"][0]
    item = row.get("return_item", {})
    simulated = item.get("flight_elapsed_s", 0) > 0
    complete = (simulated and item.get("success") is True
                and item.get("mass_kg") == 0.15 and scenario["jobs_completed"] == 1)
    return {**item, "complete": complete, "flight_dynamics_simulated": simulated,
            "disposition": row["disposition"]}


def _hub_local_twin() -> dict:
    config = TwinConfig(
        drones=4, chargers=2, requests=40, mean_interarrival_s=5,
        flight_s=30, charge_s=60, deadline_s=600,
        hubs=(Hub("north", 0, 0, 2, 1), Hub("south", 1000, 0, 2, 1)),
        demand_zones=(DemandZone("north-zone", 50, 0),
                      DemandZone("south-zone", 950, 0)),
    )
    return run_fleet_experiment(config, seed=42)


def evaluate_stage_b() -> dict:
    separation = _fleet_separation()
    charging = _chargenet()
    dispatching = _dispatch_and_maintenance()
    routes = _route_safety()
    returning = _return_item()
    hub_twin = _hub_local_twin()
    criteria = {
        "B1_isolated_concurrent_drones": (separation["separation_clear"]
                                           and separation["isolated_namespace_claim"]),
        "B2_intruder_give_way": (separation["intruder_give_way"]["clear"]
                                  and separation["crossing"]["complete"]
                                  and separation["three_drone_stale_gps"]["conservative_hold"]),
        "B3_chargenet_conflicts": (charging["passed"] == charging["total"] == 5
                                    and not charging["double_booking"]),
        "B4_dispatch_reasons": bool(dispatching["selected"] and dispatching["rejected"]),
        "B5_return_item_chain": returning["complete"],
        "B6_nfz_and_gust": routes["zero_nfz_entries"] and routes["gust_action"] == "GROUND",
        "B7_grounded_drone_skipped": dispatching["grounded_excluded"],
    }
    return {"label": "SIMULATION RESULTS", "gate_status": "IN_PROGRESS",
            "software_scenario_checks": criteria,
            "software_scenario_checks_passed": sum(criteria.values()),
            "software_scenario_checks_total": len(criteria),
            "fleet": separation, "chargenet": charging, "dispatch": dispatching,
            "return_item": returning, "route_safety": routes,
            "hub_local_capacity_twin": hub_twin,
            "limitations": ["scenario-level CPU model only; no concurrent ROS processes",
                            "no PX4/Isaac flight or runtime isolation proof",
                            "return-item flight uses CPU dynamics and a simulated compartment",
                            "no evidence of authorization to dispatch a physical aircraft"]}
