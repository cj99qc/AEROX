"""Reproducible, simulator-independent fleet and charging discrete-event twin."""
from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import math
import random
import statistics
from typing import Sequence


@dataclass(order=True, frozen=True)
class Event:
    time_s: float
    order: int
    kind: str = field(compare=False)
    payload: str = field(compare=False, default="")


class EventQueue:
    def __init__(self):
        self._heap: list[Event] = []
        self._counter = 0

    def schedule(self, time_s: float, kind: str, payload: str = "") -> None:
        if not math.isfinite(time_s) or time_s < 0:
            raise ValueError("event time must be finite and non-negative")
        heapq.heappush(self._heap, Event(time_s, self._counter, kind, payload))
        self._counter += 1

    def pop(self) -> Event:
        return heapq.heappop(self._heap)

    def __bool__(self):
        return bool(self._heap)


@dataclass(frozen=True)
class Hub:
    name: str
    x_m: float
    y_m: float
    drone_capacity: int | None = None
    charger_capacity: int | None = None


@dataclass(frozen=True)
class DemandZone:
    name: str
    x_m: float
    y_m: float
    weight: float = 1.0


@dataclass(frozen=True)
class TwinConfig:
    drones: int = 10
    chargers: int = 2
    requests: int = 1000
    mean_interarrival_s: float = 60.0
    flight_s: float = 900.0
    charge_s: float = 1200.0
    deadline_s: float = 1800.0
    cancellation_probability: float = 0.0
    outage_probability: float = 0.0
    # Hubs are (name, x_m, y_m[, drone_capacity, charger_capacity]).
    # Demand zones are (name, x_m, y_m, weight).
    # Empty collections retain the original single pooled-location behavior.
    hubs: tuple[tuple[str, float, float], ...] = ()
    demand_zones: tuple[tuple[str, float, float, float], ...] = ()
    weather_speed_mps: float = 0.0
    weather_direction_rad: float = 0.0
    weather_flight_time_per_mps: float = 0.0
    weather_charge_time_per_mps: float = 0.0
    weather_std_mps: float = 0.0
    distance_flight_time_per_m: float = 0.0

    def __post_init__(self):
        object.__setattr__(self, "hubs", tuple(
            (h.name, h.x_m, h.y_m, h.drone_capacity, h.charger_capacity)
            if isinstance(h, Hub) else tuple(h) for h in self.hubs
        ))
        object.__setattr__(self, "demand_zones", tuple((z.name, z.x_m, z.y_m, z.weight) if isinstance(z, DemandZone) else tuple(z) for z in self.demand_zones))
        if self.drones < 1 or self.chargers < 1 or self.requests < 0:
            raise ValueError("drones and chargers must be positive; requests non-negative")
        for name in ("mean_interarrival_s", "flight_s", "charge_s", "deadline_s"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        for name in ("cancellation_probability", "outage_probability", "weather_speed_mps",
                     "weather_direction_rad", "weather_flight_time_per_mps",
                     "weather_charge_time_per_mps", "weather_std_mps", "distance_flight_time_per_m"):
            if not math.isfinite(getattr(self, name)):
                raise ValueError(f"{name} must be finite")
        if not 0 <= self.cancellation_probability <= 1 or not 0 <= self.outage_probability <= 1:
            raise ValueError("probabilities must be in [0, 1]")
        if self.weather_speed_mps < 0 or self.weather_std_mps < 0 or self.distance_flight_time_per_m < 0:
            raise ValueError("weather speed, weather variation, and distance cost must be non-negative")
        if self.weather_flight_time_per_mps < 0 or self.weather_charge_time_per_mps < 0:
            raise ValueError("weather time sensitivities must be non-negative")
        if not math.isfinite(self.weather_direction_rad):
            raise ValueError("weather direction must be finite")
        hub_names = set()
        for hub in self.hubs:
            if len(hub) not in (3, 5) or not hub[0] or not all(math.isfinite(float(v)) for v in hub[1:3]):
                raise ValueError("each hub must have a name and finite x/y coordinates, optionally followed by drone and charger capacities")
            if hub[0] in hub_names:
                raise ValueError("hub names must be unique")
            hub_names.add(hub[0])
            if len(hub) == 5:
                for label, capacity in (("drone", hub[3]), ("charger", hub[4])):
                    if capacity is not None and (isinstance(capacity, bool) or not isinstance(capacity, int) or capacity < 0):
                        raise ValueError(f"hub {label} capacity must be a non-negative integer or None")
        zone_names = set()
        for zone in self.demand_zones:
            if len(zone) != 4 or not zone[0] or not all(math.isfinite(float(v)) for v in zone[1:]):
                raise ValueError("each demand zone must have a name, finite x/y, and weight")
            if zone[3] <= 0 or zone[0] in zone_names:
                raise ValueError("demand-zone names must be unique and weights positive")
            zone_names.add(zone[0])
        if self.demand_zones and not self.hubs:
            raise ValueError("spatial demand zones require at least one hub")
        if self.hubs:
            for index, (label, total) in enumerate((("drone", self.drones), ("charger", self.chargers))):
                capacities = [h[index + 3] if len(h) == 5 else None for h in self.hubs]
                configured = [capacity is not None for capacity in capacities]
                if any(configured) and not all(configured):
                    raise ValueError(f"configure {label} capacity for every hub or leave it unset for pooled behavior")
                if all(configured) and sum(capacities) != total:
                    raise ValueError(f"per-hub {label} capacities must sum to the configured total ({total})")
                if all(configured) and any(capacity < 1 for capacity in capacities):
                    raise ValueError(f"each hub must have at least one configured {label}")
            if any(len(h) == 5 and (h[3] is not None or h[4] is not None) for h in self.hubs) and not self.demand_zones:
                raise ValueError("per-hub capacities require demand zones for hub assignment")


def run_fleet_experiment(config: TwinConfig = TwinConfig(), seed: int = 0) -> dict[str, object]:
    """Run FCFS demand with earliest-ready dispatch and earliest-available charger assignment.

    Demand is assigned to the nearest hub. Per-hub resource pools are used when
    that capacity is configured for every hub; otherwise that resource is pooled.
    Wind direction is the direction the wind blows toward, in radians from +x.
    A route aligned into that wind receives headwind duration scaling.
    """
    rng = random.Random(seed)
    q = EventQueue()
    t = 0.0
    for i in range(config.requests):
        t += rng.expovariate(1.0 / config.mean_interarrival_s)
        q.schedule(t, "REQUEST", str(i))
    localized_drones = bool(config.hubs) and len(config.hubs[0]) == 5 and config.hubs[0][3] is not None
    localized_chargers = bool(config.hubs) and len(config.hubs[0]) == 5 and config.hubs[0][4] is not None
    drone_hubs = [h[0] for h in config.hubs] if localized_drones else ["pooled"]
    charger_hubs = [h[0] for h in config.hubs] if localized_chargers else ["pooled"]
    ready = {hub: [0.0] * (next(h[3] for h in config.hubs if h[0] == hub) if localized_drones else config.drones)
             for hub in drone_hubs}
    charger_free = {hub: [0.0] * (next(h[4] for h in config.hubs if h[0] == hub) if localized_chargers else config.chargers)
                    for hub in charger_hubs}
    flight_busy = {hub: [0.0] * len(pool) for hub, pool in ready.items()}
    charge_busy = {hub: [0.0] * len(pool) for hub, pool in charger_free.items()}
    served = cancelled = missed = 0
    waiting_s = []
    route_distances = []
    weather_speeds = []
    assignments: dict[str, int] = {}
    horizon = 0.0
    while q:
        ev = q.pop()
        horizon = max(horizon, ev.time_s)
        if ev.kind != "REQUEST":
            continue
        if rng.random() < config.cancellation_probability:
            cancelled += 1
            continue
        distance_m = 0.0
        hub_name = "pooled"
        if config.hubs and config.demand_zones:
            zone = rng.choices(config.demand_zones, weights=[z[3] for z in config.demand_zones], k=1)[0]
            hub = min(config.hubs, key=lambda h: (h[1] - zone[1]) ** 2 + (h[2] - zone[2]) ** 2)
            hub_name = hub[0]
            distance_m = 2.0 * math.hypot(hub[1] - zone[1], hub[2] - zone[2])
        drone_pool = ready[hub_name] if localized_drones else ready["pooled"]
        drone_key = hub_name if localized_drones else "pooled"
        idx = min(range(len(drone_pool)), key=lambda i: drone_pool[i])
        route_distances.append(distance_m)
        assignments[hub_name] = assignments.get(hub_name, 0) + 1
        wind = max(0.0, rng.gauss(config.weather_speed_mps, config.weather_std_mps))
        weather_speeds.append(wind)
        headwind_factor = 1.0
        if distance_m > 0 and wind > 0:
            route_angle = math.atan2(zone[2] - hub[2], zone[1] - hub[1])
            headwind_mps = max(0.0, -wind * math.cos(config.weather_direction_rad - route_angle))
            headwind_factor += config.weather_flight_time_per_mps * headwind_mps
        else:
            headwind_factor += config.weather_flight_time_per_mps * wind
        flight_duration = config.flight_s * headwind_factor + distance_m * config.distance_flight_time_per_m
        charge_base = config.charge_s * (1.0 + config.weather_charge_time_per_mps * wind)
        start = max(ev.time_s, drone_pool[idx])
        wait = start - ev.time_s
        waiting_s.append(wait)
        if wait + flight_duration > config.deadline_s:
            missed += 1
            continue
        flight_end = start + flight_duration
        charger_key = hub_name if localized_chargers else "pooled"
        local_chargers = charger_free[charger_key]
        cidx = min(range(len(local_chargers)), key=lambda i: local_chargers[i])
        charge_start = max(flight_end, local_chargers[cidx])
        outage = config.outage_probability > 0 and rng.random() < config.outage_probability
        charge_duration = charge_base * (2.0 if outage else 1.0)
        drone_pool[idx] = charge_start + charge_duration
        local_chargers[cidx] = drone_pool[idx]
        flight_busy[drone_key][idx] += flight_duration
        charge_busy[charger_key][cidx] += charge_duration
        served += 1
        horizon = max(horizon, drone_pool[idx])
    return {
        "seed": seed, "requests": config.requests, "served": served,
        "cancelled": cancelled, "missed_deadline": missed,
        "service_rate": served / config.requests if config.requests else 0.0,
        "mean_dispatch_wait_s": statistics.fmean(waiting_s) if waiting_s else 0.0,
        "dispatch_wait_sample_count": len(waiting_s),
        "dispatch_wait_population": "non-cancelled requests evaluated for dispatch, including deadline misses",
        "horizon_s": horizon,
        "fleet_utilization": sum(sum(pool) for pool in flight_busy.values()) / (config.drones * horizon) if horizon else 0.0,
        "charging_utilization": sum(sum(pool) for pool in charge_busy.values()) / (config.chargers * horizon) if horizon else 0.0,
        "mean_round_trip_distance_m": statistics.fmean(route_distances) if route_distances else 0.0,
        "mean_weather_speed_mps": statistics.fmean(weather_speeds) if weather_speeds else 0.0,
        "hub_assignments": assignments,
    }


def run_monte_carlo(config: TwinConfig = TwinConfig(), seeds: tuple[int, ...] = (0, 1, 2, 3, 4)) -> dict[str, object]:
    """Summarize distinct seeded runs; confidence intervals require at least two runs."""
    if not seeds:
        raise ValueError("at least one seed is required")
    if len(set(seeds)) != len(seeds):
        raise ValueError("seeds must be distinct")
    runs = [run_fleet_experiment(config, seed) for seed in seeds]
    metrics = ("service_rate", "mean_dispatch_wait_s", "fleet_utilization", "charging_utilization")
    summary = {}
    for metric in metrics:
        values = [float(run[metric]) for run in runs]
        mean = statistics.fmean(values)
        if len(values) > 1:
            margin = 1.96 * statistics.stdev(values) / math.sqrt(len(values))
            summary[metric] = {"mean": mean, "ci95_low": max(0.0, mean - margin), "ci95_high": mean + margin,
                               "ci95_status": "normal approximation; small-sample caveat"}
        else:
            summary[metric] = {"mean": mean, "ci95_low": None, "ci95_high": None,
                               "ci95_status": "unavailable: requires at least two independent runs"}
    return {"seeds": list(seeds), "runs": runs, "summary": summary,
            "assumptions": ["homogeneous Poisson arrivals", "demand zones sampled independently by configured weights", "each request uses its nearest hub; configured per-hub drone and charger capacities are enforced, while an unset capacity retains a globally pooled resource", "round-trip distance is twice straight-line hub-to-zone distance", "weather speed is independently sampled from a clipped normal distribution per non-cancelled request", "headwind component relative to outbound route direction scales flight duration; weather charge coefficient scales charging duration", "earliest-ready drone dispatch", "each flight selects the charger with the earliest free time in its configured local or pooled resource pool; explicit FIFO waiting queues are not modeled", "charger outages double the next charge duration", "no route obstacles, geography constraints, correlated weather, or inter-hub drone repositioning"],
            "configuration": {"hub_names": [h[0] for h in config.hubs], "hub_capacities": {h[0]: {"drones": h[3] if len(h) == 5 else None, "chargers": h[4] if len(h) == 5 else None} for h in config.hubs}, "demand_zone_names": [z[0] for z in config.demand_zones], "weather_speed_mps": config.weather_speed_mps, "weather_std_mps": config.weather_std_mps, "weather_direction_rad": config.weather_direction_rad},
            "measurements_are_simulated": True}


def run_delivery_experiment(requests: int, mean_interarrival_s: float, seed: int = 0) -> dict[str, float | int]:
    """Backward-compatible arrival-only experiment."""
    if requests < 0 or mean_interarrival_s <= 0:
        raise ValueError("invalid experiment parameters")
    rng = random.Random(seed)
    t = 0.0
    arrivals = []
    for _ in range(requests):
        t += rng.expovariate(1.0 / mean_interarrival_s)
        arrivals.append(t)
    return {"requests": requests, "seed": seed, "horizon_s": arrivals[-1] if arrivals else 0.0,
            "mean_interarrival_s": sum(b - a for a, b in zip(arrivals, arrivals[1:])) / (len(arrivals) - 1) if len(arrivals) > 1 else 0.0}
