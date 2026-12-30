"""End-to-end loaded delivery software scenario using the CPU 3D flight plant.

This joins two conventional flight legs, synthetic camera landing, the parcel
handover state machine, payload/energy interlocks, and a monitored gust abort.
It is a deterministic software simulation; it does not command PX4 or model a
physical latch, battery, parcel, or measured gust disturbance.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable

from aerox_core.fleet.lifecycle import MissionState, transition
from aerox_core.flight import FlightPhase, FlightResult, FlightSample, NavigationConfig, Waypoint, run_flight
from aerox_core.handover import HandoverMachine
from aerox_core.models.config import DEFAULT
from aerox_core.models.physics import step_quadrotor
from aerox_core.models.energy import EnergyModel
from aerox_core.safety.interlocks import SafetyState
from aerox_core.simulation.landing import PadApproach


@dataclass(frozen=True)
class IntegratedMissionResult:
    success: bool
    state: MissionState
    payload_kg: float
    outbound: FlightResult | None
    return_leg: FlightResult | None
    energy_estimate_wh: float
    events: tuple[str, ...]
    reason: str
    crosswind_m_s: tuple[float, float]
    blocked_destination: bool
    gust_abort_at_s: float | None
    outbound_trace: tuple[FlightSample, ...] = ()
    return_trace: tuple[FlightSample, ...] = ()
    return_payload_kg: float = 0.0

    def to_dict(self) -> dict:
        def flight_dict(result: FlightResult | None) -> dict | None:
            if result is None:
                return None
            return {
                "phase": result.phase.value,
                "position_m": list(result.position_m),
                "velocity_m_s": list(result.velocity_m_s),
                "elapsed_s": result.elapsed_s,
                "reached_waypoints": result.reached_waypoints,
                "events": list(result.events),
                "reason": result.reason,
                "max_tilt_rad": result.max_tilt_rad,
                "peak_rotor_rad_s": result.peak_rotor_rad_s,
                "energy_proxy_s": result.energy_proxy_s,
            }

        result = {
            "label": "SIMULATION RESULTS",
            "success": self.success,
            "state": self.state.value,
            "payload_kg": self.payload_kg,
            "return_payload_kg": self.return_payload_kg,
            "environment": {"steady_crosswind_m_s": list(self.crosswind_m_s),
                            "blocked_destination": self.blocked_destination,
                            "gust_abort_at_s": self.gust_abort_at_s,
                            "gust_plant_impulse_simulated": False},
            "energy_estimate_wh": self.energy_estimate_wh,
            "outbound": flight_dict(self.outbound),
            "return_leg": flight_dict(self.return_leg),
            "events": list(self.events),
            "reason": self.reason,
        }
        if self.outbound_trace or self.return_trace:
            def trace_dict(samples: tuple[FlightSample, ...]) -> list[dict]:
                return [{"time_s": sample.time_s,
                         "phase": sample.phase.value,
                         "position_m": list(sample.state.position_m),
                         "target_m": list(sample.target_m)}
                        for sample in samples]
            result["trajectory"] = {
                "outbound": trace_dict(self.outbound_trace),
                "return": trace_dict(self.return_trace),
            }
        return result


def run_integrated_delivery(
    *,
    payload_kg: float = 0.35,
    return_payload_kg: float = 0.0,
    route_distance_m: float = 20.0,
    battery_wh: float = 120.0,
    crosswind_m_s: tuple[float, float] = (2.0, 1.0),
    blocked_destination: bool = False,
    gust_abort_at_s: float | None = None,
    seed: int = 42,
    capture_trace: bool = False,
    plant_step: Callable = step_quadrotor,
    on_sample: Callable[[str, FlightSample], None] | None = None,
) -> IntegratedMissionResult:
    """Run loaded outbound, customer handover, and configurable return leg.

    ``gust_abort_at_s`` injects a threshold-crossing monitor event into the
    outbound flight callback. The wind force in the plant remains the configured
    steady crosswind; no unbounded gust impulse is applied by this scenario.
    ``blocked_destination`` makes the synthetic destination camera report a
    blocked pad, exercising the flight controller's return-home path.
    """
    if (not math.isfinite(payload_kg) or not 0 <= payload_kg <= DEFAULT.max_payload_kg
            or not math.isfinite(return_payload_kg)
            or not 0 <= return_payload_kg <= DEFAULT.max_payload_kg
            or not math.isfinite(route_distance_m) or route_distance_m <= 0
            or not math.isfinite(battery_wh) or battery_wh <= 0
            or len(crosswind_m_s) != 2 or not all(math.isfinite(v) for v in crosswind_m_s)
            or not isinstance(blocked_destination, bool)
            or not isinstance(capture_trace, bool)
            or (gust_abort_at_s is not None and
                (not math.isfinite(gust_abort_at_s) or gust_abort_at_s < 0))
            or type(seed) is not int):
        raise ValueError("invalid integrated mission configuration")
    if math.hypot(*crosswind_m_s) >= DEFAULT.safety.max_wind_m_s:
        raise ValueError("steady crosswind must remain below the configured wind limit")
    if route_distance_m >= DEFAULT.safety.geofence_radius_m:
        raise ValueError("route distance must remain inside the geofence")

    events: list[str] = []
    state = MissionState.CREATED
    outbound: FlightResult | None = None
    return_leg: FlightResult | None = None
    outbound_trace: list[FlightSample] = []
    return_trace: list[FlightSample] = []
    def observer(leg, trace):
        def emit(sample):
            if capture_trace:
                trace.append(sample)
            if on_sample is not None:
                on_sample(leg, sample)
        return emit if capture_trace or on_sample is not None else None

    estimate = EnergyModel(battery_capacity_wh=battery_wh).estimate(
        DEFAULT.empty_mass_kg + max(payload_kg, return_payload_kg), 2 * route_distance_m,
        wind_m_s=math.hypot(*crosswind_m_s),
    )
    try:
        state = transition(state, MissionState.VALIDATING)
        events.extend(("payload_validated", "energy_reserve_checked"))
        if not estimate.feasible:
            raise ValueError("round-trip energy estimate plus reserve exceeds battery budget")
        state = transition(state, MissionState.QUEUED)
        state = transition(state, MissionState.ASSIGNED)
        state = transition(state, MissionState.PREPARING)
        state = transition(state, MissionState.IN_PROGRESS)

        outbound_config = NavigationConfig(
            wind_m_s=(*crosswind_m_s, 0.0), max_duration_s=180.0,
        )
        destination_pad = PadApproach((route_distance_m, 0.0), seed=seed,
                                      blocked=blocked_destination)

        def gust_monitor(now: float, _aircraft) -> str | None:
            if gust_abort_at_s is not None and now >= gust_abort_at_s:
                return "gust_threshold_abort"
            return None

        outbound = run_flight(
            (Waypoint((route_distance_m, 0.0, outbound_config.hover_height_m)),),
            config=outbound_config,
            safety=SafetyState(False, True, payload_kg, battery_fraction=1.0),
            landing_guidance=destination_pad,
            abort_requested=gust_monitor if gust_abort_at_s is not None else None,
            plant_step=plant_step,
            observe=observer("outbound", outbound_trace),
        )
        events.extend(f"outbound:{event}" for event in outbound.events)
        if outbound.phase != FlightPhase.COMPLETED:
            state = transition(state, MissionState.ABORTED)
            return IntegratedMissionResult(False, state, payload_kg, outbound, None,
                                           estimate.total_wh, tuple(events), outbound.reason,
                                           crosswind_m_s, blocked_destination, gust_abort_at_s,
                                           tuple(outbound_trace), ())

        state = transition(state, MissionState.ARRIVED)
        state = transition(state, MissionState.HANDOVER)
        handover = HandoverMachine.create("integrated-demo-token", 100.0,
                                          payload_mass_kg=payload_kg)
        loaded = dict(armed=False, motor_rpm=0.0, pad_clear=True,
                      power_available=True, network_available=True,
                      lid_closed=True, latch_confirmed=True,
                      measured_payload_mass_kg=payload_kg)
        handover.transition("DISARM", 1.0, **loaded)
        handover.transition("VERIFY_CODE", 2.0, "integrated-demo-token", **loaded)
        handover.transition("OPEN", 2.5, **(loaded | {"lid_closed": False}))
        handover.transition("PARCEL_REMOVED", 3.0,
                            **(loaded | {"lid_closed": False,
                                         "measured_payload_mass_kg": 0.0}))
        handover.transition("RELOCK", 4.0,
                            **(loaded | {"measured_payload_mass_kg": 0.0}))
        events.extend(("parcel_removed_confirmed", "compartment_relocked"))
        if return_payload_kg > 0:
            events.extend(("return_item_loaded", "return_compartment_relocked"))
        state = transition(state, MissionState.RETURNING)

        hub_pad = PadApproach((0.0, 0.0), seed=seed + 10_000)
        return_config = NavigationConfig(
            wind_m_s=(-crosswind_m_s[0], -crosswind_m_s[1], 0.0),
            max_duration_s=180.0,
        )
        return_leg = run_flight(
            (Waypoint((0.0, 0.0, return_config.hover_height_m)),),
            config=return_config,
            safety=SafetyState(False, True, return_payload_kg, battery_fraction=0.5),
            origin_m=(route_distance_m, 0.0, 0.0),
            landing_guidance=hub_pad,
            plant_step=plant_step,
            observe=observer("return", return_trace),
        )
        events.extend(f"return:{event}" for event in return_leg.events)
        if return_payload_kg > 0:
            if return_leg.phase == FlightPhase.COMPLETED:
                events.extend(("return_item_delivered", "return_compartment_relocked",
                               "aircraft_disarmed"))
            else:
                events.append("return_item_delivery_failed")
        if return_leg.phase != FlightPhase.COMPLETED:
            state = transition(state, MissionState.FAILED)
            return IntegratedMissionResult(False, state, payload_kg, outbound,
                                           return_leg, estimate.total_wh,
                                           tuple(events), return_leg.reason,
                                           crosswind_m_s, blocked_destination, gust_abort_at_s,
                                           tuple(outbound_trace), tuple(return_trace), return_payload_kg)

        state = transition(state, MissionState.CHARGING)
        events.append("hub_touchdown_disarmed")
        state = transition(state, MissionState.COMPLETED)
        events.append("mission_completed")
        return IntegratedMissionResult(True, state, payload_kg, outbound,
                                       return_leg, estimate.total_wh,
                                       tuple(events), "loaded delivery and empty return completed",
                                       crosswind_m_s, blocked_destination, gust_abort_at_s,
                                       tuple(outbound_trace), tuple(return_trace), return_payload_kg)
    except (ValueError, RuntimeError, PermissionError) as exc:
        if state not in (MissionState.FAILED, MissionState.ABORTED):
            try:
                state = transition(state, MissionState.FAILED)
            except ValueError:
                state = MissionState.FAILED
        events.append(state.value)
        return IntegratedMissionResult(False, state, payload_kg, outbound,
                                       return_leg, estimate.total_wh,
                                       tuple(events), str(exc), crosswind_m_s,
                                       blocked_destination, gust_abort_at_s,
                                       tuple(outbound_trace), tuple(return_trace), return_payload_kg)
