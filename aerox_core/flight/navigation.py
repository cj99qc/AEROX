"""Stateful waypoint and descent guidance for the 3D simulation plant."""
from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum
import math
from typing import Callable

from aerox_core.models.config import DEFAULT, positive
from aerox_core.models.physics import QuadrotorState, step_quadrotor
from aerox_core.safety.interlocks import SafetyState, evaluate_interlocks
from .control import NavigationConfig, Vector, control, limit_xy, velocity_reference


class FlightPhase(str, Enum):
    LANDED = "LANDED"
    TAKEOFF = "TAKEOFF"
    HOVER = "HOVER"
    WAYPOINT = "WAYPOINT"
    LANDING = "LANDING"
    RETURN_HOME = "RETURN_HOME"
    CANCELLED = "CANCELLED"
    COMPLETED = "COMPLETED"
    FAILED = "FAILED"


@dataclass(frozen=True)
class Waypoint:
    position_m: tuple[float, float, float]
    acceptance_radius_m: float = 0.20

    def __post_init__(self) -> None:
        if len(self.position_m) != 3 or not all(math.isfinite(v) for v in self.position_m):
            raise ValueError("waypoint must be a finite ENU 3-vector")
        if not positive(self.acceptance_radius_m) or self.position_m[2] <= 0:
            raise ValueError("waypoint altitude and acceptance radius must be positive")


@dataclass(frozen=True)
class FlightSample:
    time_s: float
    phase: FlightPhase
    state: QuadrotorState
    target_m: Vector
    command_rad_s: tuple[float, ...]


@dataclass(frozen=True)
class FlightResult:
    phase: FlightPhase
    position_m: Vector
    velocity_m_s: Vector
    elapsed_s: float
    reached_waypoints: int
    events: tuple[str, ...]
    reason: str
    max_tilt_rad: float = 0.0
    peak_rotor_rad_s: float = 0.0
    energy_proxy_s: float = 0.0


def run_flight(
    waypoints: tuple[Waypoint, ...] = (),
    *,
    config: NavigationConfig = NavigationConfig(),
    safety: SafetyState = SafetyState(False, True, 0.0),
    cancel_at_s: float | None = None,
    origin_m: Vector = (0.0, 0.0, 0.0),
    observe: Callable[[FlightSample], None] | None = None,
    landing_guidance: Callable[[float, QuadrotorState], Vector | None] | None = None,
    plant_step: Callable = step_quadrotor,
    stop_requested: Callable[[float], bool] | None = None,
    abort_requested: Callable[[float, QuadrotorState], str | None] | None = None,
    live_target: Callable[[float, QuadrotorState], Vector | None] | None = None,
    velocity_residual: Callable[[float, QuadrotorState, Vector, Vector], Vector] | None = None,
) -> FlightResult:
    """Fly ordered ENU waypoints. Cancellation brakes above the current XY before descent.

    A missing landing solution requests a hold and abort. Only an explicitly
    clear simulated surface can be used for normal or cancelled landings.
    """
    cfg = config
    limits = DEFAULT.safety
    if cancel_at_s is not None and (not math.isfinite(cancel_at_s) or cancel_at_s < 0):
        raise ValueError("invalid cancellation time")
    if len(origin_m) != 3 or not all(map(math.isfinite, origin_m)) or origin_m[2] != 0:
        raise ValueError("expected ground-level origin")
    state = QuadrotorState(position_m=origin_m, attitude_rad=(0.0, 0.0, cfg.yaw_rad))
    elapsed = peak = tilt = energy = 0.0
    events = []
    idx = 0

    def finish(outcome, reason):
        return FlightResult(outcome, state.position_m, state.velocity_m_s, elapsed,
                            idx, tuple(events), reason, tilt, peak, energy)

    def inside(pos):
        return math.hypot(*pos[:2]) <= limits.geofence_radius_m and 0 <= pos[2] <= limits.max_altitude_m

    allowed, reason = evaluate_interlocks(safety, "TAKEOFF")
    if not allowed:
        return finish(FlightPhase.FAILED, reason)
    if not inside(origin_m) or any(not inside(w.position_m) for w in waypoints):
        return finish(FlightPhase.FAILED, "route outside geofence")
    if math.hypot(*cfg.wind_m_s) > limits.max_wind_m_s:
        return finish(FlightPhase.FAILED, "wind exceeds limit")
    params = cfg.aircraft(safety.payload_mass_kg)
    if 4 * params.thrust_coefficient * params.max_rotor_speed_rad_s**2 < 2 * params.mass_kg * params.gravity_m_s2:
        return finish(FlightPhase.FAILED, "insufficient thrust margin")
    target = (*origin_m[:2], cfg.hover_height_m)
    phase = FlightPhase.TAKEOFF
    events.append("takeoff")
    cancelled = False
    abort_reason = None
    dwell = 0.0
    dt = cfg.dt_s
    for tick in range(math.floor(cfg.max_duration_s / dt + 1e-9)):
        pos, vel = state.position_m, state.velocity_m_s
        if abort_requested and not cancelled:
            abort_reason = abort_requested(elapsed, state)
            if abort_reason:
                events.append(abort_reason)
                events.append("return_home_locked")
                cancelled = True
                phase = FlightPhase.RETURN_HOME
                target = (*origin_m[:2], cfg.hover_height_m)
        if not cancelled and ((cancel_at_s is not None and elapsed >= cancel_at_s)
                              or (stop_requested and stop_requested(elapsed))):
            events.append("mission_cancelled_controlled_landing")
            cancelled = True
            phase = FlightPhase.LANDING
            target = (*pos[:2], 0.0)

        settled = math.hypot(*vel) <= cfg.settled_speed_m_s
        if phase == FlightPhase.RETURN_HOME and math.dist(target, pos) <= 0.05 and settled:
            phase = FlightPhase.LANDING
            target = origin_m
        if phase in (FlightPhase.TAKEOFF, FlightPhase.HOVER):
            if settled and math.dist(pos, target) <= 0.04:
                phase = FlightPhase.HOVER
                dwell += dt
            else:
                dwell = 0.0
            if dwell >= cfg.hover_s:
                events.append("hover_stable")
                phase = FlightPhase.WAYPOINT
        if phase == FlightPhase.WAYPOINT and live_target is not None:
            requested = live_target(elapsed, state)
            if requested is None:
                if math.dist(pos[:2], origin_m[:2]) > .2 or not settled:
                    return finish(FlightPhase.FAILED, "live landing outside home tolerance")
                phase = FlightPhase.LANDING
                target = origin_m
                events.append("landing")
            elif not inside(requested) or requested[2] <= 0:
                return finish(FlightPhase.FAILED, "invalid live target")
            else:
                target = requested
        elif phase == FlightPhase.WAYPOINT:
            if idx < len(waypoints):
                waypoint = waypoints[idx]
                target = waypoint.position_m
                if settled and math.dist(pos, target) <= waypoint.acceptance_radius_m:
                    events.append(f"waypoint_{idx}_reached")
                    idx += 1
            if idx == len(waypoints):
                events.append("landing")
                phase = FlightPhase.LANDING
                target = (*target[:2], 0.0)

        if phase == FlightPhase.LANDING and landing_guidance and not cancelled:
            solution = landing_guidance(elapsed, state)
            if solution is None or not inside(solution):
                events.append("hold_landing_aborted")
                abort_reason = "landing guidance unavailable or blocked"
                cancelled = True
                phase = FlightPhase.RETURN_HOME
                target = (*origin_m[:2], cfg.hover_height_m)
                events.append("return_home_locked")
            else:
                target = solution

        ref = velocity_reference(pos, target, cfg, phase == FlightPhase.LANDING)
        # Research policies may suggest a small waypoint-flight XY residual.
        # The ordinary controller and its speed/tilt/mixer clamps remain in charge.
        if velocity_residual is not None and phase == FlightPhase.WAYPOINT:
            residual = velocity_residual(elapsed, state, target, ref)
            if len(residual) != 3 or not all(math.isfinite(v) for v in residual):
                return finish(FlightPhase.FAILED, "invalid learned velocity residual")
            rx, ry = limit_xy(residual[0], residual[1], 0.25)
            rz = max(-0.25, min(0.25, residual[2]))
            ref = (ref[0] + rx, ref[1] + ry, ref[2] + rz)
        commands = control(state, params, cfg, ref, cfg.wind_m_s)
        try:
            state = plant_step(state, params, commands, dt, wind_m_s=cfg.wind_m_s)
        except ValueError as error:
            return finish(FlightPhase.FAILED, str(error))
        elapsed = (tick + 1) * dt
        peak = max(peak, *state.rotor_speed_rad_s)
        energy += dt * sum((s / params.max_rotor_speed_rad_s)**2 for s in state.rotor_speed_rad_s)
        roll, pitch, _ = state.attitude_rad
        tilt = max(tilt, math.acos(math.cos(roll) * math.cos(pitch)))
        if tilt > cfg.max_tilt_rad:
            return finish(FlightPhase.FAILED, "tilt limit exceeded")
        # Ground supports the craft during spool-up. Check pre-contact speed before landing.
        touchdown = phase == FlightPhase.LANDING and state.position_m[2] <= 0.005
        if touchdown:
            if math.hypot(*state.velocity_m_s) > cfg.settled_speed_m_s:
                return finish(FlightPhase.FAILED, "touchdown too fast")
            state = replace(state, position_m=(*state.position_m[:2], 0.0),
                            velocity_m_s=(0.0, 0.0, 0.0))
        elif state.position_m[2] < 0 and phase == FlightPhase.TAKEOFF:
            state = replace(state, position_m=origin_m, velocity_m_s=(0.0, 0.0, 0.0))
        if not inside(state.position_m):
            return finish(FlightPhase.FAILED, "geofence violation")
        if observe:
            observe(FlightSample(elapsed, phase, state, target, commands))
        if touchdown:
            events.extend(("landed_after_cancellation" if cancelled else "landed", "disarmed"))
            # Static ground support during spin-down. Zero RPM is confirmed
            # only after the first-order model falls below the brake threshold.
            while max(state.rotor_speed_rad_s) > 0.1:
                if elapsed + dt > cfg.max_duration_s:
                    return finish(FlightPhase.FAILED, "motor stop timeout")
                elapsed += dt
                speeds = tuple(w * math.exp(-dt / params.motor_time_constant_s)
                               for w in state.rotor_speed_rad_s)
                state = QuadrotorState(position_m=state.position_m, rotor_speed_rad_s=speeds,
                                       attitude_rad=(0, 0, state.attitude_rad[2]))
                if observe:
                    observe(FlightSample(elapsed, FlightPhase.LANDED, state, target, (0.0,) * 4))
            state = replace(state, rotor_speed_rad_s=(0.0,) * 4)
            events.append("motors_stopped")
            if observe:
                observe(FlightSample(elapsed, FlightPhase.LANDED, state, target, (0.0,) * 4))
            return finish(FlightPhase.CANCELLED if cancelled else FlightPhase.COMPLETED,
                          abort_reason or ("controlled landing completed" if cancelled else "waypoint mission completed"))
    return finish(FlightPhase.FAILED, "navigation timeout")
