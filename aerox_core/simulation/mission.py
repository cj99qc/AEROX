"""Deterministic lightweight delivery round-trip vertical slice."""
from __future__ import annotations

from dataclasses import dataclass

from aerox_core.chargenet import ReservationBook
from aerox_core.fleet.lifecycle import MissionState, transition
from aerox_core.handover import HandoverMachine
from aerox_core.models.energy import EnergyModel
from aerox_core.safety.interlocks import SafetyState, evaluate_interlocks

@dataclass(frozen=True)
class MissionResult:
    success: bool
    state: MissionState
    events: tuple[str, ...]
    energy_wh: float
    reason: str

def run_delivery_round_trip(payload_kg: float=0.2, route_distance_m: float=500.0, battery_wh: float=120.0) -> MissionResult:
    events=[]
    state=MissionState.CREATED
    try:
        state=transition(state,MissionState.VALIDATING); events.append(state.value)
        if payload_kg < 0 or payload_kg > 0.5: raise ValueError("payload outside 0.00–0.50 kg acceptance range")
        model=EnergyModel(battery_capacity_wh=battery_wh)
        estimate=model.estimate(1.796+payload_kg,route_distance_m)
        if not estimate.feasible: raise ValueError("mission energy plus reserve exceeds battery budget")
        state=transition(state,MissionState.QUEUED); state=transition(state,MissionState.ASSIGNED)
        events.extend((state.value,"energy_checked"))
        state=transition(state,MissionState.PREPARING)
        allowed,why=evaluate_interlocks(SafetyState(False,True,payload_kg,battery_fraction=1.0-estimate.total_wh/battery_wh),"TAKEOFF")
        if not allowed: raise RuntimeError(why)
        state=transition(state,MissionState.IN_PROGRESS); events.append("takeoff")
        state=transition(state,MissionState.ARRIVED); state=transition(state,MissionState.HANDOVER)
        handover=HandoverMachine.create(
            "one-time-demo-token", 100.0, payload_mass_kg=payload_kg)
        loaded = dict(armed=False, motor_rpm=0.0, pad_clear=True,
                      power_available=True, network_available=True,
                      lid_closed=True, latch_confirmed=True,
                      measured_payload_mass_kg=payload_kg)
        handover.transition("DISARM", 1.0, **loaded)
        handover.transition("VERIFY_CODE", 2.0, "one-time-demo-token", **loaded)
        handover.transition("OPEN", 2.5, **(loaded | {"lid_closed": False}))
        empty = loaded | {"lid_closed": False, "measured_payload_mass_kg": 0.0}
        handover.transition("PARCEL_REMOVED", 3.0, **empty)
        relocked = empty | {"lid_closed": True}
        handover.transition("RELOCK", 4.0, **relocked)
        events.append("parcel_handover_relocked")
        state=transition(state,MissionState.RETURNING)
        book=ReservationBook(); book.hold("mission-return","drone-1","PAD_A",100.0,0.0); book.activate("mission-return", now=1.0)
        state=transition(state,MissionState.CHARGING); events.append("returned_and_charging")
        state=transition(state,MissionState.COMPLETED); events.append(state.value)
        return MissionResult(True,state,tuple(events),estimate.total_wh,"delivery round trip completed in lightweight simulation")
    except (ValueError,RuntimeError,PermissionError) as exc:
        if state not in (MissionState.FAILED,MissionState.ABORTED):
            try: state=transition(state,MissionState.FAILED)
            except ValueError: state=MissionState.FAILED
        events.append(state.value)
        return MissionResult(False,state,tuple(events),0.0,str(exc))

