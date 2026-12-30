"""Validated mission lifecycle transitions."""
from enum import Enum

class MissionState(str, Enum):
    CREATED="CREATED"; VALIDATING="VALIDATING"; QUEUED="QUEUED"; ASSIGNED="ASSIGNED"
    PREPARING="PREPARING"; IN_PROGRESS="IN_PROGRESS"; ARRIVED="ARRIVED"; HANDOVER="HANDOVER"
    RETURNING="RETURNING"; CHARGING="CHARGING"; COMPLETED="COMPLETED"; ABORTED="ABORTED"; FAILED="FAILED"

TRANSITIONS = {
 MissionState.CREATED:{MissionState.VALIDATING, MissionState.ABORTED},
 MissionState.VALIDATING:{MissionState.QUEUED, MissionState.FAILED, MissionState.ABORTED},
 MissionState.QUEUED:{MissionState.ASSIGNED, MissionState.ABORTED},
 MissionState.ASSIGNED:{MissionState.PREPARING, MissionState.QUEUED, MissionState.ABORTED},
 MissionState.PREPARING:{MissionState.IN_PROGRESS, MissionState.FAILED, MissionState.ABORTED},
 MissionState.IN_PROGRESS:{MissionState.ARRIVED, MissionState.FAILED, MissionState.ABORTED},
 MissionState.ARRIVED:{MissionState.HANDOVER, MissionState.FAILED},
 MissionState.HANDOVER:{MissionState.RETURNING, MissionState.FAILED},
 MissionState.RETURNING:{MissionState.CHARGING, MissionState.COMPLETED, MissionState.FAILED},
 MissionState.CHARGING:{MissionState.COMPLETED, MissionState.FAILED},
}

def transition(current: MissionState, target: MissionState) -> MissionState:
    if target not in TRANSITIONS.get(current, set()): raise ValueError(f"invalid mission transition {current} -> {target}")
    return target

