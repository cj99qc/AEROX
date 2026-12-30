"""Lossless JSON transport helpers for the versioned AEROX mission envelope."""

from __future__ import annotations

from aerox_core.contracts import CONTRACT_FIELDS, MissionEnvelope


def encode_envelope(envelope: MissionEnvelope) -> str:
    """Return the canonical core JSON representation for ROS String transport."""
    if not isinstance(envelope, MissionEnvelope):
        raise TypeError("envelope must be an aerox_core MissionEnvelope")
    if tuple(envelope.contract.to_dict()) != CONTRACT_FIELDS:
        raise ValueError("mission contract fields do not match the 14-field schema")
    return envelope.to_json()


def decode_envelope(payload: str) -> MissionEnvelope:
    """Parse and validate a ROS payload using the core's strict wire validator."""
    envelope = MissionEnvelope.from_json(payload)
    if tuple(envelope.contract.to_dict()) != CONTRACT_FIELDS:
        raise ValueError("mission contract fields do not match the 14-field schema")
    return envelope
