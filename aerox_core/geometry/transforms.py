"""A simulator-independent sample returned by a timestamped transform lookup."""
from __future__ import annotations

from dataclasses import dataclass

from aerox_core.time import CLOCK_DOMAINS, seconds

from .frames import Quaternion, Vector3, rotate_vector, unit_quaternion, vector3


@dataclass(frozen=True)
class StampedTransform:
    """Map source points to target points as R(q) p + t at one exact instant."""

    source_frame: str
    target_frame: str
    timestamp: float
    translation: Vector3
    rotation: Quaternion
    clock_domain: str = "simulation"

    def __post_init__(self) -> None:
        for name in (self.source_frame, self.target_frame):
            if not isinstance(name, str) or not name.strip():
                raise ValueError("transform frame names must be nonempty")
        if self.clock_domain not in CLOCK_DOMAINS:
            raise ValueError("unknown transform clock domain")
        object.__setattr__(self, "timestamp", seconds(self.timestamp, "transform timestamp"))
        object.__setattr__(self, "translation", vector3(self.translation, "translation"))
        object.__setattr__(self, "rotation", unit_quaternion(self.rotation))

    def apply_vector(self, vector: Vector3) -> Vector3:
        return rotate_vector(self.rotation, vector)

    def apply_point(self, point: Vector3) -> Vector3:
        return vector3(a + b for a, b in zip(self.apply_vector(point), self.translation))
