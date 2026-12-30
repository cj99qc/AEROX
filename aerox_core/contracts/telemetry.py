"""Fail closed on stale telemetry and unavailable acquisition-time transforms."""
from __future__ import annotations

from dataclasses import dataclass, field
from threading import Lock
from typing import Callable

from aerox_core.geometry import StampedTransform
from aerox_core.time import CLOCK_DOMAINS, Clock, seconds

from .mission import MissionEnvelope

TransformLookup = Callable[[str, str, float], StampedTransform | bool | None]


@dataclass
class TelemetryGate:
    """One clock origin per gate, one high-water mark per producer stream.

    A failed lookup never consumes a sequence. Supply a Clock for a fresh age
    check after lookup, or pass seconds in this gate's domain for a fixed tick.
    """

    max_age_s: float
    clock_domain: str = "simulation"
    max_skew_s: float = 0.0
    allow_legacy: bool = True
    _last: dict[tuple[str, str, str], tuple[int, float]] = field(
        default_factory=dict, init=False, repr=False,
    )
    _lock: Lock = field(default_factory=Lock, init=False, repr=False)

    def __post_init__(self) -> None:
        seconds(self.max_age_s, "max_age_s")
        seconds(self.max_skew_s, "max_skew_s")
        if self.clock_domain not in CLOCK_DOMAINS:
            raise ValueError("unknown gate clock domain")
        if type(self.allow_legacy) is not bool:
            raise ValueError("allow_legacy must be a boolean")

    def accept(
        self, envelope: MissionEnvelope, now: float | Clock, expected_frame: str,
        transform_available: TransformLookup | None = None, *,
        image_frame: str | None = None, image_timestamp: float | None = None,
    ) -> tuple[bool, str]:
        """Check one envelope and, when provided, its image in the same clock domain.

        Explicit image frames always require a stamped result. A legacy boolean
        callback is accepted only for 0.1 callers without an image frame.
        """
        if not isinstance(envelope, MissionEnvelope):
            return False, "invalid mission envelope"
        if envelope.contract.is_legacy and not self.allow_legacy:
            return False, "legacy telemetry disabled"
        if envelope.data_validity != "VALID":
            return False, "telemetry marked invalid"
        if (envelope.clock_domain != self.clock_domain
                or isinstance(now, Clock) and now.domain != self.clock_domain):
            return False, "clock domain mismatch"
        if envelope.coordinate_frame != expected_frame:
            return False, "coordinate frame mismatch"
        if image_timestamp is not None and image_frame is None:
            return False, "missing image frame"
        if image_frame is not None:
            if not isinstance(image_frame, str) or not image_frame.strip():
                return False, "invalid image frame"
            if transform_available is None:
                return False, "transform unavailable at measurement timestamp"
        try:
            stamp = envelope.timestamp if image_timestamp is None else seconds(
                image_timestamp, "image_timestamp",
            )
        except ValueError:
            return False, "invalid image timestamp"
        if abs(stamp - envelope.timestamp) > self.max_skew_s:
            return False, "image and telemetry timestamp skew"

        if transform_available is not None:
            source = image_frame or envelope.coordinate_frame
            try:
                transform = transform_available(source, expected_frame, stamp)
            except (LookupError, OSError, RuntimeError, ValueError):
                return False, "transform unavailable at measurement timestamp"
            if isinstance(transform, StampedTransform):
                if (transform.source_frame != source or transform.target_frame != expected_frame
                        or transform.clock_domain != self.clock_domain or transform.timestamp != stamp):
                    return False, "transform frame, clock or timestamp mismatch"
            elif not (envelope.contract.is_legacy and image_frame is None and transform is True):
                return False, "transform unavailable at measurement timestamp"

        key = (envelope.drone_id, envelope.mission_id, envelope.source_id)
        with self._lock:
            try:
                current = seconds(now.now() if isinstance(now, Clock) else now, "now")
            except ValueError:
                return False, "invalid receiver time"
            age = current - envelope.timestamp
            if (age < 0 or age + envelope.data_freshness_s > self.max_age_s
                    or not 0 <= current - stamp <= self.max_age_s):
                return False, "telemetry stale or from future"
            previous = self._last.get(key)
            if previous is not None:
                sequence, timestamp = previous
                if envelope.sequence_number == sequence:
                    return False, "duplicate sequence"
                if envelope.sequence_number < sequence:
                    return False, "out-of-order sequence"
                if envelope.timestamp < timestamp:
                    return False, "out-of-order timestamp"
            self._last[key] = (envelope.sequence_number, envelope.timestamp)
            return True, "accepted"

