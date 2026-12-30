"""Simulation-only Part 5 recovery router and bounded kinematic replay."""

from __future__ import annotations

from aerox_core.models.config import DEFAULT

from .fault_detection import Detection, RESERVE
from .fault_signals import Signals
from .faults import FaultCategory as Fault
from .interlocks import SafetyState, evaluate_interlocks


class Recovery:
    """Latch safety actions for one trial. No motor-cut or advisory input."""

    def __init__(self, *, prearm: bool = False, free_pad_x_m: float | None = 2.0):
        self.prearm = prearm
        self.pad = free_pad_x_m
        self.x = 0.0 if prearm else 3.0
        self.z = 0.0 if prearm else 2.0
        self.armed = not prearm
        self.operator_alert = False
        self.backup = False
        self.action = "PREARM" if prearm else "CRUISE"
        self._time: float | None = None
        self._hold_since: float | None = None
        self._faults: set[Fault] = set()
        self.events: list[dict] = []

    def _advance(self, dt: float) -> None:
        if self.action == "CRUISE":
            self.x += 1.5 * dt
        elif self.action in ("RTL", "DIVERT"):
            target = self.pad if self.action == "DIVERT" else 0.0
            step = DEFAULT.safety.max_speed_m_s * dt
            self.x += max(-step, min(step, target - self.x))
        elif self.action == "CONTROLLED_LAND":
            self.z = max(0.0, self.z - 0.8 * dt)
            if self.z <= 1e-9:
                self.z = 0.0
                self.armed = False

    def _route(self, s: Signals) -> str:
        if self.prearm:
            if s.timestamp_s < 2.0 or self.action == "BLOCK_ARM":
                return self.action
            ok, _ = evaluate_interlocks(SafetyState(
                armed=False, compartment_secured=s.lid_closed and s.latch_locked,
                payload_mass_kg=0.35, battery_fraction=s.soc, reserve_fraction=RESERVE,
                gust_m_s=abs(s.crosswind_m_s),
                blocking_faults=tuple(f.value for f in self._faults),
            ), "TAKEOFF")
            return "CLEARED_TO_ARM" if ok else "BLOCK_ARM"
        if not self.armed:
            return "LANDED"
        # Landing cannot be reversed by a later flag or a recovered channel.
        if (self.action == "CONTROLLED_LAND" or s.soc <= RESERVE
                or self._faults.intersection({Fault.MOTOR_ABNORMALITY, Fault.SENSOR_FAILURE,
                                              Fault.COMPARTMENT_LID_FAULT})):
            return "CONTROLLED_LAND"
        if self._faults.intersection({Fault.GNSS_DEGRADATION, Fault.WIND_DISTURBANCE}):
            if self._hold_since is None:
                self._hold_since = s.timestamp_s
            return "HOLD" if s.timestamp_s - self._hold_since < 1 - 1e-9 else "CONTROLLED_LAND"
        if self._faults.intersection({Fault.BATTERY_VOLTAGE_SAG, Fault.COMMUNICATION_LOSS}):
            divert = (Fault.BATTERY_VOLTAGE_SAG in self._faults and self.pad is not None
                      and abs(self.x - self.pad) < abs(self.x))
            target = self.pad if divert else 0.0
            if abs(self.x - target) < 1e-9:
                return "CONTROLLED_LAND"
            return "DIVERT" if divert else "RTL"
        return "CRUISE"

    def step(self, sample: Signals, detection: Detection) -> None:
        """Apply the previous command up to this timestamp, then decide."""
        t = sample.timestamp_s
        if self._time is not None:
            if t <= self._time:
                raise ValueError("recovery timestamps must increase strictly")
            self._advance(t - self._time)
        self._time = t
        self._faults.update(detection.deterministic)
        self.operator_alert = Fault.COMPARTMENT_LID_FAULT in self._faults
        self.backup = Fault.SENSOR_FAILURE in self._faults
        self.action = self._route(sample)
        bitmask = detection.fault_flags.bitmask
        if (not self.events or self.events[-1]["action"] != self.action
                or self.events[-1]["bitmask"] != bitmask):
            self.events.append({
                "timestamp_s": t, "action": self.action, "bitmask": bitmask,
                "x_m": round(self.x, 6), "altitude_m": round(self.z, 6),
                "armed": self.armed,
            })
