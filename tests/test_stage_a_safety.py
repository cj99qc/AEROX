"""Deterministic Stage A safety acceptance harnesses (simulation-only)."""

from __future__ import annotations

import unittest
from dataclasses import dataclass

from aerox_core.handover import HandoverMachine, HandoverState
from aerox_core.safety import (
    FaultCategory,
    FaultEvent,
    FaultMonitor,
    SafetyState,
    evaluate_interlocks,
)


@dataclass(frozen=True)
class ConfusionCounts:
    tp: int = 0
    tn: int = 0
    fp: int = 0
    fn: int = 0


def evaluate_fault_monitor() -> dict[str, ConfusionCounts | dict[str, float | int]]:
    """Evaluate monitor severity decisions against seeded category scenarios.

    Ground truth is the scripted active/inactive event label. The monitor's
    declared detection is its deterministic blocking threshold (severity >=
    0.8). This measures that threshold path, not independent sensor detection.
    """
    report: dict[str, ConfusionCounts | dict[str, float | int | str | None]] = {}
    for category in FaultCategory:
        counts = ConfusionCounts()
        detected_by_threshold = 0
        records_cleared = 0
        # Fixed, reproducible cases: one hard fault, one sub-threshold active
        # condition, and two clean controls. Detection should only claim hard.
        cases = ((True, 0.9, 1.0), (True, 0.4, 2.0), (False, 0.0, 3.0), (False, 0.0, 4.0))
        for actual, severity, timestamp in cases:
            monitor = FaultMonitor()
            if actual:
                monitor.inject(FaultEvent(category, timestamp, severity, active=True))
            detected = category.value in monitor.blocking_fault_names()
            if actual and detected:
                counts = ConfusionCounts(counts.tp + 1, counts.tn, counts.fp, counts.fn)
                detected_by_threshold += 1
                monitor.clear(category)
                if category not in {event.category for event in monitor.active_faults()}:
                    records_cleared += 1
            elif actual:
                counts = ConfusionCounts(counts.tp, counts.tn, counts.fp, counts.fn + 1)
            elif detected:
                counts = ConfusionCounts(counts.tp, counts.tn, counts.fp + 1, counts.fn)
            else:
                counts = ConfusionCounts(counts.tp, counts.tn + 1, counts.fp, counts.fn)
        report[category.value] = {
            "tp": counts.tp, "tn": counts.tn, "fp": counts.fp, "fn": counts.fn,
            "measurement_type": "threshold_path_unit_check",
            "signal_detection_status": "NOT MEASURED BY THIS THRESHOLD CHECK",
            "detected_by_severity_threshold": detected_by_threshold,
            "fault_records_cleared": records_cleared,
            "sensor_detection_latency_s_mean": None,
            "recovery_success_count": None,
            "trials": 4,
        }
    return report


class StageAHandoverRedTeamTests(unittest.TestCase):
    """Six required hostile cases, each required to fail closed."""

    def readings(self, **changes):
        return dict(armed=False, motor_rpm=0, pad_clear=True, power_available=True,
                    network_available=True, latch_confirmed=True, lid_closed=True,
                    measured_payload_mass_kg=0.2) | changes

    def test_1_armed_unlock_is_blocked_by_hard_interlock(self):
        ok, _ = evaluate_interlocks(SafetyState(True, True, 0.2), "UNLOCK")
        self.assertFalse(ok)
        machine = HandoverMachine.create("2468", 10.0, payload_mass_kg=0.2)
        machine.transition("DISARM", 1.0, **self.readings())
        with self.assertRaises(PermissionError):
            machine.transition("VERIFY_CODE", 2.0, "2468", **self.readings(armed=True))
        self.assertEqual(machine.state, HandoverState.DISARMED)

    def test_2_wrong_code_does_not_unlock(self):
        machine = HandoverMachine.create("2468", 10.0, payload_mass_kg=0.2)
        machine.transition("DISARM", 1.0, **self.readings())
        with self.assertRaises(PermissionError):
            machine.transition("VERIFY_CODE", 2.0, "0000", **self.readings())
        self.assertEqual(machine.state, HandoverState.DISARMED)
        self.assertFalse(machine.used)

    def test_3_expired_code_does_not_unlock(self):
        machine = HandoverMachine.create("2468", 5.0, payload_mass_kg=0.2)
        machine.transition("DISARM", 1.0, **self.readings())
        with self.assertRaises(PermissionError):
            machine.transition("VERIFY_CODE", 5.1, "2468", **self.readings())
        self.assertEqual(machine.state, HandoverState.DISARMED)

    def test_4_replay_is_rejected_after_single_use(self):
        machine = HandoverMachine.create("2468", 10.0, payload_mass_kg=0.2)
        machine.transition("DISARM", 1.0, **self.readings())
        machine.transition("VERIFY_CODE", 2.0, "2468", **self.readings())
        with self.assertRaises(RuntimeError):
            machine.transition("VERIFY_CODE", 3.0, "2468", **self.readings())

    def test_5_parcel_removal_before_authorized_unlock_is_rejected(self):
        machine = HandoverMachine.create("2468", 10.0, payload_mass_kg=0.2)
        machine.transition("DISARM", 1.0, **self.readings())
        with self.assertRaises(RuntimeError):
            machine.transition("PARCEL_REMOVED", 2.0, **self.readings())
        self.assertEqual(machine.state, HandoverState.DISARMED)

    def test_6_relock_before_confirmed_removal_is_rejected(self):
        machine = HandoverMachine.create("2468", 10.0, payload_mass_kg=0.2)
        machine.transition("DISARM", 1.0, **self.readings())
        machine.transition("VERIFY_CODE", 2.0, "2468", **self.readings())
        with self.assertRaises(RuntimeError):
            machine.transition("RELOCK", 3.0, **self.readings(measured_payload_mass_kg=0.0))
        self.assertEqual(machine.state, HandoverState.UNLOCKED)

    def test_power_or_network_interruption_fails_closed_and_is_audited(self):
        for kwargs in ({"power_available": False}, {"network_available": False}):
            machine = HandoverMachine.create("2468", 10.0, payload_mass_kg=0.2)
            machine.transition("DISARM", 1.0, **self.readings())
            with self.assertRaises(PermissionError):
                machine.transition("VERIFY_CODE", 2.0, "2468", **self.readings(**kwargs))
            self.assertEqual(machine.state, HandoverState.DISARMED)
            self.assertEqual(machine.audit_events[-1].outcome, "DENIED")
            self.assertNotIn("2468", repr(machine.audit_events))

    def test_latch_failure_and_payload_still_present_prevent_completion(self):
        for kwargs in ({"latch_confirmed": False, "measured_payload_mass_kg": 0.0},
                       {"measured_payload_mass_kg": 0.2}):
            machine = HandoverMachine.create("2468", 10.0, payload_mass_kg=0.2)
            machine.transition("DISARM", 1.0, **self.readings())
            machine.transition("VERIFY_CODE", 2.0, "2468", **self.readings())
            machine.transition("OPEN", 2.5, **self.readings(lid_closed=False))
            with self.assertRaises(PermissionError):
                machine.transition("PARCEL_REMOVED", 3.0, **self.readings(lid_closed=False, **kwargs))
            self.assertEqual(machine.state, HandoverState.UNLOCKED)
            self.assertEqual(machine.audit_events[-1].outcome, "DENIED")

    def test_payload_outside_configured_limit_fails_closed(self):
        machine = HandoverMachine.create("2468", 10.0, payload_mass_kg=0.2, max_payload_kg=0.5)
        machine.transition("DISARM", 1.0, **self.readings())
        machine.transition("VERIFY_CODE", 2.0, "2468", **self.readings())
        machine.transition("OPEN", 2.5, **self.readings(lid_closed=False))
        with self.assertRaises(PermissionError):
            machine.transition("PARCEL_REMOVED", 3.0,
                               **self.readings(lid_closed=False, measured_payload_mass_kg=0.7))


class StageAFaultEvaluationTests(unittest.TestCase):
    def test_all_seven_categories_explicitly_report_threshold_only(self):
        report = evaluate_fault_monitor()
        self.assertEqual(set(report), {category.value for category in FaultCategory})
        for result in report.values():
            self.assertEqual((result["tp"], result["tn"], result["fp"], result["fn"]), (1, 2, 0, 1))
            self.assertEqual(result["measurement_type"], "threshold_path_unit_check")
            self.assertEqual(result["signal_detection_status"], "NOT MEASURED BY THIS THRESHOLD CHECK")
            self.assertIsNone(result["sensor_detection_latency_s_mean"])
            self.assertIsNone(result["recovery_success_count"])
            self.assertEqual(result["fault_records_cleared"], 1)

    def test_hard_faults_are_blocked_by_interlock_and_clean_state_is_allowed(self):
        for category in FaultCategory:
            monitor = FaultMonitor()
            monitor.inject(FaultEvent(category, 1.0, 0.9))
            allowed, _ = evaluate_interlocks(SafetyState(False, True, 0.2, blocking_faults=monitor.blocking_fault_names()), "TAKEOFF")
            self.assertFalse(allowed, category.value)
        allowed, _ = evaluate_interlocks(SafetyState(False, True, 0.2), "TAKEOFF")
        self.assertTrue(allowed)


if __name__ == "__main__":
    unittest.main()
