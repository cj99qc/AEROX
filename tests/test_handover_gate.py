"""Simulation-only PDF pp. 24–25 and AEROX.md §10 regression tests."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, FrozenInstanceError
import hashlib
import json
import math
from threading import Barrier
import unittest

from aerox_core.handover import (
    CompartmentState, HandoverMachine, HandoverState, run_handover_cases,
)


TOKEN = "example-valid-credential"
LOADED = dict(armed=False, motor_rpm=0, pad_clear=True, power_available=True,
              network_available=True, lid_closed=True, latch_confirmed=True,
              measured_payload_mass_kg=0.35)
OPENED = LOADED | {"lid_closed": False}
EMPTY = OPENED | {"measured_payload_mass_kg": 0.0}
CLOSED = EMPTY | {"lid_closed": True}
STEPS = (
    ("DISARM", LOADED), ("VERIFY_CODE", LOADED), ("OPEN", OPENED),
    ("PARCEL_REMOVED", EMPTY), ("RELOCK", CLOSED), ("REARM", CLOSED),
)


def through(count, **options):
    gate = HandoverMachine.create(TOKEN, **({"expires_at": 100, "payload_mass_kg": 0.35} | options))
    for now, (action, readings) in enumerate(STEPS[:count], start=1):
        gate.transition(action, now, TOKEN if action == "VERIFY_CODE" else None, **readings)
    return gate


class PDFHandoverCases(unittest.TestCase):
    def test_valid_customer_code(self):
        gate = through(1)
        self.assertEqual(gate.transition("VERIFY_CODE", 2, TOKEN, **LOADED), HandoverState.UNLOCKED)
        self.assertTrue(gate.used)
        self.assertEqual(gate.compartment_state, CompartmentState.UNLOCKED)
        gate.transition("OPEN", 3, **OPENED)
        self.assertEqual(gate.compartment_state, CompartmentState.OPEN)
        self.assertEqual([e.action for e in gate.audit_events], ["DISARM", "VERIFY_CODE", "OPEN"])

    def test_code_while_armed(self):
        gate = through(1)
        with self.assertRaisesRegex(PermissionError, "MOTORS_UNSAFE"):
            gate.transition("VERIFY_CODE", 2, TOKEN, **(LOADED | {"armed": True}))
        self.assertEqual(gate.compartment_state, CompartmentState.LOCKED)
        self.assertFalse(gate.used)
        self.assertEqual(gate.audit_events[-1].outcome, "DENIED")

    def test_replayed_old_code(self):
        for last_step, readings in ((2, LOADED), (5, CLOSED)):
            with self.subTest(last_step=last_step):
                gate = through(last_step)
                with self.assertRaisesRegex(RuntimeError, "REPLAY"):
                    gate.transition("VERIFY_CODE", 6, TOKEN, **readings)
                self.assertTrue(gate.used)
                self.assertEqual(gate.compartment_state, CompartmentState.LOCKED)
                self.assertEqual(gate.audit_events[-1].outcome, "DENIED")
                self.assertEqual(sum(e.reason == "CODE_CONSUMED" for e in gate.audit_events), 1)

    def test_expired_code(self):
        gate = through(1, expires_at=5)
        for when, reason in ((5, "EXPIRED"), (5.1, "EXPIRED"), (4.9, "INVALID_TIME")):
            with self.assertRaisesRegex(PermissionError, reason):
                gate.transition("VERIFY_CODE", when, TOKEN, **LOADED)
            self.assertEqual(gate.audit_events[-1].reason, reason)
            self.assertEqual(gate.compartment_state, CompartmentState.LOCKED)
            self.assertFalse(gate.used)
        self.assertTrue(gate.audit_events[1].operator_alert)

    def test_brute_force_guesses(self):
        gate = through(1)
        for i in range(1, 6):
            with self.assertRaises(PermissionError):
                gate.transition("VERIFY_CODE", 1 + i, f"wrong-{i}", **LOADED)
            self.assertEqual(gate.failed_attempts, i)
            self.assertEqual(gate.audit_events[-1].operator_alert, i == 5)
            self.assertEqual(gate.state, HandoverState.COOLDOWN if i == 5 else HandoverState.DISARMED)
            self.assertEqual(gate.compartment_state, CompartmentState.LOCKED)
        self.assertEqual(gate.cooldown_until, 36)
        with self.assertRaises(RuntimeError):
            gate.transition("DISARM", 7, **LOADED)
        with self.assertRaisesRegex(PermissionError, "COOLDOWN_ACTIVE"):
            gate.transition("VERIFY_CODE", 35.999, TOKEN, **LOADED)
        self.assertFalse(gate.used)
        self.assertEqual(gate.failed_attempts, 5)
        self.assertEqual(gate.transition("VERIFY_CODE", 36, TOKEN, **LOADED), HandoverState.UNLOCKED)
        self.assertEqual(gate.failed_attempts, 0)
        self.assertIsNone(gate.cooldown_until)

    def test_lid_left_open_after_pickup(self):
        gate = through(4)
        with self.assertRaisesRegex(PermissionError, "REARM_BLOCKED"):
            gate.transition("REARM", 5, **EMPTY)
        with self.assertRaisesRegex(PermissionError, "LID_POSITION"):
            gate.transition("RELOCK", 6, **EMPTY)
        self.assertEqual(gate.compartment_state, CompartmentState.OPEN)
        with self.assertRaisesRegex(PermissionError, "REARM_BLOCKED"):
            gate.transition("REARM", 7, **CLOSED)
        gate.transition("RELOCK", 8, **CLOSED)
        self.assertEqual(gate.compartment_state, CompartmentState.LOCKED)
        self.assertEqual(gate.transition("REARM", 9, **CLOSED), HandoverState.RELOCKED)
        self.assertEqual(gate.audit_events[-1].reason, "REARM_PERMITTED")


class HandoverInterlocks(unittest.TestCase):
    def test_only_next_action_is_accepted_in_each_normal_phase(self):
        for count, (next_action, _) in enumerate(STEPS):
            for action, sample in STEPS + (("UNLOCK", LOADED), ("TAKEOFF", CLOSED)):
                with self.subTest(step=count, action=action):
                    gate = through(count)
                    if action == next_action:
                        gate.transition(action, 7, TOKEN if action == "VERIFY_CODE" else None, **sample)
                        self.assertEqual(gate.audit_events[-1].outcome, "ACCEPTED")
                    else:
                        with self.assertRaises((PermissionError, RuntimeError)):
                            gate.transition(action, 7, TOKEN, **sample)
                        self.assertEqual(gate.audit_events[-1].outcome, "DENIED")
                        self.assertEqual(gate.used, count >= 2)
                    self.assertEqual(len(gate.audit_events), count + 1)

    def test_every_required_reading_is_explicit_at_every_step(self):
        for count, (action, sample) in enumerate(STEPS):
            for key in sample:
                with self.subTest(action=action, omitted=key):
                    gate = through(count)
                    incomplete = sample.copy()
                    del incomplete[key]
                    with self.assertRaises(PermissionError):
                        gate.transition(action, 7, TOKEN, **incomplete)
                    self.assertEqual(gate.audit_events[-1].outcome, "DENIED")
                    self.assertEqual(gate.used, count >= 2)

    def test_unsafe_or_mistyped_readings_at_disarm_and_verify(self):
        for key, values in {
            "armed": [True, 0, "false"], "motor_rpm": [1, -1, math.nan, math.inf, False],
            "pad_clear": [False, 1, "true"], "power_available": [False, 1],
            "network_available": [False, 1], "latch_confirmed": [False, 1],
            "lid_closed": [False, 1], "measured_payload_mass_kg": [0, 0.2, 0.51, None],
        }.items():
            for bad in values:
                for count in (0, 1):
                    with self.subTest(key=key, value=bad, count=count):
                        gate = through(count)
                        with self.assertRaises(PermissionError):
                            gate.transition(STEPS[count][0], 2, TOKEN, **(LOADED | {key: bad}))
                        self.assertFalse(gate.used)
                        self.assertNotIn(gate.compartment_state, (CompartmentState.OPEN,
                                                                 CompartmentState.UNLOCKED))

    def test_fresh_zero_is_required_at_removal_relock_and_rearm(self):
        for count in (3, 4, 5):
            action, sample = STEPS[count]
            for mass in (None, False, -0.01, 0.001, 0.35, 0.6, math.nan, math.inf, "0"):
                with self.subTest(action=action, mass=mass):
                    gate = through(count)
                    with self.assertRaises(PermissionError):
                        gate.transition(action, 7, **(sample | {"measured_payload_mass_kg": mass}))
                    self.assertEqual(gate.audit_events[-1].outcome, "DENIED")

    def test_failed_latch_blocks_completion_even_after_retry(self):
        for count in (1, 2, 3, 4, 5):
            action, sample = STEPS[count]
            gate = through(count)
            with self.assertRaisesRegex(PermissionError, "LATCH_UNCONFIRMED"):
                gate.transition(action, 7, TOKEN, **(sample | {"latch_confirmed": False}))
            self.assertEqual(gate.compartment_state, CompartmentState.FAULT)
            self.assertTrue(gate.audit_events[-1].operator_alert)
            with self.assertRaisesRegex(PermissionError, "COMPARTMENT_FAULT"):
                gate.transition(action, 8, TOKEN, **sample)

    def test_lid_tamper_alert_before_code_and_after_relock(self):
        for count, action, reading in ((1, "TICK", OPENED), (5, "REARM", EMPTY)):
            gate = through(count)
            with self.assertRaisesRegex(PermissionError, "LID_TAMPER"):
                gate.transition(action, 7, **reading)
            self.assertEqual(gate.compartment_state, CompartmentState.FAULT)
            self.assertTrue(gate.audit_events[-1].operator_alert)
            with self.assertRaises(PermissionError):
                gate.transition("REARM", 8, **CLOSED)

    def test_interruption_deenergizes_closed_latch_and_never_claims_open_lid_locked(self):
        for fault in ({"power_available": False}, {"network_available": False},
                      {"pad_clear": False}, {"armed": True}, {"motor_rpm": 15}):
            for count, sample in ((1, LOADED), (2, LOADED), (3, OPENED), (4, EMPTY)):
                with self.subTest(fault=fault, count=count):
                    gate = through(count)
                    with self.assertRaises(PermissionError):
                        gate.transition("TICK", 5, **(sample | fault))
                    self.assertTrue(gate.audit_events[-1].operator_alert)
                    expected = CompartmentState.LOCKED if count <= 2 else CompartmentState.FAULT
                    self.assertEqual(gate.compartment_state, expected)
                    if count >= 2:
                        self.assertEqual(gate.state, HandoverState.ABORTED)
                        self.assertTrue(gate.used)
                        with self.assertRaises(PermissionError):
                            gate.transition("VERIFY_CODE", 6, TOKEN, **LOADED)

    def test_customer_absence_cannot_be_extended_by_ticks_or_late_code(self):
        gate = through(1, timeout_s=5)
        gate.transition("TICK", 5.9, **LOADED)
        with self.assertRaisesRegex(PermissionError, "CUSTOMER_TIMEOUT"):
            gate.transition("TICK", 6, **LOADED)
        self.assertFalse(gate.used)
        self.assertEqual(gate.state, HandoverState.TIMED_OUT)
        self.assertEqual(gate.compartment_state, CompartmentState.LOCKED)
        self.assertTrue(gate.audit_events[-1].operator_alert)
        with self.assertRaises(PermissionError):
            gate.transition("VERIFY_CODE", 7, TOKEN, **LOADED)

    def test_timeout_after_release_cannot_authorize_flight(self):
        for count, sample in ((2, LOADED), (3, OPENED), (4, EMPTY)):
            gate = through(count, timeout_s=5)
            with self.assertRaisesRegex(PermissionError, "HANDOVER_TIMEOUT"):
                gate.transition("TICK", 6, **sample)
            self.assertTrue(gate.used)
            self.assertEqual(gate.state, HandoverState.TIMED_OUT)
            self.assertEqual(gate.compartment_state, "LOCKED" if count == 2 else "FAULT")
            with self.assertRaises(PermissionError):
                gate.transition("REARM", 7, **CLOSED)
