import json
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor

from aerox_core.contracts import MissionContract, MissionEnvelope
from aerox_core.fleet.dispatch import DroneCandidate, dispatch
from aerox_core.operator_api import (
    AuthorizationError,
    IdempotencyConflict,
    OperatorService,
    Principal,
    Role,
)


def sample_envelope(mission_id="mission-a", sequence=0):
    contract = MissionContract(
        (1, 2, 3), (0, 0, 0), (1, 0, 0, 0), "HOVER", {"soc": 0.8},
        0.2, (0, 0, 0), (), "SECURED", {"id": "job-a"}, None, "FREE", (), "READY",
    )
    return MissionEnvelope(contract, "0.1", "drone-a", "sim", mission_id, sequence, float(sequence))


class OperatorApiTests(unittest.TestCase):
    def setUp(self):
        self.service = OperatorService()
        self.customer_a = Principal("customer-a-user", Role.CUSTOMER, "customer-a")
        self.customer_b = Principal("customer-b-user", Role.CUSTOMER, "customer-b")
        self.operator = Principal("operator-1", Role.OPERATOR)
        self.admin = Principal("admin-1", Role.ADMIN)

    def test_customer_replay_is_scoped_and_sequence_ordered(self):
        first = self.service.append_mission(self.operator, "customer-a", sample_envelope(sequence=0))
        self.service.append_mission(self.operator, "customer-b", sample_envelope("mission-b", 1))
        second = self.service.append_mission(self.operator, "customer-a", sample_envelope("mission-a", 2))

        replay = self.service.replay_customer(self.customer_a, "customer-a")
        self.assertEqual([event.sequence for event in replay], [first.sequence, second.sequence])
        self.assertEqual([event.event_type for event in replay], ["mission.snapshot"] * 2)
        self.assertEqual(self.service.replay_customer(self.customer_a, "customer-a", after_sequence=first.sequence),
                         (second,))
        self.assertEqual(self.service.replay_customer(self.customer_b, "customer-b")[0].customer_id,
                         "customer-b")

    def test_customer_cannot_replay_another_customer(self):
        self.service.append_mission(self.operator, "customer-b", sample_envelope())
        with self.assertRaises(AuthorizationError):
            self.service.replay_customer(self.customer_a, "customer-b")

    def test_customer_replay_does_not_expose_scoped_dispatch_audit(self):
        decision = dispatch((DroneCandidate("drone-a", 10.0, 4.0, predicted_cost=3.0),))
        audit = self.service.append_dispatch_audit(self.operator, "customer-a", decision)
        self.assertEqual(self.service.replay_customer(self.customer_a, "customer-a"), ())
        for reviewer in (self.operator, self.admin):
            with self.subTest(role=reviewer.role):
                self.assertEqual(self.service.replay_customer(reviewer, "customer-a"), (audit,))
                self.assertEqual(self.service.replay_customer(reviewer, "customer-b"), ())

    def test_replay_filters_before_pagination_and_preserves_global_cursor(self):
        decision = dispatch((DroneCandidate("drone-a", 10.0, 4.0),))
        self.service.append_dispatch_audit(self.operator, "customer-a", decision)
        first = self.service.append_mission(self.operator, "customer-a", sample_envelope())
        self.service.append_mission(self.operator, "customer-b", sample_envelope("mission-b"))
        self.service.append_dispatch_audit(self.operator, "customer-a", decision)
        second = self.service.append_mission(self.operator, "customer-a", sample_envelope(sequence=1))
        replay = self.service.replay_customer
        self.assertEqual(replay(self.customer_a, "customer-a", limit=1), (first,))
        self.assertEqual(replay(self.customer_a, "customer-a", limit=2), (first, second))
        self.assertEqual(replay(self.customer_a, "customer-a", after_sequence=first.sequence, limit=1),
                         (second,))
        self.assertEqual(replay(self.customer_a, "customer-a", after_sequence=second.sequence), ())

    def test_customer_cannot_append_or_read_dispatch_audits(self):
        with self.assertRaises(AuthorizationError):
            self.service.append_mission(self.customer_a, "customer-a", sample_envelope())
        with self.assertRaises(AuthorizationError):
            self.service.read_dispatch_audits(self.customer_a)

    def test_dispatch_audit_is_operator_admin_only_and_strict_json(self):
        decision = dispatch((DroneCandidate("drone-a", 10.0, 4.0),))
        event = self.service.append_dispatch_audit(self.operator, "customer-a", decision)
        self.assertEqual(event.event_type, "dispatch.audit")
        self.assertEqual(self.service.read_dispatch_audits(self.admin), (event,))
        self.assertEqual(json.loads(event.to_json())["payload"]["selected_drone"], "drone-a")
        with self.assertRaises(AuthorizationError):
            self.service.read_dispatch_audits(self.customer_a)

    def test_event_payload_is_a_copy_and_log_is_append_only(self):
        event = self.service.append_mission(self.operator, "customer-a", sample_envelope())
        payload = event.payload
        payload["mission_envelope"]["mission_id"] = "changed"
        self.assertEqual(event.payload["mission_envelope"]["mission_id"], "mission-a")
        self.assertEqual(event.sequence, 1)
        self.assertEqual(self.service.event_count, 1)

    def test_invalid_replay_cursor_and_limit_rejected(self):
        with self.assertRaises(ValueError):
            self.service.replay_customer(self.customer_a, "customer-a", after_sequence=True)
        with self.assertRaises(ValueError):
            self.service.replay_customer(self.customer_a, "customer-a", limit=0)

    def test_estop_is_high_priority_simulation_event_without_flight_authority(self):
        event = self.service.priority_estop(self.operator, command_id="stop-1", reason="test scenario")
        payload = event.payload
        self.assertEqual(event.event_type, "operator.estop.requested")
        self.assertIsNone(event.customer_id)
        self.assertEqual(payload["priority"], "HIGH")
        self.assertTrue(payload["simulation_only"])
        self.assertFalse(payload["flight_authority"])
        self.assertEqual(payload["command"], "PRIORITY_ESTOP")
        self.assertEqual(json.loads(event.to_json())["schema_version"], 1)

    def test_estop_retry_is_idempotent_and_conflicting_reuse_fails(self):
        first = self.service.priority_estop(self.operator, command_id="stop-2", reason="test")
        retry = self.service.priority_estop(self.operator, command_id="stop-2", reason="test")
        self.assertIs(retry, first)
        self.assertEqual(self.service.event_count, 1)
        with self.assertRaises(IdempotencyConflict):
            self.service.priority_estop(self.operator, command_id="stop-2", reason="different")

    def test_concurrent_estop_retries_append_exactly_one_event(self):
        barrier = threading.Barrier(12)

        def request():
            barrier.wait()
            return self.service.priority_estop(self.admin, command_id="parallel-stop", reason="same request")

        with ThreadPoolExecutor(max_workers=12) as pool:
            results = list(pool.map(lambda _: request(), range(12)))
        self.assertTrue(all(event is results[0] for event in results))
        self.assertEqual(self.service.event_count, 1)
        self.assertEqual(results[0].sequence, 1)

    def test_customer_cannot_issue_estop_and_role_context_is_explicit(self):
        with self.assertRaises(AuthorizationError):
            self.service.priority_estop(self.customer_a, command_id="stop-3", reason="no")
        with self.assertRaises(AuthorizationError):
            self.service.read_dispatch_audits(None)
        with self.assertRaises(ValueError):
            Principal("user", "admin")


if __name__ == "__main__":
    unittest.main()
