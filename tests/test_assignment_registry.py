import unittest
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier

from aerox_core.fleet import AssignmentConflict, AssignmentRegistry
from aerox_core.fleet.lifecycle import MissionState


class AssignmentRegistryTests(unittest.TestCase):
    def test_parallel_claims_for_same_job_have_single_winner(self):
        registry = AssignmentRegistry()
        barrier = Barrier(12)

        def claim(index):
            barrier.wait()
            try:
                return registry.claim(f"drone-{index}", "job-1", f"key-{index}")
            except AssignmentConflict:
                return None

        with ThreadPoolExecutor(max_workers=12) as pool:
            results = list(pool.map(claim, range(12)))
        winners = [item for item in results if item is not None]
        self.assertEqual(len(winners), 1)
        self.assertEqual(registry.active_assignments(), tuple(winners))

    def test_parallel_claims_for_same_drone_have_single_winner(self):
        registry = AssignmentRegistry()
        barrier = Barrier(10)

        def claim(index):
            barrier.wait()
            try:
                return registry.claim("drone-1", f"job-{index}", f"key-{index}")
            except AssignmentConflict:
                return None

        with ThreadPoolExecutor(max_workers=10) as pool:
            results = list(pool.map(claim, range(10)))
        self.assertEqual(sum(item is not None for item in results), 1)
        self.assertEqual(len(registry.active_assignments()), 1)

    def test_retry_returns_same_record_and_reused_key_fails_closed(self):
        registry = AssignmentRegistry()
        first = registry.claim("drone-1", "job-1", "request-1")
        retry = registry.claim("drone-1", "job-1", "request-1")
        self.assertEqual(first, retry)
        self.assertEqual(first.assignment_id, retry.assignment_id)
        with self.assertRaises(ValueError):
            registry.claim("drone-2", "job-2", "request-1")

    def test_terminal_transition_releases_ownership_and_retry_is_stable(self):
        registry = AssignmentRegistry()
        first = registry.claim("drone-1", "job-1", "request-1")
        with self.assertRaises(ValueError):
            registry.release(first.assignment_id)

        terminal = registry.transition(first.assignment_id, MissionState.ABORTED)
        self.assertFalse(terminal.active)
        self.assertEqual(registry.release(first.assignment_id), terminal)
        self.assertEqual(registry.release(first.assignment_id), terminal)
        self.assertEqual(registry.claim("drone-1", "job-1", "request-1"), terminal)

        second = registry.claim("drone-1", "job-1", "request-2")
        self.assertNotEqual(second.assignment_id, first.assignment_id)
        self.assertTrue(second.active)

    def test_each_terminal_state_releases_active_claim(self):
        terminal_states = (
            MissionState.COMPLETED,
            MissionState.ABORTED,
            MissionState.FAILED,
        )
        for index, state in enumerate(terminal_states):
            with self.subTest(state=state):
                registry = AssignmentRegistry()
                item = registry.claim("drone-1", "job-1", f"request-{index}")
                if state == MissionState.COMPLETED:
                    for intermediate in (
                        MissionState.PREPARING,
                        MissionState.IN_PROGRESS,
                        MissionState.ARRIVED,
                        MissionState.HANDOVER,
                        MissionState.RETURNING,
                        MissionState.COMPLETED,
                    ):
                        item = registry.transition(item.assignment_id, intermediate)
                else:
                    item = registry.transition(item.assignment_id, MissionState.PREPARING)
                    item = registry.transition(item.assignment_id, state)
                self.assertFalse(item.active)
                self.assertEqual(registry.active_assignments(), ())
                registry.claim("drone-1", "job-1", f"replacement-{index}")

    def test_invalid_transition_is_atomic_and_terminal_cannot_reopen(self):
        registry = AssignmentRegistry()
        item = registry.claim("drone-1", "job-1", "request-1")
        item = registry.transition(item.assignment_id, MissionState.PREPARING)
        before = registry.get(item.assignment_id)
        with self.assertRaises(ValueError):
            registry.transition(item.assignment_id, MissionState.COMPLETED)
        self.assertEqual(registry.get(item.assignment_id), before)
        with self.assertRaises(ValueError):
            registry.transition(item.assignment_id, "COMPLETED")

        terminal = registry.transition(item.assignment_id, MissionState.FAILED)
        with self.assertRaises(ValueError):
            registry.transition(item.assignment_id, MissionState.ABORTED)
        self.assertEqual(registry.get(item.assignment_id), terminal)

    def test_invalid_claim_inputs_do_not_create_assignments(self):
        registry = AssignmentRegistry()
        for values in (("", "job", "key"), ("drone", " ", "key"), ("drone", "job", "")):
            with self.subTest(values=values), self.assertRaises(ValueError):
                registry.claim(*values)
        self.assertEqual(registry.active_assignments(), ())


if __name__ == "__main__":
    unittest.main()
