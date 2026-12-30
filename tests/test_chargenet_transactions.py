import unittest
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier

from aerox_core.chargenet import ReservationBook, ReservationState


class ChargeNetTransactionTests(unittest.TestCase):
    def test_expired_lease_cannot_activate_and_does_not_clear_occupancy(self):
        book = ReservationBook()
        book.hold("lease", "drone-a", "PAD_A", expires_at=4, now=1)
        with self.assertRaises(RuntimeError):
            book.activate("lease", now=4)
        self.assertEqual(book.get("lease").state, ReservationState.EXPIRED)
        book.set_occupancy("PAD_A", True)
        with self.assertRaises(RuntimeError):
            book.hold("replacement", "drone-b", "PAD_A", expires_at=9, now=4)

    def test_token_retry_is_idempotent_but_mismatched_reuse_fails_closed(self):
        book = ReservationBook()
        first = book.hold("token", "drone-a", "PAD_A", expires_at=10, now=1)
        self.assertEqual(book.hold("token", "drone-a", "PAD_A", expires_at=10, now=2), first)
        with self.assertRaises(ValueError):
            book.hold("token", "drone-b", "PAD_B", expires_at=10, now=2)

    def test_drone_cannot_hold_two_active_resources(self):
        book = ReservationBook()
        book.hold("first", "drone-a", "PAD_A", expires_at=10, now=1)
        with self.assertRaises(RuntimeError):
            book.hold("second", "drone-a", "PAD_B", expires_at=10, now=1)

    def test_activation_checks_physical_occupancy(self):
        book = ReservationBook()
        book.hold("token", "drone-a", "PAD_A", expires_at=10, now=1)
        book.set_occupancy("PAD_A", True)
        with self.assertRaises(RuntimeError):
            book.activate("token", now=2)
        self.assertEqual(book.get("token").state, ReservationState.HELD)

    def test_concurrent_holds_for_one_pad_have_one_winner(self):
        book = ReservationBook()
        barrier = Barrier(12)

        def claim(index):
            barrier.wait()
            try:
                return book.hold(f"token-{index}", f"drone-{index}", "PAD_A", 20, 1)
            except RuntimeError:
                return None

        with ThreadPoolExecutor(max_workers=12) as pool:
            results = list(pool.map(claim, range(12)))
        self.assertEqual(sum(item is not None for item in results), 1)
        self.assertEqual(len(book.active_reservations()), 1)

    def test_nonfinite_and_past_times_rejected(self):
        book = ReservationBook()
        with self.assertRaises(ValueError):
            book.hold("token", "drone-a", "PAD_A", float("nan"), 1)
        with self.assertRaises(ValueError):
            book.hold("token", "drone-a", "PAD_A", 1, 1)


if __name__ == "__main__":
    unittest.main()
