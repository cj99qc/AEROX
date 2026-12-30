import unittest
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier

from aerox_core.chargenet import ChargeNetSite, DockState, RequestState


class ChargeNetSiteTests(unittest.TestCase):
    def test_normal_booking_transitions_held_to_active_once(self):
        site = ChargeNetSite()
        request = site.request("aerox_0", 0.45)
        self.assertEqual((request.resource_id, request.state), ("PAD_A", RequestState.HELD))
        active = site.land_and_charge("aerox_0")
        self.assertEqual(active.state, RequestState.ACTIVE)
        active_pad_requests = [item for item in site.snapshot()["requests"]
                               if item["state"] == "ACTIVE"]
        self.assertEqual(len(active_pad_requests), 1)

    def test_simultaneous_pad_requests_are_distinct_and_atomic(self):
        site = ChargeNetSite()
        barrier = Barrier(2)

        def request(drone, soc):
            barrier.wait()
            return site.request(drone, soc)

        with ThreadPoolExecutor(max_workers=2) as pool:
            results = list(pool.map(lambda args: request(*args),
                                    (("aerox_0", 0.5), ("aerox_1", 0.4))))
        self.assertEqual({item.resource_id for item in results}, {"PAD_A", "PAD_B"})
        self.assertEqual(len({item.resource_id for item in results}), 2)

    def test_full_site_queues_by_lowest_soc_and_assigns_after_departure(self):
        site = ChargeNetSite()
        first = site.request("aerox_0", 0.6)
        second = site.request("aerox_1", 0.7)
        site.land_and_charge(first.drone_id)
        site.land_and_charge(second.drone_id)
        high = site.request("aerox_high", 0.5)
        low = site.request("aerox_low", 0.2)
        self.assertEqual(site.queue_order(), ("aerox_low", "aerox_high"))
        self.assertEqual(site.snapshot()["waiting_spot"]["holder"], "aerox_low")
        site.depart("aerox_0")
        self.assertEqual(site.request_for("aerox_low").state, RequestState.HELD)
        self.assertEqual(site.request_for("aerox_low").resource_id, "PAD_A")
        self.assertEqual(site.snapshot()["waiting_spot"]["holder"], high.drone_id)
        self.assertNotEqual(low.drone_id, high.drone_id)

    def test_pad_fault_blocks_resource_and_reassigns_low_soc_request(self):
        site = ChargeNetSite()
        pad_a = site.request("aerox_a", 0.6)
        pad_b = site.request("aerox_b", 0.4)
        waiting = site.request("aerox_wait", 0.3)
        changed = site.fault_pad("PAD_B")
        self.assertEqual(changed[0].state, RequestState.QUEUED)
        self.assertEqual(site.snapshot()["pads"]["PAD_B"], DockState.FAULT.value)
        site.depart(pad_a.drone_id)
        self.assertEqual(site.request_for(waiting.drone_id).resource_id, "PAD_A")
        self.assertEqual(site.request_for(pad_b.drone_id).resource_id, "WAIT_1")
        with self.assertRaises(RuntimeError):
            site.clear_fault("PAD_B", physically_clear=False)
        site.clear_fault("PAD_B", physically_clear=True)
        self.assertEqual(site.request_for(pad_b.drone_id).resource_id, "PAD_B")

    def test_faulted_active_pad_requires_physical_clear_before_release(self):
        site = ChargeNetSite()
        request = site.request("aerox_charging", 0.3)
        site.land_and_charge(request.drone_id)
        changed = site.fault_pad("PAD_A")
        self.assertEqual(changed[0].state, RequestState.FAULT_HOLD)
        self.assertEqual(site.snapshot()["pads"]["PAD_A"], DockState.FAULT.value)
        with self.assertRaises(RuntimeError):
            site.clear_fault("PAD_A", physically_clear=False)
        site.clear_fault("PAD_A", physically_clear=True)
        self.assertIsNone(site.request_for(request.drone_id))

    def test_server_watchdog_expires_held_lock_without_drone_clock(self):
        site = ChargeNetSite(lease_ticks=2)
        other = site.request("aerox_other", 0.6)
        site.land_and_charge(other.drone_id)
        stale = site.request("aerox_stale", 0.4)
        waiting = site.request("aerox_waiting", 0.2)
        expired = site.advance_server_ticks(1)
        self.assertEqual([item.drone_id for item in expired], [stale.drone_id])
        self.assertEqual(site.request_for(stale.drone_id), None)
        self.assertEqual(site.request_for(waiting.drone_id).resource_id, "PAD_B")
        snapshot = site.snapshot()
        self.assertEqual(snapshot["server_tick"], 5)
        self.assertTrue(any(event["kind"] == "server_watchdog_tick"
                            for event in snapshot["events"]))


if __name__ == "__main__":
    unittest.main()
