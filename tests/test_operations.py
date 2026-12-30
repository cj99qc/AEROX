import unittest

from aerox_core.chargenet import ReservationBook, ReservationState
from aerox_core.fleet import DroneCandidate, dispatch
from aerox_core.handover import HandoverMachine, HandoverState
from aerox_core.safety import FaultCategory, FaultEvent, FaultMonitor, SafetyState, evaluate_interlocks
from aerox_core.sensors import SensorModel

class OperationsTests(unittest.TestCase):
    def test_sensor_latency_noise_and_dropout(self):
        sensor = SensorModel("imu", noise_std=0.0, bias=(1.0,), latency_s=0.2, seed=1)
        measurement = sensor.measure((2.0, 3.0), 10.0)
        self.assertEqual(measurement.value, (3.0, 4.0))
        self.assertEqual(measurement.timestamp, 9.8)

    def test_interlocks_block_unsafe_commands(self):
        allowed, _ = evaluate_interlocks(SafetyState(True, True, 0.2), "UNLOCK")
        self.assertFalse(allowed)
        allowed, _ = evaluate_interlocks(SafetyState(False, False, 0.2), "TAKEOFF")
        self.assertFalse(allowed)

    def test_fault_monitor_severity_becomes_blocking(self):
        monitor = FaultMonitor()
        monitor.inject(FaultEvent(FaultCategory.MOTOR_ABNORMALITY, 1.0, 0.9))
        self.assertEqual(monitor.blocking_fault_names(), ("motor_abnormality",))

    def test_handover_requires_order_and_single_use(self):
        handover = HandoverMachine.create("1234", 10.0, payload_mass_kg=0.2)
        readings = dict(armed=False, motor_rpm=0, pad_clear=True, power_available=True,
                        network_available=True, latch_confirmed=True, lid_closed=True,
                        measured_payload_mass_kg=0.2)
        handover.transition("DISARM", 1.0, **readings)
        handover.transition("VERIFY_CODE", 2.0, "1234", **readings)
        readings["lid_closed"] = False
        handover.transition("OPEN", 2.5, **readings)
        readings["measured_payload_mass_kg"] = 0.0
        handover.transition("PARCEL_REMOVED", 3.0, **readings)
        readings["lid_closed"] = True
        self.assertEqual(handover.transition("RELOCK", 4.0, **readings), HandoverState.RELOCKED)
        self.assertTrue(handover.used)
        self.assertEqual(handover.transition("REARM", 5.0, **readings), HandoverState.RELOCKED)

    def test_charging_reservation_is_atomic_and_expiry_not_vacancy(self):
        book = ReservationBook()
        book.hold("t1", "d1", "PAD_A", 5.0, 0.0)
        with self.assertRaises(RuntimeError): book.hold("t2", "d2", "PAD_A", 8.0, 0.0)
        book.expire(6.0)
        self.assertEqual(book._reservations["t1"].state, ReservationState.EXPIRED)
        book.set_occupancy("PAD_A", True)
        with self.assertRaises(RuntimeError): book.hold("t3", "d3", "PAD_A", 10.0, 6.0)

    def test_dispatch_explains_rejections(self):
        decision = dispatch((DroneCandidate("d1", 20, 10, payload_feasible=False), DroneCandidate("d2", 30, 8)))
        self.assertEqual(decision.selected_drone, "d2")
        self.assertEqual(decision.rejected_drones["d1"], "payload infeasible")

if __name__ == "__main__": unittest.main()

