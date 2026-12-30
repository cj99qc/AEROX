import unittest
from aerox_core.contracts.mission import MissionContract, MissionEnvelope
from aerox_core.contracts.telemetry import TelemetryGate
from aerox_core.digital_twin import run_delivery_experiment
from aerox_core.fleet.lifecycle import MissionState, transition
from aerox_core.fleet.maintenance import Health, MaintenanceState, assess_health

class ProgressTests(unittest.TestCase):
    def envelope(self, seq=1, stamp=10):
        c=MissionContract((0,0,0),(0,0,0),(1,0,0,0),"HOVER",{},0,(0,0,0),(),"LOCKED",{},None,"FREE",(),"READY")
        return MissionEnvelope(c,"0.1","d1","imu","m1",seq,stamp)
    def test_telemetry_gate_rejects_duplicate_stale_frame_and_missing_tf(self):
        gate=TelemetryGate(1.0); e=self.envelope()
        self.assertTrue(gate.accept(e,10,"ENU")[0])
        self.assertFalse(gate.accept(e,10,"ENU")[0])
        self.assertFalse(TelemetryGate(1).accept(self.envelope(stamp=1),10,"ENU")[0])
        self.assertFalse(TelemetryGate(1).accept(self.envelope(),10,"NED")[0])
        self.assertFalse(TelemetryGate(1).accept(self.envelope(),10,"ENU",lambda *_:False)[0])
    def test_lifecycle_validates_transitions(self):
        self.assertEqual(transition(MissionState.CREATED,MissionState.VALIDATING),MissionState.VALIDATING)
        with self.assertRaises(ValueError): transition(MissionState.CREATED,MissionState.COMPLETED)
    def test_maintenance_grounding_is_deterministic(self):
        self.assertEqual(assess_health(Health(1,10,.9,40)),MaintenanceState.READY)
        self.assertEqual(assess_health(Health(1,10,.6,40)),MaintenanceState.GROUNDED)
    def test_event_simulation_reproducible(self):
        self.assertEqual(run_delivery_experiment(50,60,42),run_delivery_experiment(50,60,42))

if __name__ == "__main__": unittest.main()
