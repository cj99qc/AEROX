import unittest
from aerox_core.sensors import SensorMeasurement
from aerox_core.sensors.fusion import Estimate, fuse_diagonal, predict_random_walk, synchronize_measurements
from aerox_core.simulation import run_delivery_round_trip
from aerox_core.fleet.lifecycle import MissionState

class SimulationTests(unittest.TestCase):
    def test_covariance_predict_and_fuse(self):
        prior=predict_random_walk(Estimate((0.0,), (1.0,), 1.0),0.5,3.0)
        self.assertAlmostEqual(prior.covariance[0],2.0)
        fused=fuse_diagonal(prior,(4.0,),(2.0,),3.0)
        self.assertAlmostEqual(fused.mean[0], 2.0)
        self.assertLess(fused.covariance[0],prior.covariance[0])
    def test_sync_rejects_skewed_sensor_data(self):
        a=SensorMeasurement("a",1,(1,),(0.1,)); b=SensorMeasurement("b",1.2,(2,),(0.1,))
        self.assertIsNone(synchronize_measurements((a,b),0.1))
        self.assertEqual(len(synchronize_measurements((a,b),0.2)),2)
    def test_round_trip_completes(self):
        result=run_delivery_round_trip()
        self.assertTrue(result.success,result.reason)
        self.assertEqual(result.state,MissionState.COMPLETED)
        self.assertIn("parcel_handover_relocked",result.events)
    def test_round_trip_refuses_payload_and_energy(self):
        self.assertFalse(run_delivery_round_trip(payload_kg=0.65).success)
        self.assertFalse(run_delivery_round_trip(route_distance_m=100000).success)

if __name__ == "__main__": unittest.main()
