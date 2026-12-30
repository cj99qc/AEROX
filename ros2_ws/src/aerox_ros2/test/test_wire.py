import unittest

from aerox_core.contracts import (
    CONTRACT_FIELDS,
    BatteryState,
    CompartmentState,
    DockState,
    FaultFlags,
    Job,
    MaintenanceState,
    MissionEnvelope,
    Wind,
    make_snapshot,
)
from aerox_ros2.wire import decode_envelope, encode_envelope


def sample_envelope():
    return make_snapshot(
        drone_id="drone-1",
        source_id="adapter-test",
        mission_id="mission-1",
        sequence_number=7,
        timestamp=12.5,
        position=(1.0, 2.0, 3.0),
        velocity=(0.1, 0.0, 0.0),
        attitude=(1.0, 0.0, 0.0, 0.0),
        flight_mode="hover",
        battery_state=BatteryState(22.0, 1.5, 0.9, 24.0, 1.0),
        payload_mass=0.25,
        wind=Wind(0.0, 0.0, 0.0, 0.0),
        fault_flags=FaultFlags.from_labels(()),
        compartment_state=CompartmentState("LOCKED", True, True, 22.0),
        job=Job("job-1", (0.0, 0.0, 0.0), (2.0, 1.0, 0.0), 0.0, 60.0, False),
        dock_state=DockState("FREE", 22.0, True),
        maintenance_state=MaintenanceState("READY", 0, 0, 1.0),
        coordinate_frame="ENU",
        clock_domain="simulation",
        data_freshness_s=0.02,
    )


class MissionWireTests(unittest.TestCase):
    def test_round_trip_preserves_all_fourteen_fields_and_envelope(self):
        original = sample_envelope()
        decoded = decode_envelope(encode_envelope(original))
        self.assertEqual(tuple(decoded.contract.to_dict()), CONTRACT_FIELDS)
        self.assertEqual(decoded, original)
        self.assertEqual(decoded.timestamp, 12.5)
        self.assertEqual(decoded.coordinate_frame, "ENU")
        self.assertEqual(decoded.contract.payload_mass, 0.25)

    def test_rejects_wrong_frame(self):
        data = sample_envelope().to_dict()
        data["coordinate_frame"] = "BODY"
        with self.assertRaisesRegex(ValueError, "coordinate_frame"):
            decode_envelope(MissionEnvelope.from_dict(data).to_json())

    def test_rejects_invalid_time_domain_or_negative_timestamp(self):
        data = sample_envelope().to_dict()
        data["timestamp"] = -1.0
        with self.assertRaises(ValueError):
            MissionEnvelope.from_dict(data)

        data = sample_envelope().to_dict()
        data["clock_domain"] = "wall_clock"
        with self.assertRaisesRegex(ValueError, "clock_domain"):
            MissionEnvelope.from_dict(data)

    def test_rejects_out_of_domain_si_payload_mass(self):
        import json

        data = sample_envelope().to_dict()
        data["contract"]["payload_mass"] = -0.01
        with self.assertRaisesRegex(ValueError, "payload_mass"):
            decode_envelope(json.dumps(data))

    def test_rejects_missing_contract_field(self):
        import json

        data = sample_envelope().to_dict()
        del data["contract"]["payload_mass"]
        with self.assertRaisesRegex(ValueError, "fields missing"):
            decode_envelope(json.dumps(data))

    def test_rejects_non_envelope_input(self):
        for value in (None, {}, "not an envelope"):
            with self.subTest(value=value), self.assertRaises((TypeError, ValueError)):
                decode_envelope(value)


if __name__ == "__main__":
    unittest.main()
