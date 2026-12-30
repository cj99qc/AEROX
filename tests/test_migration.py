from dataclasses import replace
from pathlib import Path
import subprocess
import tempfile
import unittest
from zipfile import ZipFile

from aerox_core.contracts import (
    CONTRACT_FIELDS, BatteryState, CompartmentState, DockState, FaultFlags,
    Job, MaintenanceState, MissionEnvelope, Wind,
)
from scripts import migration
from scripts.target_check import gpu_matches
from simulation.isaac.adapter import IsaacAdapter, MissionInputs


class Body:
    def get_world_pose(self):
        return (1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0)

    def get_linear_velocity(self):
        return [0.1, -0.2, 0.3]


class IsaacAdapterTests(unittest.TestCase):
    def setUp(self):
        self.body = Body()
        self.kwargs = dict(drone_id="d1", mission_id="m1", frame="ENU",
                           meters_per_unit=1, max_age_s=0.1)
        self.adapter = IsaacAdapter(self.body, **self.kwargs)
        self.inputs = MissionInputs(
            timestamp=2.0, sequence_number=7, data_freshness_s=0.01, flight_mode="hover",
            battery_state=BatteryState(22, 6, 0.9, 25, 1), payload_mass=0.35,
            wind=Wind(0, 1, 0, 2), fault_flags=FaultFlags(),
            compartment_state=CompartmentState("LOCKED", True, True, 22),
            job=Job("j1", (0, 0, 0), (5, 2, 0), 0, 60, False),
            charger_reservation=None, dock_state=DockState("FREE", 22, True),
            intruder_track=None, maintenance_state=MaintenanceState("READY", 0, 0, 1),
        )

    def test_body_to_canonical_contract(self):
        observation = self.adapter.observe(self.inputs, simulation_time_s=2.0)
        self.assertEqual(tuple(observation.contract.to_dict()), CONTRACT_FIELDS)
        self.assertEqual(MissionEnvelope.from_json(observation.to_json()), observation)
        self.assertEqual(observation.contract.position, (1, 2, 3))
        self.assertEqual(observation.contract.velocity, (0.1, -0.2, 0.3))
        self.assertEqual(observation.contract.attitude, (1, 0, 0, 0))
        self.assertEqual(observation.source_id, "isaac_ground_truth")
        self.assertEqual(observation.clock_domain, "simulation")
        self.assertEqual(observation.contract.battery_state, self.inputs.battery_state)

    def test_unsupported_frame_scale_and_bad_attitude(self):
        for change in ({"frame": "NED"}, {"meters_per_unit": 0.01}):
            with self.assertRaises(ValueError):
                IsaacAdapter(self.body, **(self.kwargs | change))
        self.body.get_world_pose = lambda: ((0, 0, 0), (0, 0, 0, 0))
        with self.assertRaises(ValueError):
            self.adapter.observe(self.inputs, simulation_time_s=2)

    def test_inconsistent_or_stale_tick_and_replay(self):
        with self.assertRaisesRegex(ValueError, "same simulation tick"):
            self.adapter.observe(self.inputs, simulation_time_s=2.01)
        with self.assertRaisesRegex(ValueError, "stale"):
            self.adapter.observe(replace(self.inputs, data_freshness_s=1), simulation_time_s=2)
        self.adapter.observe(self.inputs, simulation_time_s=2)
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.adapter.observe(self.inputs, simulation_time_s=2)
        with self.assertRaisesRegex(ValueError, "out-of-order"):
            self.adapter.observe(replace(self.inputs, sequence_number=6), simulation_time_s=2)

    def test_overload_remains_visible_with_existing_fault(self):
        flags = FaultFlags.from_labels(("motor",))
        inputs = replace(self.inputs, payload_mass=0.65, fault_flags=flags)
        observation = self.adapter.observe(inputs, simulation_time_s=2)
        self.assertEqual(observation.contract.fault_flags.labels, ("motor", "OVERWEIGHT"))
        self.assertEqual(observation.contract.payload_mass, 0.65)


class MigrationTests(unittest.TestCase):
    def test_source_bundle_scope_integrity_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            for name in migration.REQUIRED | {"scripts/.env", "tests/__pycache__/ignored.py",
                                              "ros2_ws/src/px4_msgs/setup.py", "tests/test_one.py"}:
                file = root / name
                file.parent.mkdir(parents=True, exist_ok=True)
                file.write_text("sample")
            (root / "scripts/link.py").symlink_to(root / "scripts/.env")
            crossing = "tools/gazebo/run_common_frame_crossing.sh"
            (root / crossing).chmod(0o755)
            path = root / "project.zip"
            migration.bundle(path, root)
            self.assertEqual(migration.verify(path), len(migration.REQUIRED) + 1)
            with ZipFile(path) as archive:
                self.assertIn("aerox_core/operator_dashboard.html", archive.namelist())
                self.assertIn("aerox_core/operator_dashboard.js", archive.namelist())
                self.assertTrue((archive.getinfo(crossing).external_attr >> 16) & 0o111)
                self.assertIn("tools/gazebo/run_common_frame_crossing.py", archive.namelist())
                self.assertEqual(set(archive.namelist()), migration.REQUIRED |
                                 {"tests/test_one.py", migration.MANIFEST})
            with self.assertRaises(FileExistsError):
                migration.bundle(path, root)
            with ZipFile(path, "a") as archive:
                archive.writestr("../oops.py", b"extra")
            with self.assertRaises(ValueError):
                migration.verify(path)

    def test_source_only_paths(self):
        for name in ("tests/../secret.py", "docs/.secret.txt", "build/env.py", "log/trace.txt",
                     "scripts/local.db", ".local-deps/Makefile", "ros2_ws/install/setup.sh"):
            self.assertFalse(migration.permitted(name), name)
        self.assertTrue(migration.permitted("simulation/isaac/adapter.py"))

    def test_gpu_screen_needs_memory_driver_and_model_on_same_device(self):
        self.assertTrue(gpu_matches("NVIDIA GeForce RTX 4080, 16376, 580.65.06"))
        for line in ("", "A100, 40000, 580.65.06", "RTX 4060, 8192, 590.1.1",
                     "RTX 4080, 16384, 550.163.01", "RTX, N/A, unknown"):
            self.assertFalse(gpu_matches(line))

    def test_launcher_syntax_and_unknown_mode_refusal(self):
        for script in ("jazzy.sh", "isaac.sh"):
            path = migration.ROOT / "scripts" / script
            subprocess.run(["bash", "-n", path], check=True)
            invalid = subprocess.run(["bash", path, "invalid"], capture_output=True)
            self.assertEqual(invalid.returncode, 2)
