"""Part 2. All times, transducers and results here are synthetic."""
from base64 import b64decode
from collections import Counter
from dataclasses import asdict, replace
import json
import math
from statistics import fmean, pstdev
import unittest
from zlib import decompress

from aerox_core.contracts import CONTRACT_FIELDS, FAULT_BITS, BatteryState, CompartmentState
from aerox_core.sensors.camera import (RGBFrame, landing_observation, nadir_transform, observe_pad,
    urban_front_frame, urban_front_depth, detect_urban_obstacles)
from aerox_core.sensors.fusion import (
    Estimate, VerticalEstimator, VerticalState, buffered_samples,
    fuse_diagonal, predict_random_walk, synchronize_measurements,
)
from aerox_core.sensors.health import SensorHealth
from aerox_core.sensors.manifest import MANIFEST, RemoteIDStub
from aerox_core.sensors.models import SensorModel, SensorSample
from aerox_core.sensors.streams import GRAVITY, SCALE_HEIGHT_M, SEA_LEVEL_PA, Scene, SensorSuite
from aerox_core.sensors.suite import sensor_report


SPECS = {s.sensor_id: s for s in MANIFEST}


def read(*names, scene=Scene(), seconds=0.1, seed=42, noiseless=False):
    specs = tuple(SPECS[name] for name in names)
    if noiseless:
        specs = tuple(replace(s, noise_std=(0.0,) * len(s.channels)) for s in specs)
    return [m for m in SensorSuite(seed, specs).stream(seconds, scene)
            if isinstance(m, SensorSample)]


class StreamTests(unittest.TestCase):
    def test_exact_manifest_rates_and_timing(self):
        expected = {"gnss": 10, "imu": 200, "barometer": 25, "magnetometer": 25,
                    "front_camera": 15, "belly_camera": 20, "rangefinder": 40, "depth": 10,
                    "battery_vi": 10, "battery_temp": 2, "load_cell": 10, "lid": 10,
                    "parcel_temp": 1, "link_monitor": 10}
        events = list(SensorSuite().stream(1))
        self.assertEqual([e.received_at for e in events], sorted(e.received_at for e in events))
        samples = [m for m in events if isinstance(m, SensorSample)]
        self.assertEqual(Counter(m.sensor_id for m in samples), expected)
        timestamps = []
        for m in samples:
            spec = SPECS[m.sensor_id]
            self.assertTrue(m.valid)
            self.assertEqual(len(m.covariance), len(spec.channels))
            self.assertEqual(len(m.value), len(spec.channels))
            self.assertAlmostEqual(m.received_at - m.timestamp, spec.latency_s)
            jitter = m.timestamp - m.sequence_number / spec.rate_hz
            self.assertTrue(0 <= jitter <= spec.jitter_s)
            if m.sensor_id == "imu":
                timestamps.append(jitter)
            self.assertFalse(hasattr(m, "scene"))
        self.assertGreater(pstdev(timestamps), 0)
        delayed = read("gnss", seconds=0.01)
        self.assertEqual(len(delayed), 1)
        self.assertLess(delayed[0].timestamp, 0.01)
        self.assertGreater(delayed[0].received_at, 0.01)

    def test_no_rf_status_is_separate_and_immutable(self):
        stubs = list(SensorSuite(manifest=()).stream(2.1))
        self.assertEqual([s.timestamp for s in stubs], [0, 1, 2])
        for stub in stubs:
            self.assertIsInstance(stub, RemoteIDStub)
            self.assertEqual(stub.status, "SIM_ONLY_NO_RF")
            self.assertTrue(stub.real_hardware_required)
            self.assertFalse(stub.rf_broadcast)
            with self.assertRaises(ValueError):
                replace(stub, rf_broadcast=True)

    def test_independent_seeded_streams_and_time_ordered_scene(self):
        times = []

        def scenario(t):
            times.append(t)
            return Scene()

        both = read("rangefinder", "imu", scene=scenario)
        self.assertEqual(times, sorted(times))
        imu = [s for s in both if s.sensor_id == "imu"]
        self.assertEqual(imu, read("imu"))
        self.assertNotEqual(imu, read("imu", seed=43))
        self.assertGreater(pstdev(s.value[2] for s in imu), 0)
        # IMU drift remains when the white-noise term is disabled.
        drift = read("imu", noiseless=True)
        self.assertEqual(drift[0].value[2], GRAVITY)
        self.assertNotEqual(drift[0].value, drift[-1].value)

    def test_configurable_dropout_and_rejected_configuration(self):
        imu = SPECS["imu"]
        broken = replace(imu, rate_hz=400, dropout_probability=1)
        events = list(SensorSuite(manifest=(broken,)).stream(0.1))
        self.assertEqual(sum(isinstance(m, SensorSample) and not m.valid
                             and not m.value and m.reason == "dropout" for m in events), 40)
        for kw in ({"rate_hz": 401}, {"dropout_probability": math.nan}, {"latency_s": -1},
                   {"noise_std": (0,)}, {"jitter_s": math.inf}, {"noise_std": (math.nan,)*6}):
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                replace(imu, **kw)
        with self.assertRaises(ValueError):
            SensorSuite(manifest=(imu, imu))
        with self.assertRaises(ValueError):
            SensorSuite(manifest=(replace(imu, frame_id="NED"),))
        with self.assertRaises(ValueError):
            list(SensorSuite().stream(math.nan))
        with self.assertRaises(ValueError):
            sensor_report(math.nan)

    def test_invalid_vectors_are_local_to_their_sources(self):
        samples = read("gnss", "barometer", "belly_camera", "rangefinder", "load_cell",
                       scene=Scene(position_m=(1, 2)), seconds=0.001)
        self.assertEqual({s.sensor_id for s in samples if s.valid}, {"load_cell"})
        self.assertEqual(len(samples), 5)

    def test_nan_inputs_give_invalid_empty_samples_and_recover(self):
        nan = math.nan
        bad = Scene(position_m=(nan, nan, nan), specific_force_m_s2=(nan,)*3, yaw_rad=nan,
                    visibility=nan, depth_m=(nan,)*3, current_a=nan, link_loss=nan,
                    payload_kg=nan, lid_closed=nan, parcel_c=nan)
        first = read(*SPECS, scene=bad, seconds=0.001)
        self.assertEqual(len(first), 14)
        for sample in first:
            with self.subTest(source=sample.sensor_id):
                self.assertFalse(sample.valid)
                self.assertEqual((sample.value, sample.covariance, sample.image), ((), (), None))
                self.assertTrue(sample.reason)
        recovered = read("imu", "battery_temp", "parcel_temp", seconds=1.1,
                         scene=lambda t: bad if t < 0.1 else Scene())
        self.assertTrue(all(s.valid for s in recovered if s.timestamp >= 0.1))
        self.assertFalse(SensorModel("test").measure((nan,), 1).valid)
        with self.assertRaises(ValueError):
            SensorModel("test", noise_std=nan)

    def test_noise_depth_range_surface_and_visibility(self):
        samples = read("rangefinder", seconds=20)
        self.assertAlmostEqual(fmean(m.value[0] for m in samples), 2, delta=0.005)
        self.assertAlmostEqual(pstdev(m.value[0] for m in samples), 0.02, delta=0.003)
        self.assertEqual(samples[0].covariance, (0.02**2,))
        for scene in (Scene(position_m=(0, 0, 11)), Scene(surface_return=False)):
            self.assertEqual(read("rangefinder", scene=scene)[0].reason, "no_return")
        self.assertEqual(read("depth", scene=Scene(depth_m=(1, 30, 2)))[0].reason, "no_return")
        obscured = read("front_camera", "belly_camera", "depth", scene=Scene(visibility=0))
        self.assertTrue(all(not event.valid and event.image is None for event in obscured))

    def test_cold_sag_thermal_lag_and_motor_telemetry(self):
        loaded = Scene(current_a=25, motor_rpm=(6400, 6100, 6200, 6300))
        cold = replace(loaded, pack_c=-10)
        vm = read("battery_vi", scene=loaded, noiseless=True)[0].value
        self.assertEqual(vm[4:], loaded.motor_rpm)
        self.assertLess(read("battery_vi", scene=cold, noiseless=True)[0].value[0], vm[0])
        self.assertGreater(read("battery_vi", noiseless=True)[0].value[0], vm[0])
        battery = read("battery_temp", scene=loaded, noiseless=True, seconds=30)
        self.assertEqual(battery[0].value[0], 20.0)
        self.assertTrue(20 < battery[-1].value[0] < 20 + 0.65 * 25**2 * 0.035)
        parcel = read("parcel_temp", noiseless=True, seconds=30)
        self.assertTrue(18 < parcel[-1].value[0] < 20)

    def test_gnss_multipath_pressure_drift_and_magnetic_interference(self):
        base = Scene()
        gnss = read("gnss", scene=base, noiseless=True)[0]
        self.assertEqual(gnss.value[:3], (0.15, -0.1, 2.0))
        pressure = read("barometer", noiseless=True)[0].value[0]
        warm = read("barometer", scene=replace(base, ambient_c=30), noiseless=True)[0]
        self.assertLess(warm.value[0], pressure)
        mag = read("magnetometer", noiseless=True)[0].value[0]
        heavy = read("magnetometer", scene=replace(base, current_a=16), noiseless=True)[0]
        self.assertGreater(heavy.value[0], mag)

    def test_armed_weight_jitter_and_contact_faults(self):
        parcel = Scene(payload_kg=0.30)
        unloaded = read("load_cell", seconds=25)
        loaded = read("load_cell", scene=parcel, seconds=25)
        armed = read("load_cell", scene=replace(parcel, armed=True), seconds=25)
        self.assertLess(fmean(m.value[0] for m in unloaded), 0.005)
        self.assertAlmostEqual(fmean(m.value[0] for m in loaded), 0.30, delta=0.002)
        self.assertGreater(pstdev(m.value[0] for m in armed), pstdev(m.value[0] for m in loaded))
        self.assertGreater(armed[0].covariance[0], loaded[0].covariance[0])
        for scene in (Scene(lid_stuck_open=True), Scene(bounce_probability=1.0)):
            self.assertEqual(read("lid", scene=scene)[0].value, (0.0, 0.0))


class CameraTests(unittest.TestCase):
    def test_urban_front_camera_detects_rendered_obstacle_class_and_range(self):
        frame = urban_front_frame(((5.0, 0.0, "car"),))
        detections = detect_urban_obstacles(frame)
        self.assertEqual(len(detections), 1)
        self.assertEqual(detections[0].kind, "car")
        self.assertGreater(detections[0].range_m, 0)
        self.assertAlmostEqual(detections[0].bearing_rad, 0.0, places=2)

    def test_urban_front_camera_keeps_two_same_class_obstacles_separate(self):
        frame = urban_front_frame(((4.0, -2.0, "car"), (7.0, 2.0, "car")))
        detections = detect_urban_obstacles(frame)
        cars = [d for d in detections if d.kind == "car"]
        self.assertEqual(len(cars), 2)
        self.assertLess(cars[0].bearing_rad, cars[1].bearing_rad)

    def test_urban_camera_depth_overrides_blob_size_range_estimate(self):
        objects = ((5.0, 0.0, "car"),)
        rgb = urban_front_frame(objects)
        detections = detect_urban_obstacles(rgb, urban_front_depth(objects))
        self.assertAlmostEqual(detections[0].range_m, 5.0)
        with self.assertRaises(ValueError):
            detect_urban_obstacles(rgb, (1.0,))

    def test_urban_camera_bearing_sign_tracks_lateral_position(self):
        left = detect_urban_obstacles(urban_front_frame(((5.0, -1.0, "person"),)),
                                      urban_front_depth(((5.0, -1.0, "person"),)))[0]
        right = detect_urban_obstacles(urban_front_frame(((5.0, 1.0, "person"),)),
                                       urban_front_depth(((5.0, 1.0, "person"),)))[0]
        self.assertLess(left.bearing_rad, 0)
        self.assertGreater(right.bearing_rad, 0)

    def test_noisy_projection_and_obstruction_are_pixel_based(self):
        obs = landing_observation(-0.28, 0.18, 2, timestamp=3)
        self.assertTrue(obs.valid)
        self.assertFalse(obs.blocked)
        self.assertNotEqual(obs.range_m, 2)
        self.assertAlmostEqual(obs.offset_m[0], -0.28, delta=0.06)
        self.assertAlmostEqual(obs.offset_m[1], 0.18, delta=0.06)
        obstacle = landing_observation(-0.28, 0.18, 2, blocked=True, timestamp=3)
        self.assertTrue(obstacle.blocked)
        self.assertNotEqual(obs.frame, obstacle.frame)
        empty = replace(obs.frame, rgb=bytes(len(obs.frame.rgb)))
        blank = observe_pad(empty, obs.range_m, 3, transform=nadir_transform(3), range_timestamp=3)
        self.assertFalse(blank.valid)
        self.assertFalse(blank.blocked)

    def test_marker_scale_visibility_and_invalid_input(self):
        for height in (0.05, 0.1, 1, 5, 10):
            obs = landing_observation(0.5*height, -0.5*height, height)
            self.assertTrue(obs.valid, height)
        self.assertFalse(landing_observation(3, 0, 1).valid)
        self.assertFalse(landing_observation(0, 0, 2, visibility=0.2).valid)
        for height in (math.nan, math.inf, -1, 0.001, 11):
            self.assertFalse(landing_observation(0, 0, height).valid)
        with self.assertRaises(ValueError):
            RGBFrame(1, 1, b"")

    def test_green_box_cannot_replace_the_cross(self):
        box = b"".join(b"\x00\xff\x00" if 2 <= i < 6 and 2 <= j < 6 else bytes(3)
                       for i in range(8) for j in range(8))
        obs = observe_pad(RGBFrame(8, 8, box), 2, 1, transform=nadir_transform(1),
                          range_timestamp=1)
        self.assertFalse(obs.valid)
        self.assertIsNone(obs.covariance_m2)

    def test_shared_range_error_and_pixel_uncertainty(self):
        obs = landing_observation(0.3, -0.2, 2)
        east, north = obs.offset_m
        p, c, v = obs.covariance_m2
        self.assertAlmostEqual(c, east * north * 0.02**2 / obs.range_m**2)
        self.assertLess(c, 0)
        self.assertGreater(p*v, c*c)
        perfect_range = observe_pad(obs.frame, obs.range_m, 0, transform=nadir_transform(0),
                                    range_timestamp=0, range_variance=0)
        self.assertGreater(p, perfect_range.covariance_m2[0])
        self.assertEqual(perfect_range.covariance_m2[1], 0)

    def test_image_time_transform_skew_and_frame(self):
        obs = landing_observation(0.4, 0.2, 2, timestamp=1)
        tf = nadir_transform(1, math.pi / 2)
        rotated = observe_pad(obs.frame, obs.range_m, 1, transform=tf, range_timestamp=1.01)
        self.assertAlmostEqual(rotated.offset_m[0], -obs.offset_m[1])
        self.assertAlmostEqual(rotated.offset_m[1], obs.offset_m[0])
        for transform in (None, replace(tf, timestamp=1.001), replace(tf, target_frame="NED"),
                          replace(tf, source_frame="front_optical"), replace(tf, clock_domain="monotonic"),
                          replace(tf, rotation=(1, 0, 0, 0))):
            self.assertFalse(observe_pad(obs.frame, obs.range_m, 1, transform=transform,
                                         range_timestamp=1).valid)
        for stamp in (0.7, math.nan, -1):
            self.assertFalse(observe_pad(obs.frame, obs.range_m, 1, transform=tf,
                                         range_timestamp=stamp).valid)

    def test_front_depth_correspondence_and_blur(self):
        near = Scene(depth_m=(8, 2, 8))
        front = read("front_camera", scene=near)[0].image
        far = read("front_camera", scene=replace(near, depth_m=(8, 9, 8)))[0].image
        fast = read("front_camera", scene=replace(near, velocity_m_s=(6, 0, 0)))[0].image
        self.assertNotEqual(front, far)
        self.assertNotEqual(front, fast)
        self.assertEqual(front.width * front.height * 3, len(front.rgb))


class EstimatorTests(unittest.TestCase):
    def test_scalar_worked_example_and_rejected_numeric_inputs(self):
        prior = predict_random_walk(Estimate((2.0,), (0.03,), 1), 0.01, 2.0)
        result = fuse_diagonal(prior, (2.1,), (0.01,), 2.0)
        self.assertAlmostEqual(result.mean[0], 2.08)
        self.assertAlmostEqual(result.covariance[0], 0.008)
        for bad in (math.nan, math.inf, -1):
            with self.assertRaises(ValueError):
                predict_random_walk(prior, bad, 3)
            with self.assertRaises(ValueError):
                fuse_diagonal(prior, (2,), (bad,), 2)
            with self.assertRaises(ValueError):
                synchronize_measurements((), bad)
        with self.assertRaises(ValueError):
            fuse_diagonal(prior, (math.nan,), (1,), 2)
        with self.assertRaises(ValueError):
            VerticalState(covariance=(1, 2, 1))

    def test_constant_acceleration_prediction_and_full_covariance(self):
        initial = VerticalState(0, 2, 1, (1, 0, 2))
        predicted = initial.predict(1.0, 0.4, 0.6)
        self.assertAlmostEqual(predicted.height_m, 3.2)
        self.assertAlmostEqual(predicted.climb_m_s, 1.4)
        self.assertEqual(predicted.covariance, (3.2, 2.3, 2.6))
        corrected = predicted.correct(0.2, 0.8, 1, 0)
        self.assertAlmostEqual(corrected.height_m, 3.36)
        self.assertAlmostEqual(corrected.climb_m_s, 1.515)
        self.assertAlmostEqual(corrected.covariance[0], 0.64)
        self.assertAlmostEqual(corrected.covariance[1], 0.46)

    def test_pressure_jacobian_and_offset_pad(self):
        estimator = VerticalEstimator(VerticalState(covariance=(1, 0, 1)), pad_elevation_m=10)
        pressure = SEA_LEVEL_PA * math.exp(-12 / SCALE_HEIGHT_M)
        measurement = SensorSample("barometer", 0, (pressure,), (9,), frame_id="ENU")
        self.assertTrue(estimator.update(measurement, 0))
        h = -SEA_LEVEL_PA / SCALE_HEIGHT_M
        self.assertAlmostEqual(estimator.state.height_m, h * (pressure - SEA_LEVEL_PA) / (h*h + 9))
        distance = SensorSample("rangefinder", 0, (2,), (0.0004,), frame_id="nadir")
        self.assertTrue(estimator.update(distance, 0))
        self.assertAlmostEqual(estimator.state.height_m, 12, delta=0.01)

    def test_invalid_duplicate_future_stale_and_reordered_rejected_atomically(self):
        samples = read("rangefinder")
        good = samples[1]
        f = VerticalEstimator()
        self.assertTrue(f.update(good, good.received_at))
        prior = f.state
        later = samples[2]
        for m in (good, samples[0], replace(later, frame_id="ENU"),
                  replace(later, valid=False), replace(later, value=(math.nan,)),
                  replace(later, covariance=(-1,)), replace(later, covariance=(0,)),
                  replace(later, timestamp=math.nan), replace(later, received_at=math.inf),
                  replace(later, sequence_number=good.sequence_number)):
            self.assertFalse(f.update(m, later.received_at))
            self.assertEqual(f.state, prior)
        for now in (later.timestamp, later.received_at + 1, math.nan):
            self.assertFalse(f.update(later, now))
            self.assertEqual(f.state, prior)
        self.assertTrue(f.update(later, later.received_at))
        self.assertIsNone(synchronize_measurements((good, replace(later, valid=False)), 1))

    def test_buffer_regains_capture_order_without_backdating_late_arrivals(self):
        samples = read("imu", "gnss", "barometer", "rangefinder", seconds=0.2)
        stamps = [s.timestamp for s in samples]
        self.assertNotEqual(stamps, sorted(stamps))
        released = list(buffered_samples(samples))
        self.assertEqual([s.timestamp for s, _ in released], sorted(stamps))
        self.assertTrue(all(now >= s.received_at for s, now in released))
        late = replace(samples[0], received_at=1)
        self.assertEqual(list(buffered_samples([late])), [(late, 1)])
        self.assertFalse(VerticalEstimator().update(late, 1))
        with self.assertRaises(ValueError):
            list(buffered_samples(reversed(samples)))

    def test_descent_with_range_dropout_and_acceleration(self):
        def trajectory(t):
            return Scene(position_m=(0, 0, 4 - t + 0.1*t*t), velocity_m_s=(0, 0, -1 + 0.2*t),
                         specific_force_m_s2=(0, 0, GRAVITY + 0.2), surface_return=not 1 <= t < 2)

        estimator = VerticalEstimator()
        readings = read(*estimator.sources, scene=trajectory, seconds=3)
        rejected = Counter()
        for event, now in buffered_samples(readings):
            if not estimator.update(event, now):
                rejected[event.sensor_id] += 1
            p, c, v = estimator.state.covariance
            self.assertGreaterEqual(p*v, c*c)
        self.assertEqual(rejected, {"rangefinder": 40})
        state = estimator.state
        truth = trajectory(state.timestamp)
        self.assertAlmostEqual(state.height_m, truth.position_m[2], delta=0.05)
        self.assertAlmostEqual(state.climb_m_s, truth.velocity_m_s[2], delta=0.12)


class HealthAndReportTests(unittest.TestCase):
    def test_fields_are_typed_and_missing_load_never_becomes_zero(self):
        health = SensorHealth()
        subset = ("battery_vi", "battery_temp", "parcel_temp", "lid", "load_cell",
                  "link_monitor", "imu", "rangefinder")
        scene = Scene(payload_kg=0.3, latch_locked=False)
        for event in read(*subset, scene=scene, seconds=0.2):
            self.assertTrue(health.observe(event))
        fields = health.measured_fields(0.2)
        self.assertIsInstance(fields.battery_state, BatteryState)
        self.assertIsInstance(fields.compartment_state, CompartmentState)
        self.assertTrue(set(asdict(fields)).issubset(CONTRACT_FIELDS))
        self.assertAlmostEqual(fields.payload_mass, 0.3, delta=0.02)
        self.assertEqual(fields.compartment_state.status, "UNLOCKED")
        self.assertEqual(fields.fault_flags.bitmask, FAULT_BITS["lid"])
        self.assertFalse(health.observe(event))
        self.assertIsNone(health.measured_fields(2.0))
        invalid = SensorHealth()
        for event in read(*subset, scene=replace(scene, payload_kg=math.nan), seconds=0.2):
            invalid.observe(event)
        self.assertIsNone(invalid.measured_fields(0.2))

    def test_clean_frozen_and_burst_loss_flags(self):
        health = SensorHealth()
        names = ("imu", "rangefinder", "lid", "link_monitor")

        def fault(t):
            if 1 <= t < 2:
                return Scene(freeze=frozenset(("imu", "rangefinder")), link_loss=1)
            return Scene()

        detections = {}
        for sample in read(*names, scene=fault, seconds=3):
            health.observe(sample)
            flags = health.flags(sample.received_at)
            if 0.2 < sample.received_at < 1:
                self.assertEqual(flags.bitmask, 0)
            for name in health.frozen:
                self.assertTrue(flags.bitmask & FAULT_BITS["sensor"])
                detections.setdefault(name, sample.received_at - 1.0)
            if "link" in flags.labels:
                self.assertTrue(flags.bitmask & FAULT_BITS["link"])
                detections.setdefault("link", sample.received_at - 1.0)
        self.assertEqual(set(detections), {"imu", "rangefinder", "link"})
        self.assertTrue(all(0 < v <= 0.5 for v in detections.values()))
        self.assertEqual(health.flags(3.0).bitmask, 0)

    def test_gap_does_not_look_like_continuous_freeze(self):
        health = SensorHealth()
        samples = read("rangefinder", seconds=1, scene=Scene(freeze=frozenset(("rangefinder",))))
        for m in (samples[0], samples[-1]):
            health.observe(m)
        self.assertFalse(health.frozen)

    def test_health_obeys_custom_sampling_rates(self):
        manifest = tuple(replace(s, rate_hz=20) if s.sensor_id == "rangefinder" else s
                         for s in MANIFEST if s.sensor_id in ("imu", "rangefinder", "lid"))
        health = SensorHealth(manifest)
        for event in SensorSuite(manifest=manifest).stream(0.5):
            if isinstance(event, SensorSample):
                health.observe(event)
                if event.received_at > 0.1:
                    self.assertFalse(health.flags(event.received_at).labels)

    def test_strict_json_evidence_and_repeatability(self):
        report = sensor_report()
        self.assertEqual(report, json.loads(json.dumps(report, allow_nan=False)))
        self.assertEqual(report, sensor_report(42))
        self.assertNotEqual(report["fusion"], sensor_report(43)["fusion"])
        self.assertEqual(report["label"], "SIMULATION RESULTS")
        self.assertEqual(report["sensor_count"], 14)
        self.assertEqual(len(report["manifest"]), 14)
        self.assertTrue(all(s["valid_rate_hz"] == s["rate_hz"] for s in report["manifest"]))
        self.assertEqual(report["remote_id"]["sample_count"], 2)
        self.assertEqual(report["fusion"]["rejected"], 0)
        self.assertEqual(sum(report["fusion"]["accepted"].values()), 550)
        self.assertLess(report["fusion"]["height_rmse_m"], 0.05)
        self.assertEqual(report["health_trial"]["lost_packets"], 10)
        self.assertEqual(report["health_trial"]["flags_after_recovery"], [])
        camera = report["camera"]
        self.assertEqual(camera["marker_detections"], 40)
        self.assertTrue(camera["obstruction_detected"])
        self.assertEqual(len(camera["range_trace"]), 40)
        for name in ("front", "belly", "obstructed_belly"):
            frame = camera[name]
            pixels = decompress(b64decode(frame["rgb8_zlib_base64"]))
            self.assertEqual(len(pixels), 3 * frame["width"] * frame["height"])
        errors = [row["reference_height_m"] - row["range_m"] for row in camera["range_trace"]]
        self.assertLess(max(map(abs, errors)), 0.08)
