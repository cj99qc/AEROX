"""Part 5 synthetic signal, timing, recovery and audit checks."""

from dataclasses import replace
import json
import math
import subprocess
import sys
import unittest
from xml.etree import ElementTree as ET

from aerox_core.contracts import FaultFlags
from aerox_core.models.config import DEFAULT
from aerox_core.safety import FaultCategory as Fault
from aerox_core.safety.fault_detection import ResidualAutoencoder, SignalMonitor
from aerox_core.safety.fault_eval import _calibration, _counts, _trial, evaluate_faults
from aerox_core.safety.fault_plot import fault_svg
from aerox_core.safety.fault_signals import Injection, signal_stream
from aerox_core.safety.recovery import Recovery


class SignalTests(unittest.TestCase):
    def test_paired_replay_and_real_signal_corruptions(self):
        events = tuple(Injection(f, 0.8, 1.8) for f in Fault)
        clean = list(signal_stream(17, duration_s=2))
        faulty = list(signal_stream(17, events, duration_s=2))
        self.assertEqual(faulty, list(signal_stream(17, events, duration_s=2)))
        self.assertNotEqual(faulty, list(signal_stream(18, events, duration_s=2)))
        self.assertEqual(clean[:8], faulty[:8])
        s, base = faulty[8], clean[8]
        self.assertEqual(s.timestamp_s, 0.8)
        self.assertGreater(s.current_a, base.current_a)
        self.assertLess(s.voltage_v, base.voltage_v - 2)
        ratios = sorted((x / y) ** 2 for x, y in zip(s.rotors_rad_s, base.rotors_rad_s))
        self.assertAlmostEqual(ratios[0], 0.65)
        self.assertEqual(ratios[1:], [1, 1, 1])
        self.assertAlmostEqual(abs(s.gnss_x_m - base.gnss_x_m), 12)
        self.assertEqual(s.odometry_x_m, base.odometry_x_m)
        self.assertEqual(s.gyro_rad_s, faulty[7].gyro_rad_s)
        self.assertAlmostEqual(abs(s.crosswind_m_s - base.crosswind_m_s), 11)
        self.assertFalse(s.heartbeat or s.lid_closed)
        self.assertEqual(faulty[18].rotors_rad_s, clean[18].rotors_rad_s)
        self.assertEqual(faulty[18].gnss_x_m, clean[18].gnss_x_m)
        monitor = SignalMonitor()
        flags = [monitor.update(x).fault_flags for x in faulty]
        self.assertEqual(flags[7], FaultFlags())
        self.assertEqual(flags[13], FaultFlags(127, ("sag", "motor", "gps", "sensor",
                                                   "gust", "link", "lid")))
        self.assertEqual(flags[-1], FaultFlags())

    def test_motor_loss_full_range_immediate_on_one_rotor(self):
        for loss in (0.15, 0.5, 1.0):
            event = Injection(Fault.MOTOR_ABNORMALITY, 0, 1, thrust_loss=loss)
            s = next(signal_stream(35, (event,)))
            self.assertEqual(SignalMonitor().update(s).fault_flags, FaultFlags(2, ("motor",)))
            self.assertEqual(min(s.rotors_rad_s) == 0, loss == 1)

    def test_time_window_for_each_frozen_sensor_and_reset(self):
        for mode in ("imu", "range"):
            event = Injection(Fault.SENSOR_FAILURE, 0.3, 1.0, mode)
            samples = list(signal_stream(55, (event,), duration_s=1.1))
            monitor = SignalMonitor()
            masks = [monitor.update(s).fault_flags.bitmask for s in samples]
            self.assertEqual(masks, [0] * 6 + [8] * 4 + [0])
            monitor = SignalMonitor()
            monitor.update(samples[2])
            self.assertFalse(monitor.update(samples[9]).deterministic, "missing history")

    def test_watchdog_uses_elapsed_time_and_resets(self):
        monitor = SignalMonitor()
        s = next(signal_stream(6))
        for t, received, lost in ((0, True, False), (0.49, False, False),
                                  (0.5, False, True), (0.55, True, False)):
            result = monitor.update(replace(s, timestamp_s=t, heartbeat=received))
            self.assertEqual(Fault.COMMUNICATION_LOSS in result.deterministic, lost)

    def test_limits_and_unlabelled_readings(self):
        sample = next(signal_stream(9))
        for changes, label in (
            # Isolate the absolute voltage floor even when the model predicts it.
            (dict(voltage_v=19.8, current_a=30, soc=0.21), "sag"),
            (dict(soc=DEFAULT.reserve_fraction), "sag"),
            (dict(gnss_x_m=None), "gps"),
            (dict(hdop=3.0), "gps"),
            (dict(crosswind_m_s=-(DEFAULT.safety.max_wind_m_s + 0.01)), "gust"),
            (dict(latch_locked=False), "lid"),
        ):
            result = SignalMonitor().update(replace(sample, **changes))
            self.assertEqual(result.fault_flags.labels, (label,))

    def test_compensated_voltage_trend_separates_load_from_anomalous_drop(self):
        sample = next(signal_stream(7))
        monitor = SignalMonitor()
        monitor.update(sample)
        expected = replace(sample, timestamp_s=0.1, current_a=sample.current_a + 5,
                           voltage_v=sample.voltage_v - 0.2)
        self.assertFalse(monitor.update(expected).deterministic)
        excess = replace(expected, timestamp_s=0.2, voltage_v=expected.voltage_v - 0.65)
        self.assertEqual(monitor.update(excess).fault_flags.labels, ("sag",))

    def test_invalid_samples_schedules_and_reordered_timestamps(self):
        s = next(signal_stream(23))
        for changes in (dict(voltage_v=math.nan), dict(gnss_x_m=math.inf), dict(soc=True),
                        dict(soc=-0.1), dict(lid_closed=1), dict(rotors_rad_s=(0,))):
            with self.assertRaises(ValueError):
                replace(s, **changes)
        for start, end in ((1, 1), (0, math.inf), (math.nan, 2), (-1, 0)):
            with self.assertRaises(ValueError):
                Injection(Fault.SENSOR_FAILURE, start, end)
        with self.assertRaises(ValueError):
            Injection(Fault.MOTOR_ABNORMALITY, 0, 1, "range")
        with self.assertRaises(ValueError):
            Injection(Fault.MOTOR_ABNORMALITY, 0, 1, thrust_loss=1.1)
        monitor = SignalMonitor()
        monitor.update(replace(s, timestamp_s=1))
        for t in (1, 0):
            with self.assertRaises(ValueError):
                monitor.update(replace(s, timestamp_s=t))


class RecoveryTests(unittest.TestCase):
    def test_advisory_cannot_route_or_suppress_a_hard_fault(self):
        s = next(signal_stream(8))
        s = replace(s, gnss_x_m=s.odometry_x_m + 3)
        monitor = SignalMonitor()
        recovery = Recovery()
        result = monitor.update(s)
        self.assertIn(Fault.GNSS_DEGRADATION, result.residual)
        recovery.step(s, result)
        self.assertEqual(recovery.action, "CRUISE")
        s = replace(s, timestamp_s=0.1, soc=DEFAULT.reserve_fraction,
                    gnss_x_m=s.odometry_x_m)
        result = monitor.update(s)
        self.assertNotIn(Fault.BATTERY_VOLTAGE_SAG, result.residual)
        recovery.step(s, result)
        self.assertEqual(recovery.action, "CONTROLLED_LAND")
        self.assertTrue(recovery.armed)

    def test_no_free_pad_returns_home_then_disarms_only_at_touchdown(self):
        monitor, recovery = SignalMonitor(), Recovery(free_pad_x_m=None)
        event = Injection(Fault.BATTERY_VOLTAGE_SAG, 0.8, 1.4)
        for sample in signal_stream(3, (event,)):
            recovery.step(sample, monitor.update(sample))
            self.assertEqual(recovery.armed, recovery.z > 0)
            if sample.timestamp_s == 1.5:
                self.assertEqual(recovery.action, "RTL", "clearing cannot resume cruise")
        self.assertEqual(recovery.action, "LANDED")
        self.assertAlmostEqual(recovery.x, 0)

    def test_inflight_latch_alarm_cannot_cut_motors(self):
        s = replace(next(signal_stream(5)), latch_locked=False)
        recovery = Recovery()
        recovery.step(s, SignalMonitor().update(s))
        self.assertTrue(recovery.operator_alert and recovery.armed)
        self.assertEqual(recovery.action, "CONTROLLED_LAND")


class EvaluationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = evaluate_faults()
        cls.model = ResidualAutoencoder.fit(_calibration())

    def test_cli_matches_json_api_and_is_reproducible(self):
        run = subprocess.run([sys.executable, "-B", "-m", "aerox_core.safety.fault_eval",
                              "--seed", "42"], check=True, capture_output=True, text=True)
        self.assertEqual(json.loads(run.stdout), self.report)
        json.dumps(self.report, allow_nan=False)
        self.assertEqual(self.report["label"], "SIMULATION RESULTS")
        with self.assertRaises(ValueError):
            evaluate_faults(None)

    def test_figure_uses_recorded_trajectory(self):
        graphic = ET.fromstring(fault_svg(self.report))
        self.assertIn("SIMULATION RESULTS", " ".join(graphic.itertext()))
        paths = graphic.findall("{*}polyline")
        self.assertEqual(len(paths), 2)
        self.assertNotEqual(paths[0].get("points"), paths[1].get("points"))
        for path in paths:
            self.assertTrue(path.get("points").endswith("920.00,520.00"))

    def test_late_hard_check_fails_even_if_recovery_finishes(self):
        fault = Fault.COMMUNICATION_LOSS
        truth = (Injection(fault, 1.0, 3.5),)
        actual = (Injection(fault, 1.6, 3.5),)
        trial = _trial(signal_stream(44, actual), truth, "RTL", self.model)
        self.assertGreater(trial["latency_s"]["deterministic"][fault.value], 0.5)
        self.assertFalse(trial["hard_interlocks"][fault.value])
        self.assertEqual(trial["recovery"]["outcome"], "LANDED")
        self.assertFalse(trial["recovery"]["success"])

    def test_early_and_late_alarms_are_not_true_positives(self):
        f = Fault.GNSS_DEGRADATION
        truth = (Injection(f, 1.0, 1.5),)
        for injected in (Injection(f, 0.6, 1.4), Injection(f, 1.5, 1.9)):
            result = _trial(signal_stream(32, (injected,)), truth, "HOLD", self.model)
            self.assertIsNone(result["latency_s"]["deterministic"][f.value])
            self.assertIn(f.value, result["false_alarms"]["deterministic"])
            self.assertFalse(result["recovery"]["success"])

    def test_confusion_counts_include_false_alarm_and_missed_event(self):
        f = Fault.MOTOR_ABNORMALITY
        injected = (Injection(f, 0.7, 2),)
        rows = [_trial(signal_stream(878, observed), labelled, "CONTROLLED_LAND", self.model)
                for observed in ((), injected) for labelled in ((), injected)]
        counts = _counts(rows, "deterministic", (f,))
        self.assertEqual([counts[k] for k in ("tp", "tn", "fp", "fn")], [1] * 4)
        self.assertEqual(counts["recall"], 0.5)
        self.assertEqual(counts["false_alarm_rate"], 0.5)

    def test_hit_alone_does_not_complete_recovery(self):
        event = Injection(Fault.MOTOR_ABNORMALITY, 0.7, 2)
        short = _trial(signal_stream(5, (event,), duration_s=1.2), (event,),
                       "CONTROLLED_LAND", self.model)
        self.assertEqual(short["latency_s"]["deterministic"][event.category.value], 0)
        self.assertFalse(short["recovery"]["success"])
        self.assertGreater(short["recovery"]["events"][-1]["altitude_m"], 0)
        wrong = _trial(signal_stream(5, (event,)), (event,), "RTL", self.model)
        self.assertFalse(wrong["recovery"]["success"])

    def test_balanced_batch_all_seven_channels_and_hard_deadlines(self):
        report = self.report
        self.assertEqual(report["clean_trials"], report["faulty_trials"])
        self.assertEqual(report["combined_trials"], 12)
        self.assertEqual(report["hard_interlocks"]["total"], 36)
        self.assertEqual(report["hard_interlocks"]["caught"], 36)
        self.assertEqual(report["recovery"]["success_count"], report["faulty_trials"])
        self.assertEqual(report["recovery"]["clean_success_count"], report["clean_trials"])
        self.assertEqual(set(report["detectors"]), {"deterministic", "residual", "learned"})
        for name, metrics in report["detectors"].items():
            self.assertEqual(set(metrics["per_category"]), {f.value for f in Fault})
            overall = metrics["overall"]
            self.assertEqual(overall["tp"] + overall["fn"], 60)
            self.assertEqual(overall["fp"] + overall["tn"], 612)
            clean = [t for t in report["trials"] if not t["injections"]]
            alerts = sum(bool(t["false_alarms"][name]) for t in clean)
            self.assertEqual(metrics["clean_false_alarm_rate"], alerts / len(clean))
            for key in ("tp", "tn", "fp", "fn"):
                self.assertEqual(sum(c[key] for c in metrics["per_category"].values()),
                                 overall[key])
        deterministic = report["detectors"]["deterministic"]
        self.assertEqual(deterministic["clean_false_alarms"], 0)
        self.assertGreater(deterministic["clean_false_alarm_rate_wilson95"][1], 0)
        self.assertEqual(report["clean_airborne_trials"], 42)
        self.assertGreater(report["detectors"]["residual"]["clean_false_alarms"], 0)
        self.assertGreater(report["detectors"]["learned"]["overall"]["fn"], 0)
        for row in deterministic["per_category"].values():
            self.assertEqual(row["recall"], 1)
            self.assertLessEqual(row["latency_s_max"], 0.5)

    def test_combined_masks_routes_and_observed_terminal_state(self):
        for trial in self.report["trials"]:
            kinds = {i["mode"] for i in trial["injections"]}
            expected = sum(self.report["fault_bits"][i["category"]] for i in trial["injections"])
            flags = FaultFlags(**trial["fault_flags"])
            self.assertEqual(flags.bitmask, expected)
            outcome = trial["recovery"]
            path = outcome["events"]
            self.assertTrue(outcome["success"])
            self.assertIn(expected, [e["bitmask"] for e in path])
            if not kinds:
                self.assertEqual(outcome["outcome"],
                                 "CLEARED_TO_ARM" if trial["prearm"] else "CRUISE")
            elif trial["prearm"]:
                self.assertEqual(outcome["outcome"], "BLOCK_ARM")
                self.assertTrue(outcome["operator_alert"])
                self.assertTrue(all(not e["armed"] for e in path))
            else:
                self.assertEqual(outcome["outcome"], "LANDED")
                self.assertEqual(path[-1]["altitude_m"], 0)
                self.assertTrue(all(e["armed"] == (e["altitude_m"] > 0) for e in path))
                if "jump" in kinds or "gust" in kinds:
                    self.assertEqual(outcome["actions"][1], "HOLD")
                    self.assertEqual(path[1]["x_m"], path[-1]["x_m"])
                if "drag" in kinds and "silence" in kinds:
                    self.assertEqual(outcome["actions"][1:3], ["RTL", "CONTROLLED_LAND"])
                    self.assertGreater(path[-1]["x_m"], 0)
                if kinds & {"range", "imu"}:
                    self.assertTrue(outcome["backup_selected"])
                if kinds & {"load", "cold"}:
                    self.assertGreater(trial["soc_at_sag_detection"], DEFAULT.reserve_fraction)
                    self.assertEqual(path[-1]["x_m"], 2)
