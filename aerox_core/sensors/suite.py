"""Reproducible Part 2 evidence. No simulator, files, network or RF required."""
from __future__ import annotations

from base64 import b64encode
from collections import Counter
from dataclasses import asdict
from math import sqrt
from statistics import fmean
from zlib import compress

from .camera import RGBFrame, landing_observation, nadir_transform, observe_pad
from .fusion import VerticalEstimator, buffered_samples
from .health import SensorHealth
from .manifest import MANIFEST, RemoteIDStub, SensorSpec
from .models import SensorSample
from .streams import Scene, SensorSuite


def _image_evidence(frame: RGBFrame) -> dict:
    return {"width": frame.width, "height": frame.height, "focal_px": frame.focal_px,
            "rgb8_zlib_base64": b64encode(compress(frame.rgb)).decode("ascii")}


def _channel_report(spec: SensorSpec, events: list[SensorSample], duration: float) -> dict:
    valid = [event for event in events if event.valid]
    return {
        "sensor_id": spec.sensor_id, "frame_id": spec.frame_id,
        "rate_hz": spec.rate_hz, "rate_bounds_hz": list(spec.rate_bounds_hz),
        "channels": list(spec.channels), "noise_std": list(spec.noise_std),
        "latency_s": spec.latency_s, "jitter_s": spec.jitter_s,
        "dropout_probability": spec.dropout_probability,
        "sample_count": len(events), "valid_count": len(valid),
        "valid_rate_hz": len(valid) / duration,
        "first_timestamp_s": events[0].timestamp, "last_timestamp_s": events[-1].timestamp,
        "max_timestamp_jitter_s": max(abs(m.timestamp - m.sequence_number / spec.rate_hz)
                                      for m in events),
        "first_value": list(valid[0].value) if valid and spec.channels else None,
    }


def _descent(t: float) -> Scene:
    return Scene(position_m=(0.0, 0.0, 3.0 - 0.6*t), velocity_m_s=(0.0, 0.0, -0.6),
                 pad_m=(0.25, -0.125, 0.0), payload_kg=0.30, armed=True, current_a=13.0,
                 motor_rpm=(6770.0, 6780.0, 6770.0, 6780.0))


def _fusion_report(samples: list[SensorSample]) -> dict:
    estimator = VerticalEstimator()
    inputs = (s for s in samples if s.sensor_id in estimator.sources)
    accepted = Counter()
    rejected = 0
    errors = []
    for sample, now in buffered_samples(inputs):
        if not estimator.update(sample, now):
            rejected += 1
            continue
        accepted[sample.sensor_id] += 1
        if sample.sensor_id == "rangefinder":
            # The reference trajectory is available to the scorer only.
            errors.append(estimator.state.height_m - _descent(sample.timestamp).position_m[2])
    state = estimator.state
    p, c, v = state.covariance
    return {"accepted": dict(accepted), "rejected": rejected,
            "timestamp_s": state.timestamp, "height_m": state.height_m,
            "climb_m_s": state.climb_m_s, "covariance": [[p, c], [c, v]],
            "evaluation_samples": len(errors),
            "height_rmse_m": sqrt(fmean(e*e for e in errors)) if errors else None}


def _camera_report(channels: dict[str, list[SensorSample]], seed: int) -> dict:
    trace = []
    for camera in channels["belly_camera"]:
        # Choose only data available by image delivery, with skew checked by observe_pad.
        ranges = (r for r in channels["rangefinder"] if r.received_at <= camera.received_at)
        distance = min(ranges, key=lambda r: abs(r.timestamp - camera.timestamp))
        obs = observe_pad(camera.image, distance.value[0] if distance.valid else None,
                          camera.timestamp, transform=nadir_transform(camera.timestamp),
                          range_timestamp=distance.timestamp,
                          range_variance=distance.covariance[0] if distance.valid else 0.0)
        trace.append({"image_timestamp_s": camera.timestamp, "range_timestamp_s": distance.timestamp,
                      "range_m": obs.range_m, "offset_m": list(obs.offset_m) if obs.valid else None,
                      "offset_covariance_m2": list(obs.covariance_m2) if obs.valid else None,
                      "blocked": obs.blocked,
                      "reference_height_m": _descent(distance.timestamp).position_m[2]})
    blocked = landing_observation(0, 0, 2, blocked=True, seed=seed)
    return {"front": _image_evidence(channels["front_camera"][0].image),
            "belly": _image_evidence(channels["belly_camera"][0].image),
            "obstructed_belly": _image_evidence(blocked.frame),
            "obstruction_detected": blocked.blocked,
            "marker_detections": sum(row["offset_m"] is not None for row in trace),
            "range_trace": trace}


def _health_report(seed: int) -> dict:
    def injection(t: float) -> Scene:
        return Scene(payload_kg=0.30 if t >= 1 else 0.0,
                     link_loss=1.0 if 0.5 <= t < 1.5 else 0.0,
                     freeze=frozenset(("imu", "rangefinder")) if 0.5 <= t < 1.5 else frozenset())

    health = SensorHealth()
    mass = ([], [])
    detected = {}
    loss_count = 0
    subset = tuple(s for s in MANIFEST if s.sensor_id in
                   ("imu", "rangefinder", "load_cell", "lid", "link_monitor"))
    for event in SensorSuite(seed, subset).stream(2.0, injection):
        if isinstance(event, RemoteIDStub):
            continue
        health.observe(event)
        if event.sensor_id == "load_cell" and event.valid:
            mass[int(event.timestamp)].append(event.value[0])
        if event.reason == "packet_loss":
            loss_count += 1
        for name in health.frozen:
            detected.setdefault(name, event.received_at - 0.5)
        if "link" in health.flags(event.received_at).labels:
            detected.setdefault("link", event.received_at - 0.5)
    return {"empty_mean_kg": fmean(mass[0]), "loaded_mean_kg": fmean(mass[1]),
            "lost_packets": loss_count, "detection_delay_s": detected,
            "flags_after_recovery": list(health.flags(2.0).labels)}


def sensor_report(seed: int = 42) -> dict:
    """JSON-compatible evidence for a two-second descent and separate fault trial."""
    duration = 2.0
    samples, remote = [], []
    channels = {spec.sensor_id: [] for spec in MANIFEST}
    health = SensorHealth()
    for event in SensorSuite(seed).stream(duration, _descent):
        if isinstance(event, RemoteIDStub):
            remote.append(event)
            continue
        channels[event.sensor_id].append(event)
        samples.append(event)
        if event.received_at <= duration:
            health.observe(event)
    fields = health.measured_fields(duration)
    measured = asdict(fields) if fields else None
    if measured:
        measured["fault_flags"]["labels"] = list(fields.fault_flags.labels)
    return {
        "label": "SIMULATION RESULTS", "seed": seed, "duration_s": duration,
        "assumptions": "DESIGN ASSUMPTION — level flight, synthetic RGB, local ENU, flat pad",
        "sensor_count": len(channels),
        "manifest": [_channel_report(s, channels[s.sensor_id], duration) for s in MANIFEST],
        "remote_id": {**asdict(remote[0]), "rate_hz": 1, "sample_count": len(remote)},
        "measured_fields": measured, "camera": _camera_report(channels, seed),
        "fusion": _fusion_report(samples), "health_trial": _health_report(seed),
    }
