# Fault detection and recovery

**SIMULATION RESULTS** · PDF Part 5, pages 22–23 and Stage A criterion 4, page 26 · AEROX.md §9

Can the monitor distinguish a fault from ordinary telemetry noise soon enough
to change the simulated mission? A severity threshold only tells us what happens
after somebody declares a fault. Here the injector changes measurements. The
detector sees those measurements and their simulation timestamps. Only the
scorer knows the injection windows.

## Run and inspect

From the project root, use Python 3.10 and the standard library.

```bash
python3 -B -m unittest discover -s tests -p 'test_fault_signals.py' -v
python3 -B -m unittest discover -s tests -p 'test_stage_a_safety.py' -v
python3 -B -m unittest discover -s tests -p 'test_operations.py' -v
python3 -B -m aerox_core.safety.fault_eval --seed 42
python3 -B -m aerox_core.safety.fault_eval --seed 42 --svg
```

The CLI prints JSON by default. The SVG option prints the seven deterministic
confusion matrices and one link-loss trajectory. To save both in a fresh evidence
directory, run the following commands there with the package on the Python path.

```bash
set -C
python3 -B -m aerox_core.safety.fault_eval --seed 42 > faults-42.json
python3 -B -m aerox_core.safety.fault_eval --seed 42 --svg > faults-42.svg
```

`aerox_core.safety.fault_eval.evaluate_faults(seed: int = 42) -> dict` returns
the same JSON-compatible data. Each entry in `trials` gives a flight seed,
injection windows, per-detector latency, spurious labels, the union of detected
flags, hard-check results and recovery events. The events record changes in
action or **current** bitmask. The mission contract still has 14 fields.

## What changes and how the monitor decides

`fault_signals.py` generates 10 Hz snapshots over 10 simulated seconds.
Each faulty run has a clean control with the same seed, phase and random draws.
Noise is drawn even when a measurement is held or dropped. The three repeats
vary onset, flight seed and, where applicable, single-rotor loss. The batch
contains 12 single-fault scenarios and four combined scenarios per repeat.

**DESIGN ASSUMPTION** · The following synthetic parameters and thresholds are
for this test fixture. The battery capacity, reserve, maximum wind and return
speed come from the project configuration. Labels and unsigned bits come from
`aerox_core.contracts.FaultFlags`.

| Label and bit value | Injected evidence | Deterministic decision and response |
|---|---|---|
| sag · 1 | Raise pack resistance and draw extra current, or emulate a cold pack | Voltage ≤ 19.8 V, SoC ≤ reserve, excess drop ≥ 1 V or a growing drop over 0.5 V. Divert to the nearer free pad or return home. Land at reserve. |
| motor · 2 | Reduce one rotor's speed to model 15%, 50% or 100% thrust loss and perturb gyro rate | Estimated thrust loss ≥ 12%, or ≥ 8% with gyro magnitude above 0.1 rad/s. Start controlled landing. |
| gps · 4 | Jump by 12 m, lose the fix or raise HDOP | Missing fix, horizontal disagreement with odometry above 5 m or HDOP ≥ 3. Hold for 1 s, then land. |
| sensor · 8 | Repeat the previous IMU gyro or range reading | Zero spread for 0.4 s of continuous snapshots. Select backup and land. A gap over 0.15 s resets the window. |
| gust · 16 | Add ±11 m/s crosswind and correlated roll effort | Wind magnitude above the configured limit, or above 75% of it with roll magnitude above 0.22 rad. Hold, then land. |
| link · 32 | Suppress every heartbeat during the burst | Local heartbeat age ≥ 0.5 s. Return home and land without a cloud command. |
| lid · 64 | Open the lid or release the latch before the arming check | Alert immediately, pass the blocking state to the takeoff interlock at 2 s and remain disarmed. In-flight contact loss routes to landing. |

Ohm's law gives voltage drop `I R` and resistive heating `I² R`. The monitor
compares measured voltage with `19.8 + 5.4 SoC − 0.04 I` volts. Subtracting
the expected load response prevents a normal increase of 5 A and corresponding
0.20 V drop from looking like a failing pack. In the rotor model, thrust varies
as angular speed squared. A 15% loss at 720 rad/s corresponds to
`720 √0.85 ≈ 664 rad/s` before measurement noise.

`fault_detection.SignalMonitor.update` takes one `Signals` record and returns a
`Detection`. Duplicate or decreasing timestamps and malformed measurements
raise `ValueError`. A missing GNSS fix is represented explicitly by `None`.
Callers must withhold routine commands on invalid telemetry. Each flight needs
a fresh monitor.

## Three detectors on identical input

- **Deterministic** uses the rules above and owns recovery. In `recovery.py`,
  motor loss, sensor failure and in-flight lid faults take priority over hold,
  which takes priority over travel. A latched abort survives signal recovery.
  A link loss followed by motor loss interrupts the return. No automatic
  action can cut motors in flight.
- **Residual** compares positive model errors with assumed noise scales.
  Voltage uses 0.05 V, fractional thrust error 0.008, position innovation
  0.56 m and crosswind 1.4 m/s. Quiet windows, heartbeat age, missing fixes,
  HDOP and contacts have explicit scores. A score above 4.5 raises an advisory.
  Discrete scores have no Gaussian probability interpretation.
- **Learned** fits a rank-one linear autoencoder to 2,000 clean snapshots
  from seeds 1–20. Evaluation flight seeds are at least 1,000. Power iteration
  estimates the principal axis `u` of the centered residuals. For centered
  vector `x`, reconstruction is `u (uᵀ x)`. A channel alerts when absolute
  reconstruction error exceeds its clean 99.9th percentile with a minimum
  threshold of one score unit. No injected labels enter training. A high
  variance channel can be reconstructed well even during a fault.

For a window of W snapshots and d = 7 channels, online work and monitor storage
scale as O(W + d) per update. W is normally five snapshots. Fitting on N clean
samples costs O(Nd² + 40d² + dN log N) including threshold sorting, with
O(Nd + d²) storage. Recovery retains changes in state for the audit trail.

## Worked example from seed 42

Flight 2585651756 received its last heartbeat at 0.7 s. The burst began at
0.8 s. At 1.2 s, heartbeat age was 0.5 s and bit 32 rose. **Detection latency
was 1.2 − 0.8 = 0.4 s**. The watchdog and the injected outage have different
start times. The position at detection was `3 + 1.5 × 1.2 = 4.8 m`.
Returning at 2 m/s took 2.4 s. Descent from 2 m at 0.8 m/s took another
2.5 s. Touchdown occurred at 6.1 s. Heartbeats had resumed at 2.6 s, while
the return remained latched.

```python
from aerox_core.safety.fault_detection import SignalMonitor
from aerox_core.safety.fault_signals import Injection, signal_stream
from aerox_core.safety.faults import FaultCategory
from aerox_core.safety.recovery import Recovery

monitor, recovery = SignalMonitor(), Recovery()
outage = Injection(FaultCategory.COMMUNICATION_LOSS, 0.8, 2.6)
for sample in signal_stream(2585651756, (outage,)):
    recovery.step(sample, monitor.update(sample))
print(recovery.events)
```

## Scoring and observed results

**SIMULATION RESULTS** · Seed 42, Python 3.10.12. The three focused discovery
commands above passed 18, 11 and 6 tests respectively.

| Detector | TP | FN | FP | TN | Recall | FP / negatives | Controls with alerts | Mean / max delay, s |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Deterministic | 60 | 0 | 0 | 612 | 100% | 0% | 0/48 | 0.122 / 0.4 |
| Residual | 60 | 0 | 3 | 609 | 100% | 0.49% | 2/48 | 0.080 / 0.3 |
| Learned | 51 | 9 | 59 | 553 | 85% | 9.64% | 19/48 | 0.020 / 0.1 |

Each category gets one decision per trial, giving 96 × 7 = 672 opportunities.
The 12 combined trials add 12 positive labels to the 48 faulty trials.
A TP requires a rising edge in the matching half-open interval [start, end).
An early persistent alarm cannot earn a hit. Extra out-of-window edges are
listed separately. An absent category with any alarm is one FP. Recall is
TP / (TP + FN). False-alarm rate is FP / (FP + TN). Delay averages include
hits only. Misses have null latency. The learned detector missed all nine
freezes, so its short average delay is misleading in isolation.

Of 48 matched controls, 42 were airborne and six were pre-arm checks.
Airborne controls with alerts numbered 0, 2 and 18 respectively. The
deterministic 0/48 control rate has a descriptive 95% Wilson interval of
0–7.41%. The scripted mix and shared noise within pairs limit extrapolation.

The deterministic checks caught 36/36 hard cases. The suite requires every
sag warning before reserve and within 0.1 s, immediate lid detection with
takeoff refusal, and freeze and heartbeat alarms within 0.5 s of onset.
The replay completed 48/48 expected responses including six pre-arm refusals.
Success requires timely detection, no extraneous deterministic alarms, the
expected action sequence and the required terminal state. A detected fault
with a truncated descent fails.

Repeating `evaluate_faults(s)` for `s in range(10)` yielded 360/360 hard
catches and 480/480 expected responses. Clean controls with alerts numbered
0/480, 35/480 and 236/480. The learned model missed 90/90 frozen sensors.
The deterministic baseline remains the recovery authority.

## Limits and exercises

The injector replays synthetic nominal motion with corruptions. Recovery is
a separate kinematic replay with bounded travel and descent rates, an assumed
clear area and a fictional pad. It does not feed motion back into the sensors,
model thrust authority after a rotor failure, execute actual backup fusion,
reserve a charger or validate PX4, Isaac Sim or real aircraft. Each trial
scores one interval per category. These results alone cannot establish Stage A
completion or real-world safety.

1. Why might a quantized, healthy rangefinder look frozen? Replace several
   clean samples with rounded values and measure the change in false alarms.
2. Move the link burst to just below the watchdog timeout. Predict the
   outcome from the timestamp of the last received heartbeat, then replay it.
3. Compare the linear model with a rolling change detector on unseen noise
   profiles. Keep learned decisions advisory and include weak disturbances,
   delayed messages and coupled plant recovery in further trials.
