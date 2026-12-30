# Sensor fusion on a simulated descent

A downward camera gives angles. A rangefinder gives distance along one ray.
Neither alone tells the controller how far east and north the pad lies.
The two measurements can also describe different instants. This chapter
follows a frame through Part 2 of the local PDF (pp. 16–17) and AEROX.md §6.

## Reproduce the evidence

Run these commands at the repository root with Python 3.10. The simulation uses
the standard library, writes no evidence files and makes no network calls.

```sh
python3 -B -m unittest discover -s tests -p 'test_sensor_suite.py' -v
python3 -B -m unittest discover -s tests -p 'test_simulation.py' -v
python3 -B -m unittest discover -s tests -p 'test_operations.py' -v
python3 -B - <<'PY'
import json
from aerox_core.sensors.suite import sensor_report
print(json.dumps(sensor_report(42), indent=2, allow_nan=False))
PY
```

`sensor_report(seed=42)` returns a JSON-compatible dictionary. The main trial
descends from 3.0 m at 0.6 m/s for two seconds above a flat pad. An independent
trial adds a 0.30 kg dummy parcel at 1 s and injects a freeze and link loss from
0.5 to 1.5 s. The report labels all results **SIMULATION RESULTS**. The rates
below are simulated sampling rates. They give no wall-clock throughput guarantee.

```text
Scene(t) → SensorSuite.stream → SensorSample in delivery order
                                 ├─ SensorHealth → measured contract fields
                                 ├─ buffered_samples → VerticalEstimator
                                 └─ RGB + range + image-time transform → observe_pad
Scene(t) → evaluation reference → errors in sensor_report
```

The simulator gives only the transducers and scorer access to the scene.
Keep the reference heights, injected conditions, event diagnostics and whole
report outside any policy input. The estimator uses measurements and their
timing. The camera detector reads pixels, measured range and a stamped rotation.

## Manifest and physical assumptions

**DESIGN ASSUMPTION** applies to every uncalibrated model and parameter below.
See [manifest.py](../../aerox_core/sensors/manifest.py) for channel order, units,
per-channel standard deviations and the PDF rate bounds, and
[streams.py](../../aerox_core/sensors/streams.py) for the source equations.

| Stream | Hz | Delay (ms) | Signal and imperfection |
|---|---:|---:|---|
| `gnss` | 10 | 60 | Local ENU position and velocity, 0.8 m horizontal σ and multipath offset |
| `imu` | 200 | 2 | Body specific force and angular rate, white noise plus a bias random walk |
| `barometer` | 25 | 15 | Exponential pressure law, 3.6 Pa σ, temperature-dependent altitude drift |
| `magnetometer` | 25 | 8 | Body field in µT, fixed offset and motor-current interference |
| `front_camera` | 15 | 35 | RGB8 box at centre depth, exposure, haze and speed-dependent blur |
| `belly_camera` | 20 | 30 | RGB8 pad, distortion, jitter, exposure, shadow, glare and optional red box |
| `rangefinder` | 40 | 10 | Vertical height above pad, 0.02 m σ, 0.05–10 m return window and surface misses |
| `depth` | 10 | 20 | Three forward rays, 0.03 m σ, scan rejected if any ray misses the visibility-limited range |
| `battery_vi` | 10 | 10 | Voltage, current, SoC, health and four rotor speeds in RPM, 0.05 V and 0.2 A σ |
| `battery_temp` | 2 | 50 | First-order heating and cooling, 0.5 °C σ |
| `load_cell` | 10 | 25 | 0.005 kg σ plus vibration when armed |
| `lid` | 10 | 5 | Closed and latched contacts, bounce toward open and stuck-open injection |
| `parcel_temp` | 1 | 50 | First-order drift towards ambient temperature, 0.3 °C σ |
| `link_monitor` | 10 | 10 | RSSI, observed packet latency and programmable 0–100% packet loss |

The manifest has 14 sensors. Motor telemetry shares the electrical stream.
Temperature enters the thermal and pressure models. A separate 1 Hz
`RemoteIDStub` carries `SIM_ONLY_NO_RF`, `rf_broadcast=False` and
`real_hardware_required=True`. It is an in-memory status record only.

For most numeric channels the model adds a bias and a zero-mean Gaussian
draw. The diagonal variance records the independent noise term before
clipping. Slow drift, systematic calibration error, clipping and correlated
environmental errors need separate analysis. Each IMU bias increment has
standard deviation proportional to $\sqrt{\Delta t}$. A stationary level IMU
therefore measures about +9.80665 m/s² on its up axis despite zero climb.

For a pack at temperature $T$ in °C, the assumed resistance in ohms is
$R=0.035[1+0.02\max(0,20-T)]$. Terminal voltage is
$19.8 + 5.4\,\mathrm{SoC} - IR$. At 85% charge and 13 A, a 20 °C pack
gives $24.39-0.455=23.935$ V before noise. At −10 °C the drop rises to
0.728 V. Electrical loss $I^2R$ drives a first-order thermal response with
60 s time constant. The parcel relaxes toward ambient over 240 s. The caller
supplies SoC, pack temperature for sag and RPM. This model has no closed
battery discharge or motor control loop.

## Sample clocks, validity and health

`SensorSuite(seed, manifest).stream(duration_s, scene)` takes a fixed `Scene`
or a function of capture time. Each source draws its own clock and noise from
independent seeded streams. Replaying a subset preserves the other sources'
draws. Set rates, timing, dropout probability or noise via `dataclasses.replace`
on a `SensorSpec`. Use the same manifest for `SensorHealth`.

Capture time is $t_i=i/f+U(0,j)$ with default jitter bound $j=0.5$ ms.
The generator samples the half-open interval $[0,D)$ and drains pending
deliveries in order of `received_at = timestamp + latency_s`. A 10 ms trial
can therefore deliver its first GNSS reading after capture has stopped.
An earlier test incorrectly assumed there would always be a late receipt
after one second. The default clocks happen to deliver everything by then.

`SensorSample` carries capture and receipt times in simulation seconds, a
per-stream sequence number, frame, numeric vector, diagonal covariance and
optional image. Bad inputs, dropout and packet loss yield invalid events with
a reason, empty numeric fields and no image. Their timestamps record missed
opportunities. No replacement zero or previous valid value enters fusion.
Explicit `Scene.freeze` repeats a previous reading at fresh timestamps to test
detection. Distinguish the legacy `SensorModel.measure` interface, whose time
argument is receipt time and whose output subtracts configured delay.

[SensorHealth](../../aerox_core/sensors/health.py) detects 0.4 s of consecutive
identical IMU or range values. A sequence gap resets the window. The `sensor`
bit also covers missing or stale IMU and range. The `link` bit appears 0.5 s
after the last heartbeat. A stale or unsecured lid sets `lid`. A reading is
fresh for 1.5 nominal periods plus its delivery delay. The measured fields
are `battery_state`, `payload_mass`, `compartment_state` and `fault_flags`.
Missing or invalid electrical, thermal, load or contact evidence withholds
the group. Merge its flags with other fault sources when constructing a full
mission. The measurements grant no authorization to arm or unlock.

A clipped empty load-cell reading has a small positive mean. Arming adds
0.018 kg σ in quadrature, increasing σ to about 0.0187 kg. Check the load
while disarmed. Retain the separate deterministic pre-arm and latch checks.

## Worked camera example

[Camera functions](../../aerox_core/sensors/camera.py) render 64 × 48 RGB8
frames. `landing_observation` is the synchronous simulation convenience API.
Supply pad minus aircraft offsets, height above pad, simulation time and a
different deterministic seed each frame.

```python
from aerox_core.sensors.camera import landing_observation

obs = landing_observation(0.25, -0.125, 3.0, blocked=False,
                          visibility=1.0, timestamp=0.0, seed=42)
if obs.blocked or not obs.valid:
    print("Hold or abort")
else:
    print(obs.offset_m, obs.range_m, obs.covariance_m2)
```

A visible marker can coexist with an obstruction. Always test `blocked`
even if `valid` is true. A missing marker also precludes clearance. The
asynchronous path passes delivered pixels and range to `observe_pad`. It
requires ≤30 ms capture skew and an exact image-time `StampedTransform`
from `belly_optical` to `ENU` in the simulation clock. Missing, wrong-frame,
tilted or differently timed transforms leave the offset unavailable. A TF2
adapter must query at the image timestamp and propagate lookup failure.
`nadir_transform` constructs the level synthetic fixture at that instant.
This CPU path does not run ROS, TF2 middleware, Isaac Sim or Pegasus.

The green cross gives peak row and column support. Clipped or disconnected
peaks and solid rectangles are rejected. Red pixels indicate an obstruction.
For a north-up frame, a displacement of 4 pixels right and 2 down at measured
range $r=2$ m and focal length $f=32$ pixels gives

$$
(\Delta E,\Delta N)=(4r/f,-2r/f)=(0.25,-0.125)\ \mathrm{m}.
$$

A yaw rotation maps this optical displacement into ENU. The packed covariance
is $(P_{EE},P_{EN},P_{NN})$. For offset vector $d$, independent pixel rounding,
±0.25 pixel jitter and a shared range variance $\sigma_r^2$ give

$$
P_d \simeq (r/f)^2(1/12+0.25^2/3)I + (d/r)(d/r)^T\sigma_r^2 .
$$

Here $P_{EN}=(0.25/2)(-0.125/2)(0.02)^2=-3.125\times10^{-6}$ m².
Distortion and uncertain camera attitude are outside this approximation.
A near-pad regression exposed marker clipping at 5 cm. The cross now has a
narrower stroke and the detector rejects peaks at an image boundary.

## Evidence and limits

**SIMULATION RESULTS** for seed 42 gave 776 valid sensor samples and two
status stubs in the descent. All 40 camera–range pairs yielded offsets.
The separate trial gave 0.00199 kg empty and 0.30154 kg loaded means, ten
missed heartbeats, then cleared flags. Each of `camera.front`, `camera.belly`
and `camera.obstructed_belly` contains width, height, focal length and a
row-major RGB8 image. Recover the bytes in memory with
`zlib.decompress(base64.b64decode(frame["rgb8_zlib_base64"]))`.
The trace includes measured range, capture stamps, offset covariance and
reference height for scoring. See [Kalman filters](kalman_filters.md) for the
32-seed experiment and confidence intervals.

The scheduler uses heaps for the next capture and pending delivery, with
logarithmic work per insertion in the corresponding queue. Rendering and
detection each take $O(WH)$ time per frame. Streaming memory scales with
the in-flight measurements. The short evidence run stores the trace in
memory. Exact repeats can falsely indicate a freeze on noiseless or coarsely
quantized sensors. The ideal cross, red box, three rays and flat pad leave
arbitrary obstacle recognition, landing control and general 3D localization
outside this model. Useful follow-up experiments include calibrated lens
models, multi-view depth and comparison against timestamped simulator images.

## Questions and exercises

1. Why can the voltage dip immediately while the thermistor responds slowly?
2. Replace offsets with (0.25, 0.125) and predict the sign of the covariance.
3. Lose every link packet for 0.3 s, then 1 s. Compare missing event counts
   with the heartbeat timeout and explain which interval sets the fault.
4. Reduce visibility until the cross disappears. Verify that a missing
   transform or marker cannot produce a usable offset.
