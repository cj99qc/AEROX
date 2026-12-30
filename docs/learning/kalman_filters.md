# Kalman filters for height and climb rate

A rangefinder sees the pad precisely but can miss a reflective surface. GNSS
continues to give height and climb rate away from the pad. A barometer drifts
with temperature, and integrating even a small accelerometer bias produces
growing position error. We want an estimate with an uncertainty that changes
as evidence arrives. The model is deliberately small enough to check by hand.

## A scalar update

[The filter code](../../aerox_core/sensors/fusion.py) starts with independent
Gaussian channels. `Estimate.covariance` holds the diagonal variances, in
squared measurement units. A random walk with variance growth $q$ over
$\Delta t$ leaves the mean unchanged and gives $P^-=P+q\Delta t$.
For a measurement $y$ with independent variance $R$, the gain and update are

$$
K=\frac{P^-}{P^-+R},\qquad x^+=x^-+K(y-x^-),\qquad P^+=K R .
$$

**Worked example.** A prior height of 2.00 m has variance 0.03 m². Predict
for 1 s with $q=0.01$ m²/s. Then $P^-=0.04$ m². A measurement of 2.10 m
with standard deviation 0.10 m gives $R=0.01$ m², so $K=0.8$.
The fused estimate is 2.08 m with variance 0.008 m².

```python
from aerox_core.sensors.fusion import Estimate, predict_random_walk, fuse_diagonal

prior = predict_random_walk(Estimate((2.0,), (0.03,), 1.0), 0.01, 2.0)
result = fuse_diagonal(prior, (2.1,), (0.01,), 2.0)
print(result.mean, result.covariance)
```

This costs $O(n)$ for $n$ independent channels. Height and climb are coupled
by motion, so the descent uses a full two-dimensional covariance.

## Predict between captures

**DESIGN ASSUMPTION** — The vehicle stays level and local ENU up is positive.
The vertical accelerometer measures specific force, so subtract 9.80665 m/s²
to obtain acceleration $a$. A missing or old IMU reading eventually removes
that input. `VerticalState.predict` advances $x=[z,v]^T$ by the actual capture
interval $d$, assuming constant acceleration over that interval.

$$
F=\begin{bmatrix}1&d\\0&1\end{bmatrix},\quad
x^-=Fx+\begin{bmatrix}d^2/2\\d\end{bmatrix}a,\quad
P^-=FPF^T+q\begin{bmatrix}d^3/3&d^2/2\\d^2/2&d\end{bmatrix}.
$$

The last term integrates continuous white acceleration uncertainty. The
default spectral density $q=0.04$ m²/s³ is a tuning assumption. It covers
unresolved dynamics and IMU errors approximately. Increasing it makes recent
observations more influential. At startup the mean is zero, with
$P_{zz}=100$ m², $P_{vv}=4$ m²/s² and $P_{zv}=0$. The scorer has the
reference trajectory. The estimator starts without it.

## Correct using a measurement

For each independent scalar observation, compute the predicted value $h(x^-)$,
its Jacobian $H$, residual $e=y-h(x^-)$ and innovation variance $S$.

$$
S=HP^-H^T+R,\qquad K=P^-H^T/S,\qquad x^+=x^-+Ke .
$$

`VerticalState.correct` uses the Joseph covariance update to retain symmetry
and reduce loss of precision when observations are very accurate.

$$
A=I-KH,\qquad P^+=AP^-A^T+KRK^T .
$$

| Input | Observation $h$ | Jacobian $H$ | Role |
|---|---|---|---|
| GNSS up | $z$ | $[1,0]$ | Absolute height |
| GNSS vertical speed | $v$ | $[0,1]$ | Climb rate |
| Downward range | $z-z_\mathrm{pad}$ | $[1,0]$ | Height above a known level surface |
| Barometric pressure | $p_0\exp(-z/L)$ | $[-p(z)/L,0]$ | Nonlinear height constraint |

GNSS and range use linear Kalman corrections. Pressure uses an extended
Kalman filter (EKF) correction. The derivative is recomputed at the predicted
height for each reading. With $p_0=101325$ Pa and $L=8434$ m, the slope near
zero altitude is roughly −12.01 Pa/m. An observed pressure 6 Pa lower than
predicted suggests about +0.50 m of height error. The gain accounts for the
prior and sensor variances before changing the state.

**Worked coupled update.** Start at $z=2$ m, $v=1$ m/s, with packed covariance
$(P_{zz},P_{zv},P_{vv})=(1,0,2)$. Use $a=0.4$ m/s², $d=1$ s and $q=0.6$.
The predicted state is $(3.2,1.4)$ with covariance $(3.2,2.3,2.6)$.
A height observation of 3.4 m with variance 0.8 m² gives $S=4$,
$K=(0.8,0.575)^T$ and residual 0.2 m. The result is 3.36 m and
1.515 m/s. The cross covariance lets a height measurement change climb rate.
The focused tests reproduce both examples.

## Put time in order

[The stream](../../aerox_core/sensors/streams.py) emits deliveries in receipt
order. A GNSS fix delayed by 60 ms can arrive after many IMU readings.
`buffered_samples` holds data until capture time plus 70 ms by default.
A later arrival keeps its true receipt time. Each update receives the release
time as `now` and computes age from capture time. A shorter lag reduces delay
and can cause out-of-order rejection. Querying a future state to repair a
missing measurement would invalidate an online experiment.

```python
from aerox_core.sensors.fusion import VerticalEstimator, buffered_samples
from aerox_core.sensors.models import SensorSample
from aerox_core.sensors.streams import SensorSuite

estimator = VerticalEstimator()
samples = (s for s in SensorSuite(seed=42).stream(1.0)
           if isinstance(s, SensorSample) and s.sensor_id in estimator.sources)
for sample, now in buffered_samples(samples):
    accepted = estimator.update(sample, now)
    if not accepted:
        print("Rejected", sample.sensor_id, sample.timestamp)
print(estimator.state)
```

`VerticalEstimator.update` rejects unknown frames, invalid numbers, unusable
observation variances, duplicates, backward captures, future data and samples
older than 0.15 s by default. Rejection leaves state and sequence history
unchanged. The two-state update costs constant work and memory per input.
The delivery buffer needs $O(B)$ memory and $O(\log B)$ work per queued event
with $B$ readings in the lag window.

## Repeated validation

Run from the repository root with Python 3.10. The commands in
[sensor fusion](sensor_fusion.md) run the focused tests, including a one-second
surface dropout during an accelerating descent. The regression checks require
40 rejected missing ranges and a final height error below 0.05 m for that
seed. The following separate sweep holds the descent fixed while varying
measurement noise and timing.

```sh
python3 -B - <<'PY'
from math import sqrt
from statistics import mean, stdev
import json
from aerox_core.sensors.suite import sensor_report

runs = [sensor_report(i) for i in range(32)]
for r in runs:
    assert json.loads(json.dumps(r, allow_nan=False)) == r
    assert all(s["valid_rate_hz"] == s["rate_hz"] for s in r["manifest"])
    assert r["camera"]["marker_detections"] == 40
    assert r["camera"]["obstruction_detected"]
    assert not r["health_trial"]["flags_after_recovery"]
    assert r["fusion"]["evaluation_samples"] == 80
print("SIMULATION RESULTS", len(runs), "seeds")
traces = [r["camera"]["range_trace"] for r in runs]
height = [r["fusion"]["height_rmse_m"] for r in runs]
ranges = [sqrt(mean((s["range_m"] - s["reference_height_m"])**2 for s in t)) for t in traces]
offsets = [sqrt(mean((s["offset_m"][0] - 0.25)**2 + (s["offset_m"][1] + 0.125)**2
                     for s in t)) for t in traces]
for name, values in (("height", height), ("paired range", ranges), ("offset", offsets)):
    print(name, mean(values), "+/-", 2.04 * stdev(values) / sqrt(len(values)), "m")
for sensor in ("imu", "rangefinder", "link"):
    print(sensor, max(r["health_trial"]["detection_delay_s"][sensor] for r in runs), "s")
PY
```

**SIMULATION RESULTS** for seeds 0–31, Python 3.10.12. The table reports the
mean of 32 per-run root mean squared errors and approximate 95% intervals for
that mean. The half-width is $2.04\,s/\sqrt{32}$ with sample standard
deviation $s$ across seeds. Using whole runs avoids treating highly correlated
frames as independent experiments.

| Quantity | Evaluation points per run | Mean RMSE | Approximate 95% interval |
|---|---:|---:|---:|
| Filtered height at range captures | 80 | 8.71 mm | 8.22–9.19 mm |
| Raw range paired with camera frames | 40 | 19.43 mm | 18.58–20.29 mm |
| Horizontal pad offset, Euclidean error | 40 | 29.34 mm | 28.88–29.80 mm |

All 32 runs produced the scheduled valid rates, detected the marker on all
40 clear frames, detected the synthetic red box and cleared the injected
health flags after recovery. Maximum simulated detection delays from
injection were 0.4025 s for the IMU, 0.4105 s for the rangefinder and
0.4025 s for the link. The link watchdog ages from the last successful
heartbeat, which precedes the injection. These intervals cover random
variation on one simple trajectory. The two height rows use different
sampling grids. A controlled filter comparison would score both estimates
at the same times on held-out trajectories.

## Limits and exercises

The vertical model assumes a known pad elevation, independent measurement
noise, a local pressure reference and a level body. It does not estimate
attitude, horizontal position or bias states. Finite but misleading returns
can still move the estimate. Sensor health must remain visible to a
supervisor. The estimator does not authorize landing. An error-state inertial
filter could estimate bias and attitude, and innovation gating could reject
implausible fixes. First compare those additions against the current small
baseline and a simpler complementary filter.

1. Why would using 0.10 as the variance in the scalar example change the gain?
2. Set the buffer lag to 0.005 s and count rejected GNSS updates. Explain the
   change in terms of capture time and arrival time.
3. Change the configured pad elevation by 0.5 m. Does increasing range
   precision improve the absolute height estimate when this reference is wrong?
4. Withhold range for one second and plot $P_{zz}$ at each accepted update.
   Compare how long the uncertainty takes to recover at two values of $q$.
