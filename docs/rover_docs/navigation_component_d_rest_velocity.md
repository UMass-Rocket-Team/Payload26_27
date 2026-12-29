# Component D — correcting speed at a confirmed stop

December 28, 2026. Offline follow-up to the
[gravity baseline replay](navigation_component_d_gravity_baseline.md).

**The simulated rover can learn what its accelerometer reads at rest and
use a separate stop observation to reduce accumulated speed error.** In a
simplified replay this worked even with an injected accelerometer offset.
The result depended on receiving the stop observation in time. Applying
just the velocity correction to the actual estimator's incoming speed
left 50 above-limit readings. There is no demonstrated runtime fix.

## What the estimator actually saw

We compared two updates starting from the same recorded velocity at each
confirmed stop. One is the recorded filter update. The other applies a
velocity-only correction with uncertainty from a separate, simplified
replay. Each comparison starts over from the next actual incoming velocity.
These are individual updates across different estimator builds. The
limit is 10 mm/s for the magnitude of the 3D velocity.

| Run | Updates | Above after actual update | Above after velocity-only calculation |
| --- | ---: | ---: | ---: |
| L | 20 | 0 | 0 |
| V | 29 | 27 | 26 |
| K | 30 | 23 | 23 |
| J | 29 | 2 | 1 |
| M | 20 | 0 | 0 |
| Y | 19 | 0 | 0 |
| Total | 147 | 52 | 50 |

71 incoming speeds were above the limit. The separate calculation brought
three previously high results within the limit and introduced one new high
result in K. All 147 updates occurred at zero physical speed and rotation.
This includes one interval per lane that began before validation and ended
inside it. The [earlier analysis](navigation_component_d_rest_evidence.md)
counted only the 141 intervals entirely inside validation.

On **Y at 29.000 s**, the real filter reduced 32.111 mm/s to 9.614 mm/s.
The separate calculation would leave 1.148 mm/s because its velocity
uncertainty had grown for almost 15 seconds without a rest update. The
real filter also processes scan and travel observations during that time.
Its internal covariance cannot be recovered from the output speed.
The actual failure came **between** rest updates. The remaining acceleration
pushed estimated speed up to 10.845 mm/s at 29.182 s. This explains how Y
can have zero high results in the table and still fail its late-stop check.

## Integrating from the start of each recording

Here the simplified model starts stationary and keeps its own velocity.
Each confirmed stop refreshes the local accelerometer reference for future
samples. The velocity correction also reduces the drift accumulated so far.
The stress test adds +0.001 m/s² along sensor x one second into validation.
Rest decisions are held fixed except in the last row, which deliberately
removes both updates at the first confirmation following the longest
interval without one in each lane.

| Input and method | Late speeds above 10 mm/s out of 274 |
| --- | ---: |
| Original, reference refresh alone | 0 |
| Original, refresh and velocity correction | 0 |
| Added offset, reference refresh alone | 224 |
| Added offset, refresh and velocity correction | 0 |
| Added offset, omit one confirmation per lane | 1 |

With both corrections, peak late speed was 0.0091 mm/s on the original
inputs and 0.515 mm/s with the offset. Withholding Y's 29.000 s observation
left **14.569 mm/s at 29.182 s** with the offset. The next confirmation
arrived at 29.273 s. The real filter received both observations. This
omission demonstrates sensitivity to timing, not a diagnosis of missing
data in Y.

Across all 1,649 lane samples, both corrected variants detected all 1,164
physical speeds above 10 mm/s. The first upward crossing in each lane
matched the physics timestamp to the millisecond. The offset variant still
had **46 false high readings outside the late window**. The original inputs
had none. All 1,458 disarmed samples stayed within the limit. These are
acquisition-time speed comparisons. They do not measure callback delay,
command acceptance, stationarity dwell, or navigation success.

## Tilt and a second departure

The native recording contains acceleration only. The ROS observer lacked
2,047 gyro samples within the six validation intervals. For a separate
check, we started at each corrected estimate and propagated body rates
in 3D until the next rest update, 273 ms, the end of validation or the
first missing sample. We compared speeds before any next correction.
117 starting points yielded 290 comparisons. Only six samples had physical
speed above 10 mm/s. The largest difference from heading-only propagation
was below 0.000002 mm/s. This is limited evidence on flat ground.

A synthetic trial supplies complete rates. The sensor accelerates to
150 mm/s, pitches from level to 0.3° over 500 ms, brakes to rest at
1.7 s and accelerates again immediately after 3 s. We supply an initial
calibration at 0.3 s and independent stop confirmations at 2 and 3 s.
The offset case adds a +0.0001 rad/s pitch rate error from the start
and a +0.001 m/s² forward accelerometer offset at 1 s. All rows refresh
the reference. Speeds are in mm/s.

| Variant | Cruise | After 2 s update | After 3 s update | 200 ms into restart |
| --- | ---: | ---: | ---: | ---: |
| No tilt compensation or speed correction | 121.752 | 59.040 | 59.040 | 90.965 |
| Speed correction alone | 121.752 | 13.150 | 3.430 | 146.570 |
| Ideal gyro and speed correction | 150.000 | 0.000 | 0.000 | 150.000 |
| Both offsets, gyro only | 151.141 | 2.645 | 3.268 | 153.315 |
| Both offsets, gyro and speed correction | 151.141 | 0.589 | 0.316 | 150.363 |

With the ideal gyro the first millisecond of restart added 0.750 mm/s.
Speed crossed 10 mm/s after 14 ms, as expected. With both offsets it
crossed at 13 ms. Neither variant reused a past decision to hold speed at
zero. The synthetic trial rotates about the IMU and omits terrain contact,
slip and sensor mounting effects.

## Assumptions and next decision

The recorded replay uses signed 1 kHz accelerations and the preceding
published heading. It inherits the [reference checks](navigation_component_d_gravity_baseline.md)
and requires a recorded applied rest decision with valid wheel and scan
evidence. Physical motion is used only for evaluation. The synthetic trial
rotates the samples into the initial frame before computing references.

The simplified model assumes equal independent velocity variances on
all axes. It starts with the initial rest variance, adds 0.1 × (0.001 s)²
per sample and uses the recorded observation variance R at each fresh
confirmation. The synthetic R is (0.001 m/s)². With A = P / 0.98 and
B = R / 0.02, the correction subtracts a fraction A / (A + B) of the
current velocity. The 0.25 m/s innovation and 0.15 m/s correction vetoes
apply. No recorded update hit either veto. The model omits the full
24-state correlations, joint acceleration residual and scan corrections.
R/v5 already updates velocity and acceleration together.

**Next estimator investigation.** Capture the full filter's velocity,
predicted acceleration, attitude, gravity, biases and relevant covariance
blocks immediately before and after scan and rest corrections. Use an
isolated replay with complete gyro data to separate propagation from scan
effects before changing any weight. This would require new instrumentation
and data. The separate [selector decision](navigation_component_d_clock_delivery_handoff.md)
remains open. No runtime code, profiles, limits, scores or driving
permissions changed. Both original lane scores remain failed.

## Reproduction

The [analysis](../../Rover/tests/navigation/analyze_rest_velocity.py)
checks the earlier input hashes, propagation settings and uncorrected
controls. It saves separate gyro and parameter hashes. The
[results](../../Rover/artifacts/navigation/d-rest-velocity-20261228/)
include per-run metrics and synthetic vectors in `summary.json`, continuous
predictions sampled at odometry times in `lanes.csv` and `stationary.csv`,
corrections in `lane_updates.csv` and `stationary_updates.csv`, and
uninterrupted comparisons in `gyro_segments.csv`. Files use SI speeds and
nanosecond stamps. Two runs produced byte-identical files. All 21 tests
across the three offline suites passed.

From the repository root, use Python 3.11 or later and a fresh output path.

```bash
python3 -B Rover/tests/navigation/test_rest_evidence.py
python3 -B Rover/tests/navigation/test_gravity_baseline.py
python3 -B Rover/tests/navigation/test_rest_velocity.py
python3 -B Rover/tests/navigation/analyze_rest_velocity.py \
  Rover/artifacts/navigation/d-rest-evidence-20261227T0151Z-final \
  Rover/artifacts/navigation/d-gravity-baseline-20261228 \
  "$(mktemp -d)/velocity"
```
