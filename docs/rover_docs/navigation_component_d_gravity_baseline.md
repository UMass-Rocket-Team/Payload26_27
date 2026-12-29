# Component D — learning gravity at a stop

December 28, 2026. Offline follow-up to the
[rest evidence experiment](navigation_component_d_rest_evidence.md).
The [selector review](navigation_component_d_clock_delivery_handoff.md)
is still pending. No driving, runtime change or new qualification occurred.

**A stop gives the estimator two pieces of information.** The accelerometer
reading tells it what gravity and any constant sensor offset look like in
the current orientation. Independent wheel and scan evidence helps establish
that velocity is near zero. Updating the accelerometer reference can stop
new speed error from accumulating. It cannot remove speed error already
integrated into the estimate.

## What happened on the latest lane

Y ended early on a two-tick command rejection. The following measurements
are from the subsequent stop. The physical rover was stationary throughout
these rows. Speeds are 3D magnitudes in mm/s. The limit is 10.

| ROS time (s) | Before wheel update | Published | Wheel observation |
| --- | ---: | ---: | --- |
| 29.000 | 32.111 | 9.614 | Confirmed rest |
| 29.091 | 10.190 | 10.190 | None |
| 29.182 | 10.845 | 10.845 | None |
| 29.273 | 11.617 | 4.794 | Confirmed rest |

The first rest correction left a predicted acceleration of approximately
(−7.711, −0.689, 0.009) mm/s² in the IMU frame. We started from the actual
published velocity vector and compared two predictions over the next 91 ms.

- Subtracting the newly measured stationary acceleration vector predicted
  **9.614 mm/s**.
- Adding the filter's logged remaining acceleration over that same interval
  predicted **10.183 mm/s**. The recorded result was **10.190 mm/s**.

The estimate crossed the limit before the late-stop window began at 29.136 s.
Its first scored sample, 29.182 s, was the one above-limit sample in Y.
The next independent rest update reduced the speed again.

The same comparison was available on 96 first scan steps after a balance
update across K, J, M and Y. Physics classified 95 as stationary. On those
95, including the logged acceleration reduced mean absolute **prediction
error relative to the filter** from 1.545 to 0.216 mm/s. It missed one
above-limit reading instead of five. The remaining step included motion
and is retained in the output. This explains much of the filter's behavior.
It does not establish the separate contributions of tilt, gravity, bias
and the intervening scan correction. Pre-scan internal velocities were
unavailable. The logged residual is used only for the next scan step.

## Learning once versus learning at each stop

The comparison used the same six lane recordings, 15 disarmed recordings
and 274 late-stop samples as the prior experiment. It integrated signed
1 kHz accelerations using the preceding recorded heading, with zero initial
velocity, no velocity resets and no direct wheel velocity corrections.
The first reference was the last confirmed stationary interval ending
before or at validation start. The refreshed version replaced that
reference only for samples **after** a new qualifying interval ended.
This is an acquisition-time calculation. It does not model callback delay.

| Synthetic forward accelerometer offset | Late samples over 10 mm/s using initial reference | With updates at stops |
| --- | ---: | ---: |
| None | 0 / 274 | 0 / 274 |
| +0.001 m/s² present before calibration | 0 / 274 | 0 / 274 |
| +0.001 m/s² introduced one second into validation | 265 / 274 | 224 / 274 |

With no added offset, the two learned references differed in predicted
speed by less than 0.000001 mm/s across the lane samples. The original
published estimates exceeded the limit 87 times across the various
estimator builds. The previous fixed-level, heading-only calculation
also had zero late failures on the unmodified simulator inputs, and
274 with the constant offset. The learned reference can absorb an
offset already present during calibration. A change while moving left
five of six recordings with at least one above-limit sample even after
recalibration. The applied rest decisions were held fixed throughout
these sensitivity tests.

## What if the ground changes?

A separate synthetic test accelerated a sensor horizontally to 150 mm/s,
then braked to zero. A pitch rotation about the IMU changed the direction
of gravity in sensor coordinates. We supplied two known rest windows.
The sensor was stationary at 2 s, when the second calibration completed.
Values below are estimated speeds in mm/s.

| Case | At 2 s | At 3 s |
| --- | ---: | ---: |
| Constant 0.3° pitch, measured baseline | 0.000 | 0.000 |
| Pitch changes from level to 0.3°, initial baseline only | 59.040 | 110.351 |
| Same change, relearn at rest | 59.040 | 59.040 |
| Relearn and rotate using ideal pitch rate | 0.000 | 0.000 |
| Relearn and rotate using pitch rate with +0.0001 rad/s offset | 1.644 | 2.267 |

Pitch changed over 500 ms during cruise. The gyro variants rotated
measurements into the initial sensor frame before learning and integrating.
They use synthetic rate samples only. The saved ROS gyro observer has
gaps. The test does not establish real gyro accuracy or terrain performance.

**Recommendation.** Keep tilt and the independent rest checks. At the
next estimator investigation, compare the filter's predicted acceleration
with the measured stationary reference immediately before and after each
scan correction. Test whether a joint update of residual acceleration
and velocity can keep both small through the next scans and still follow
departure promptly. R/v5 already performs a joint update. This experiment
provides a way to evaluate what remains after it. No threshold relaxation,
forced-zero output or wider command eligibility is implied.

## Evidence and reproduction

The [offline analysis](../../Rover/tests/navigation/analyze_gravity_baseline.py)
verifies the prior script and all listed recording inputs. It requires a
logged applied rest update at the registration timestamp, valid geometry,
disjoint 270–450 ms intervals, at least 200 ms receipt dwell and complete,
finite 1 ms samples. The vector range times duration must fit the existing
1 mm/s uncertainty. The logged decision carries the original wheel, gyro,
freshness and scan vetoes. No missing samples were filled. All 21 recordings
had a usable starting reference. Physics supplies evaluation labels only.

The [saved results](../../Rover/artifacts/navigation/d-gravity-baseline-20261228/)
contain 653 references, 1,649 lane samples, 1,458 disarmed samples and
3,086 adjacent published pairs. See `summary.json` for per-run results,
`references.csv` for calibration times, `boundaries.csv` for the one-step
comparison and `lanes.csv` and `stationary.csv` for the speed traces. All
speed columns use m/s. The four tables and summary matched byte-for-byte
on a second replay. The 1,649 fixed-level controls reproduced the earlier
heading calculation within 10⁻¹² m/s. All 14 tests across both suites passed.

From the repository root with Python 3.11 or later, use a fresh output directory.

```bash
python3 -B Rover/tests/navigation/test_rest_evidence.py
python3 -B Rover/tests/navigation/test_gravity_baseline.py
python3 -B Rover/tests/navigation/analyze_gravity_baseline.py \
  Rover/artifacts/navigation/d-rest-evidence-20261227T0151Z-final \
  "$(mktemp -d)/gravity"
```
