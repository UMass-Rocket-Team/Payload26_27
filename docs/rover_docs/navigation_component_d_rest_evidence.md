# Can we tell when the rover has stopped without estimating tilt?

December 26, 2026, Eastern time. Offline experiment using the
[lane repair recordings](navigation_component_d_lane_repair_report.md).
The existing lane failures stand. No ROS nodes, simulation, driving,
changes to estimator output or changes to selector policy were involved.

**The sensors often identified rest correctly. The estimated speed could
still rise afterward.** On the latest lane, Y, the rover was stationary
when an accepted rest correction brought the estimate to 9.614 mm/s.
Two scans later it reached 10.845 mm/s, crossing the 10 mm/s limit.
That is separate from the earlier two-tick command rejection that ended
the drive.

## Can acceleration magnitude tell us we stopped?

No. In all 335 intervals with actual speed continuously above 140 mm/s,
the measured acceleration magnitude stayed close to 9.8 m/s². It also
stayed close in all 143 stationary lane intervals. Constant velocity and
rest look the same to an accelerometer. Even the sign of a horizontal
acceleration is lost when taking the magnitude.

| Lane intervals | Count | Magnitude quiet | Identical scan XYZ | Existing rest update applied | Rest update and magnitude quiet |
| --- | ---: | ---: | ---: | ---: | ---: |
| Physically stationary | 143 | 143 | 143 | 141 | 141 |
| Slow or transitional | 7 | 1 | 0 | 0 | 0 |
| Exceeded a stop limit | 395 | 335 | 0 | 0 | 0 |

The magnitude test rejected all 28 intervals with a net speed decrease
above 10 mm/s. It added no discrimination to the logged rest decisions.
The two stationary intervals without a rest update were near the stop
transition. In J a wheel reading 20 ms before the interval still exceeded
the rest threshold. In M the bracketing wheel reading was 15.018 mm/s.
The existing checks retained forward evidence or rejected the interval.
In **52 of 141** confirmed stationary lane intervals the published speed
was still above 10 mm/s at the update stamp. The 15 disarmed aided runs
supplied a further 470 stationary intervals. All 470 qualified, and none
had an above-limit speed at the update stamp.

**Raw scans and scan matching answer different questions.** The ordered
XYZ values changed in every moving lane interval. Nevertheless the
independent registration speed plus three times its reported uncertainty
fell below 2 mm/s in 93 moving intervals. In Y from 14.819 to 15.091 s
the physical speed was 150 mm/s. The scan fit reported about 0.000715
mm/s. The wheel check vetoed the update. This comparison concerns the
wheel-aid registration only. Exact repeats in a noise-free scene are
useful evidence here. They cannot be assumed for hardware, and a frozen
sensor can also repeat data.

## Can we subtract a fixed gravity vector?

We integrated the three signed acceleration components from zero velocity
at the validation start. The first variant subtracts (0, 0, 9.8) in the
body axes and treats those axes as fixed. The second also rotates the
horizontal accelerations by the preceding stamped odometry heading. It
ignores pitch and roll. A third variant adds a synthetic constant forward
accelerometer error of 0.001 m/s² to the heading variant. There are no
velocity resets or wheel corrections in these three calculations.

Peak 3D speed in the original late-stop windows, in mm/s. The limit is 10.

| Lane | Published | Fixed axes | Heading only | Heading with bias |
| --- | ---: | ---: | ---: | ---: |
| L | 2.642 | 276.112 | 1.334 | 28.534 |
| V | 22.271 | 2.685 | 0.076 | 24.819 |
| K | 20.513 | 4.643 | 0.199 | 26.774 |
| J | 8.492 | 3.710 | 0.278 | 27.061 |
| M | 2.749 | 0.007 | 0.007 | 14.654 |
| Y | 10.845 | 0.236 | 0.038 | 19.477 |

The original L lane curved away. Ignoring heading there produced a large
error. Including heading reduced mean absolute speed error relative to
the recorded estimator on all six flat simulated runs. At L's 27.728 s
sample, actual speed was 5.000 mm/s, reported speed 14.106 mm/s and the
heading-only prediction 5.000 mm/s. The reconstructed planar Nav2
predicate reproduced all 347 saved checker decisions. Substituting the
heading-only planar speed while keeping the poses and yaw rates changed
the near-goal result from 0/41 to 10/41 successes. All ten had actual
speed below 10 mm/s. These are offline sensitivities. A different input
could change the controller trajectory and tracker dwell.

**Why we should keep tilt information.** A stationary sensor on a 0.3°
incline still measures a magnitude of 9.8 m/s². Subtracting a level
baseline leaves enough horizontal acceleration to generate 10.26 mm/s
of false speed in 200 ms. The synthetic bias alone put all 274 late
samples above the limit. Both effects are covered by the offline tests.
These data provide no evidence for removing tilt on uneven terrain.

## A narrower use for a measured baseline

At each applied rest update we took the mean accelerometer **vector**
over the preceding independently qualified interval. Starting with the
actual published velocity, we subtracted that vector from subsequent
IMU samples for less than 270 ms. The prediction assumes fixed body
axes over this short interval and omits intervening map corrections.
We evaluated future physical motion only when scoring the predictions.

For 167 subsequent lane samples where the rover remained stationary
and the starting speed estimate was within the limit, 14 published speeds
crossed the limit. The short predictions stayed within it for all 167.
In Y at 29.182 s the short prediction was 9.614 mm/s. It preserved the
starting error. This calculation does not repair a bad initial velocity
or distinguish all effects of removing the map correction.

The most useful next estimator test is a comparison of predicted speed,
scan correction and rest correction at each scan boundary, with a local
gravity baseline as a separate reference. Include slopes, departure
from rest, wheel slip and stale scans. Keep the angular and position
estimates, all motion vetoes and the original stop checks. No implementation
or driving approval follows from this experiment.

## Reproduction and scope

The [analysis](../../Rover/tests/navigation/analyze_rest_evidence.py) uses
Python 3.11 or later with only the standard library. From the repository root,
use a new output directory for each reproduction.

```bash
python3 -B Rover/tests/navigation/test_rest_evidence.py -v
nav=Rover/artifacts/navigation
python3 -B Rover/tests/navigation/analyze_rest_evidence.py \
  "$nav/d-lane-repair-20261226T174457871537613Z" \
  "$nav/d-selector-first-lane-20261226T165144049214056Z" \
  "$(mktemp -d)/analysis"
```

The [saved analysis](../../Rover/artifacts/navigation/d-rest-evidence-20261227T0151Z-final/)
contains the source and input hashes in `summary.json`, all 1,015
intervals in `windows.csv`, 1,649 lane odometry comparisons in
`speeds.csv`, 1,200 short predictions in `short_predictions.csv` and
the 41 pose matches in `approach.csv`. Seven offline tests passed.
All four tables matched byte-for-byte on repeat analysis.

- The dataset includes L and 31 archived attempts. Nine aid-off controls
  have no scan-pair journal and two failed before validation. All other
  runs contributed every complete disjoint registration interval inside
  validation, including rejected fits. The estimator versions differ.
  The counts describe these recordings, not independent reliability trials.
- Physical speed and angular rate come from 1 ms differences of simulated
  positions and orientations. Stationary means at most 0.1 mm/s and
  0.003 rad/s throughout. Moving means above 10 mm/s or 0.03 rad/s at
  any sample. The intermediate group keeps slow motion separate.
- The offline magnitude test requires the peak absolute deviation from
  9.8 m/s² times the measured interval duration to fit within 1 mm/s.
  This uses the existing rest uncertainty as a diagnostic scale. Raw XYZ
  comparisons verify the recorded hashes, use the existing 0.5–15 m
  interval and ignore non-geometric fields and CDR padding.
- The complete native 1 kHz acceleration stream avoids gaps in the
  observer's ROS copy. Acquisition-time alignment does not simulate
  callback delivery, controller sampling, actuator response or authority.
  Ground truth never enters a prediction. No original scorer was changed.
