# Component D — why the estimated speed rises after a stop

December 28, 2026. Offline investigation of the two R/v5 first-lane
recordings M and Y. Both original attempts failed both scorers. The
[selector review](navigation_component_d_clock_delivery_handoff.md)
is still open. No driving or production change occurred.

**The filter estimated a tilt while the simulated rover stayed level.**
During travel, corrections from matching LiDAR scans against the map
changed both the estimated orientation and the estimated gyro bias.
Between scans the filter subtracted that bias from a near-zero pitch
rate. This added more tilt. Gravity then contributed a small horizontal
acceleration to the estimate even at rest. The wheel and LiDAR stop
confirmation reduced the error, but Y had too little margin for the
next two scans.

## When the speed crossed the limit

We ran a separate copy of the full 24-state filter against saved inputs.
The new snapshots show the state immediately after IMU integration, after
the scan correction, and after any wheel correction. The first three speed
columns below are **replay results** with interpolated gyro gaps. The last
column comes directly from the original odometry. Units are mm/s.

| Run and time (s) | After IMU | After LiDAR | After rest correction | Recorded output |
| --- | ---: | ---: | ---: | ---: |
| Y 29.000 | 35.896 | 32.111 | 9.614 | 9.614 |
| Y 29.091 | **10.184** | 10.190 | — | 10.190 |
| Y 29.182 | 10.807 | 10.845 | — | 10.845 |
| Y 29.273 | 11.531 | 11.616 | 4.793 | 4.794 |
| M 21.819 | 8.815 | 7.962 | 2.300 | 2.300 |
| M 21.910 | 2.501 | 2.505 | — | 2.505 |
| M 22.000 | 2.733 | 2.749 | — | 2.749 |
| M 22.091 | 3.016 | 3.053 | 1.212 | 1.212 |

At Y 29.091 s the estimate had already exceeded 10 mm/s **before** the
LiDAR correction. Integration added 0.570 mm/s. The scan added 0.006 mm/s.
The first scored late sample was at 29.182 s. The next independent rest
observation arrived 91 ms later. M also gained speed between confirmations
but started from 2.300 mm/s. The physical rover was stationary at these
boundaries. Both recordings have complete gyro coverage throughout the
four rows shown for each stop.

## Where the acceleration came from

For a stationary, level IMU we evaluated the filter's world-frame
acceleration equation `R × ([0, 0, 9.8] − ba) + g`. R is its estimated
rotation, ba its accelerometer bias, and g its gravity vector. The fixed
reference isolates the effect of the estimated state. During travel this
quantity excludes commanded acceleration. It is a diagnostic only.

| Forward component in mm/s² | Y after scan at 29.000 s | Y after rest update | M after rest update at 21.819 s |
| --- | ---: | ---: | ---: |
| Tilt applied to the level reference | −47.294 | −25.335 | −12.466 |
| Estimated gravity x | +1.348 | +1.535 | +0.791 |
| Rotated bias subtraction | +13.079 | +16.089 | +8.401 |
| **Remaining acceleration** | **−32.867** | **−7.712** | **−3.274** |

The residual acts in the same direction as Y's remaining negative forward
velocity. The rover therefore looks as though it is moving backwards
faster. The [previous calculation](navigation_component_d_gravity_baseline.md)
used the logged IMU-frame residual. The small difference here comes from
using world axes and a level reference.

We summed each change in the forward projection of the level reference
from the last pre-travel rest update through the scan immediately before
the first post-travel rest update. No wheel updates intervened.

| Replay interval | Direct changes at scan corrections | Changes during IMU integration | Approximation from estimated pitch gyro bias alone |
| --- | ---: | ---: | ---: |
| M 12.273–21.819 s | −14.791 | −7.554 | −7.554 |
| Y 14.273–29.000 s | −31.234 | −16.051 | −16.044 |

All three columns are in mm/s². The last column independently estimates
the second using −9.8 times the time integral of the filter's pitch gyro
bias. This small-angle check ignores roll and yaw coupling. The estimated
bias changed at scan corrections and remained constant during propagation.
In Y it rose by 0.000290 rad/s across the interval. The largest absolute
input pitch rate was under 0.000000563 rad/s. Physical tilt stayed below
0.0000002° in both runs, measured separately from the simulator poses.

In R/v5, the scan update multiplies the scan residual by a gain obtained
from the covariance between the full state and the measured pose variables.
This lets a pose correction also change velocity and gyro bias. The
following prediction uses `gyro − bg` and the updated rotation. See
`src/Estimator.cpp` (`get_f_input`), `src/laserMapping.cpp` and
`include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp`
(`update_iterated_dyn_share_modified`) under the archived R/v5 source.

## Which LiDAR matches changed pitch

A second instrumented copy logged every accepted point, signed plane
residual and measurement derivative. Its state and covariance traces
matched the first build byte-for-byte in all six cases. For each point
we recovered its signed contribution to the pitch and pitch gyro-bias
corrections using the actual joint update. The table sums local pitch
increments in milliradians over the same travel intervals. Range bins
are descriptive only. The filter used the original weights.

| Distance from sensor | M pitch change | Y pitch change | Y gyro bias change (mrad/s) |
| --- | ---: | ---: | ---: |
| Under 2 m | −0.385 | −0.896 | +0.093 |
| 2 m to under 6 m | −2.012 | −3.270 | +0.394 |
| 6 m and beyond | +0.888 | +0.992 | −0.198 |
| Total | −1.509 | −3.174 | +0.290 |

In Y the 2–6 m group included 488 points above the sensor by over 5 cm
whose fitted normals were predominantly vertical. They contributed
−2.617 mrad and +0.290 mrad/s. In M the corresponding 360 points
contributed −1.510 mrad and +0.174 mrad/s. The far group in Y had
117.848 mrad of absolute contributions but a net +0.992 mrad. Large
opposing contributions canceled. All three gyro reconstructions agreed
on the signs of all three range groups in both recordings.

The R/v5 scan update has one iteration and uses
`P_after = P_before − K H P_before`. Consequently
`K = P_after Hᵀ / effective_noise` for this scalar measurement noise.
We multiplied each column of K by its own residual. The sums matched
each scan's change in local pitch and pitch bias to within 9 × 10⁻¹⁴ rad
and 2 × 10⁻¹⁹ rad/s respectively. This accounts for the applied update.
Removing points would change the gain and subsequent map. These sums
cannot predict the effect of deleting a group.

### Do the map points form a plane?

We also saved the five nearest map points behind every match. For the
elevated 2–6 m group with predominantly vertical normals, the median
long, short and thickness dimensions were **397, 96 and 1.3 mm** in Y
and **365, 92 and 3.0 mm** in M. These are principal RMS spreads about
the five points' mean. The median short-to-long ratio was 0.269 in Y
and 0.253 in M. These typical neighborhoods have appreciable width.
The evidence does not support treating the whole group as line fits.
Some other groups were much narrower. The elevated far group with
x-dominant normals had a median width ratio of 0.028 in Y.

**Remaining question.** A thin fitted plane can still join returns from
different physical surfaces or one scan ring. The evidence does not yet
establish why those residuals were systematically signed. A useful next
test would label the same matches by LiDAR ring and map insertion scan,
then compare their fitted normals with independent scene geometry offline.
The range split supplies no justification for changing a cutoff or weight.

## Coverage and limits of the replay

The recorded estimator executable was identical in M and Y. The harness
verified the archived 64-file R/v5 source manifest and compared the
recorded estimator source files. It used the same model and propagation
settings, map weights, rest observations, uncertainties and update code.
The optional wheel intake was replaced in the disposable copy with the
recorded decisions. This bypasses callback timing and cannot validate
freshness, availability, selector behavior or live performance. The
simulation physics data is used only after inference.

M supplied all 267 clouds through validation. Y supplied 340 of 343.
At 11.546, 11.637 and 11.728 s, before validation began, the observer
lacked raw files. The replay reused the 11.455 s scan at those times in
memory. The usable XYZ points matched the 11.819 s scan and the filter
journal recorded identical static geometry at every intervening boundary.
The original files were untouched. The original and replay logs both
warn about the missing per-point `time` field on the instantaneous scans.

The native acceleration stream was complete. The separate gyro observer
lacked 209 samples in M and 691 in Y from admission through the final
replayed scan plus 2 ms of lookahead. Three reconstructions tested the
sensitivity. Interpolation uses future readings and is strictly offline.

| Gyro gap handling | M maximum absolute speed error | Y maximum absolute speed error | Y late peak |
| --- | ---: | ---: | ---: |
| Hold previous rate | 0.000003 | 0.002516 | 10.845 |
| Zero during gaps | 0.000075 | 0.982102 | 10.736 |
| Linear interpolation | 0.000014 | 0.000905 | 10.845 |

Errors in mm/s compare all 265 M and 341 Y output speeds from startup
through validation end. All six comparisons reproduced the late counts,
0 of 50 above the limit in M and 1 of 44 in Y. Each replay repeated
byte-for-byte for the state traces. The internal states are reconstructions.
Neither run completed the lane. Both were stopped by the independent
two-tick selector rejection.

## Evidence and reproduction

The [analysis directory](../../Rover/artifacts/navigation/d-filter-trace-20261228/analysis/)
contains `stages.csv` and `summary.json` in SI units. Each sibling
`M/` and `Y/` directory holds its manifest, inputs, logs and full traces.
Each `trace.txt` row contains nanoseconds, stage, map weight, position,
world velocity, rotation, gyro bias, accelerometer bias, gravity and the
24 × 24 covariance. Matrices are row-major. The stage names are
`predict`, `scan` and `final`. Repeated traces are under `M-repeat/` and
`inputs/` for Y. The final analysis also matched on a second run.

From the repository root, use the local Jazzy development image and a
fresh directory. The [preparation script](../../Rover/tests/navigation/prepare_filter_trace.py)
inserts the [file reader and state trace](../../Rover/tests/navigation/offline_filter_trace.hpp)
only in the copy. The script and [analysis](../../Rover/tests/navigation/analyze_filter_trace.py)
use Python 3.11 or later. The example mounts only the new directory for
writing and the appropriate cloud directory for reading.

```bash
set -e
nav="$PWD/Rover/artifacts/navigation"
r="$nav/d-lane-repair-20261226T174457871537613Z"
out=$(mktemp -d "$nav/d-filter-trace-XXXXXXXX")
image=$(docker inspect --format '{{.Config.Image}}' thirsty_easley)
for lane in M Y; do
  python3 -B Rover/tests/navigation/prepare_filter_trace.py "$r/v5" \
    "$nav/d-rest-evidence-20261227T0151Z-final" "$out/$lane" "$lane"
done
diff -rq "$out/M/source" "$out/Y/source"
cp -a "$out/Y/source" "$out/source"
opts=(--rm --pull=never --network none --user "$(id -u):$(id -g)" --cap-drop ALL
      --security-opt=no-new-privileges --env HOME=/tmp -v "$out:/trace" -w /trace)
docker run "${opts[@]}" "$image" bash -ec '
  source /opt/ros/jazzy/setup.bash
  cmake -S source -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DROVER_SCAN_LATERAL=ON
  cmake --build build -j1'
for lane in M Y; do
  if [[ $lane == M ]]; then suffix=map-ci; else suffix=dispatch; fi
  docker run "${opts[@]}" -e LANE="$lane" \
    -v "$r-$suffix/first-lane/raw-clouds:/clouds:ro" "$image" bash -ec '
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
    for mode in hold zero interpolate; do
      cd "/trace/$LANE/$mode"
      test ! -e trace.txt
      timeout 90s /trace/build/pointlio_mapping --ros-args --params-file settings.yaml >replay.log 2>&1
    done'
done
python3 -B Rover/tests/navigation/analyze_filter_trace.py "$out" "$out/analysis"
for suite in filter_trace rest_evidence gravity_baseline rest_velocity; do
  python3 -B "Rover/tests/navigation/test_$suite.py"
done
```

To reproduce the [point attribution](../../Rover/artifacts/navigation/d-filter-trace-20261228/planes/),
run the following after the first analysis. The second build uses
the same inputs in a new directory. The [row recorder](../../Rover/tests/navigation/prepare_scan_trace.py)
wraps the original measurement function and the [analysis](../../Rover/tests/navigation/analyze_scan_trace.py)
checks state identity before using any contribution. The raw
`matches.txt` columns are stamp, noise, sensor XYZ, signed residual
and 12 measurement derivatives. The first three derivatives are the
normal. The fifth is the pitch derivative. Each `neighbors.txt` row
contains the stamp, zero-based match index and five XYZ triples. The
initial point-only build in `matches/` and the extended build in
`support/` produced identical match rows and filter state traces.
The groups use the largest
absolute normal component and sensor-relative heights below −5 cm,
within ±5 cm or above +5 cm.

```bash
python3 -B Rover/tests/navigation/prepare_scan_trace.py "$out" "$out/support"
opts=(--rm --pull=never --network none --user "$(id -u):$(id -g)" --cap-drop ALL
      --security-opt=no-new-privileges --env HOME=/tmp -v "$out/support:/trace" -w /trace)
```

Repeat only the build and the two-lane replay loop above with these
options, then run the point analysis.

```bash
python3 -B Rover/tests/navigation/analyze_scan_trace.py "$out" "$out/planes"
```

All 29 offline tests passed. This is diagnostic evidence only. No new
stationary qualification, selector change or driving attempt was made.
