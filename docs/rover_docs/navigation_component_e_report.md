# Navigation E · Local planning and rejoin review

December 29, 2026. **The no-motion planning gate passed.** D remains
partial. The disconnected action tests below extend the planning checks
to one detour and a new obstacle on its first leg.

## Implementation

The [internal planner](../../Rover/src/rover_map_bridge/include/rover_map_bridge/local_planner.hpp)
takes one active segment ID, its bound odom path, frozen segment progress,
the latest pose and velocity, a stopped-dwell confirmation and an immutable
[E0 snapshot](navigation_component_e0_report.md). It requires a caller
check for the current generation, sensor and TF validity, and receipt age.
The caller owns the route, dwell evidence and action sequencing.

The [implementation](../../Rover/src/rover_map_bridge/cpp/local_planner.cpp)
uses the installed Jazzy SmacPlanner2D plugin. Its private fixed-size
working grid has no perception layers or running update loop. A search
copies the snapshot costs and restricts the grid to the active segment
and one side. The controller's grid and the nominal path stay intact.
There is no planner server, global map or new motion publisher.

1. A clear 0.5 m lookahead returns clear. A blocked corridor requires
   a stopped acknowledgement before planning. The stopped thresholds
   are 0.01 m/s and 0.03 rad/s. The caller supplies the 200 ms dwell
   confirmation.
2. Search strictly ahead in 0.25 m increments up to 2 m or the active
   endpoint, with a 1 m lateral limit. A rejoin must have a clear
   continuation up to the next 0.5 m or the segment end.
3. Search both sides at the earliest feasible rejoin. Use the shortest
   cost-weighted path, with clearance breaking ties. The score is path
   length plus twice the distance-weighted graded cost normalized by
   252. Costs 253–255 are hard blocks. The E0 policy still initializes
   unmarked cells free.
4. Disable smoothing, downsampling and goal tolerance in Smac. Check
   the actual endpoints, substitute the exact requested start and
   rejoin and validate the resulting segments. Validate every straight
   shortcut continuously against the disk through the farthest padded
   vertex plus half a cell diagonal. Each leg has a forward tangent
   heading, with a stop and explicit alignment needed at corners.
5. Preserve the committed legs on valid map updates. Recheck remaining
   legs and the continuation, including the rover's current position.
   Only a blocked or invalid path needs a new search. Rejoin requires
   the same segment and epoch, current evidence, 50 mm and 5° agreement,
   stopped feedback and a clear continuation. The proposed skipped
   interval is recorded separately from nominal coverage.

The search makes at most 16 plugin calls per request. Each call has a
30,000 iteration limit, a 150 ms planning budget and cancellation checks
every 100 iterations. The wrapper checks its 2 s wall budget, current
snapshot and pose age before returning a plan. These are software
limits with cooperative cancellation.

## Evidence

The final combined regression reported **148 tests, zero errors,
failures or skips**. All seven wheel-demo score hashes matched the
saved checkpoint. The Jazzy container was returned to stopped.

The [11 planner tests](../../Rover/tests/navigation/e/test_detour.cpp)
include a live Jazzy SnapshotLayer with a synthetic map. They verified
the same applied generation and exact grid bytes before and after
planning, and rejected the plan after layer deactivation. Other tests
used deterministic 600 × 600 grids with 2 cm cells and a synthetic
padded rectangle. They covered an unobstructed lane, stop gating,
mirrored barriers, graded costs, a blocked pivot, blocked endpoint,
connector, return lane, rolling origin, clustered obstacles, a
wall, a narrow gap, unknown cells, stale or truncated maps, cancellation
and a changed obstacle on a committed detour.

| Fixture | Result | Bypassed interval | Path length | Peak lateral offset | Calculated clearance |
| --- | --- | ---: | ---: | ---: | ---: |
| Center obstacle | Right, 2 legs | 0.75 m | 0.832 m | 0.18 m | 11.3 mm |
| Left blocked | Right, 3 legs | 0.75 m | 0.898 m | 0.24 m | 16.6 mm |
| Right blocked | Left, 4 legs | 0.75 m | 0.885 m | 0.22 m | 11.4 mm |
| Cluster | Right, 3 legs | 1.25 m | 1.336 m | 0.18 m | 11.3 mm |

The first mirrored test failed. The left path crossed the conservative
footprint margin by 4.86 mm at one segment. The search now reserves
one extra cell for grid discretization, and shortcuts must retain
at least half a cell of calculated clearance. Both sides then passed.
The maximum measured planning time in the final logged fixture calls
was 10.63 ms on the blocked wall. These are single-run planning
measurements. The clearances refer to the synthetic grid and footprint.

## Disconnected action sequence

The [action fixture](../../Rover/tests/navigation/e/test_detour_actions.py)
uses the existing reference session and first bound lawnmower segment,
the live perception pipeline, the E0 snapshot and matched controller
mirror, and a [test-only binding](../../Rover/tests/navigation/e/detour_fixture.cpp)
to the C++ planner. The fixture generates odometry and TF from a
kinematic model using only accepted sink candidates. It discards ordinary
Nav2 velocity outputs. No gateway or drivetrain receives a command.

The fixture uses two synthetic LiDAR returns at 0.38 m forward and
0.02 and 0.03 m left. It preserves the original segment and the planned
corner positions. After each verified stop it recomputes the outgoing
straight leg from the current pose, rechecks the remaining swept path
and aligns to the new tangent. The final pivot restores the nominal
heading. Each transition requires terminal acknowledgement and a fresh
stopped dwell spanning at least 200 ms on both clocks. A blocked
generation revokes the candidate, cancels any outstanding goal and
prevents a subsequent leg or rejoin.

The first attempts exposed several distinct issues. The fixture initially
sampled feedback only during accepted commands and exceeded the 300 ms
evidence gap. It now processes matched odometry and TF continuously.
The original path then stalled at the second leg because the first leg
could stop up to 50 mm short of its corner. Shortening the sink's arc
projection alone did not resolve the rejection. The new planner request
reserves an additional 50 mm for tracking tolerance. The stock 0.5 m
sink check was restored for the final trial.

The 10 Hz controller mirror caused repeated generation mismatches and
two second-pivot timeouts. This fixture runs the mirror at the 20 Hz
controller rate and keeps perception at 10 Hz. The middle leg then
reached the endpoint with a 9.4° heading error. Recomputing the tangent
from the stopped pose corrected the corner handoff. The original action
deadlines, stopped thresholds and 50 mm and 5° tolerances apply.

The resulting path was 0.997 m with a planned 0.75 m bypass and 66.8 mm
of calculated clearance from the inflated grid. The first successful
trial with the original sink check completed four pivots and three
translations. The obstacle-injection trial terminated during the first
translation. The 50 mm reserve and the faster mirror are fixture
settings. The planner's default extra reserve is zero.

The final combined regression passed **151 tests with zero errors,
failures or skips**. The rejoin fixture reached (0.71697, −0.03070) m
for a target of (0.75, 0) m. Position error was 45.1 mm and heading
error was 0.0013°. All seven actions succeeded with stopped dwells.
The minimum gap from the padded disk to the two synthetic returns
was 131.6 mm. This measures the kinematic trajectory against point
returns. The 66.8 mm planning figure uses inflated grid cells.

In the blocked trial the first invalidated generation was 81, observed
123.5 ms after injection. The first leg was cancelled and the fixture
verified 200 ms stopped in simulated time and 276 ms on the wall clock.
No subsequent candidate was accepted or applied. The latency measures
the fixture's detection of the blocked path, without a drivetrain.

The first two combined runs exposed snapshot timing races. FollowPath
now discards a twist if the generation changes during pursuit, returning
zero until another grid is applied. Spin holds zero for a bounded
startup or clock-delivery delay, and when a newer valid snapshot
supersedes a check. It still rejects blocked pivots and invalid evidence.
The first two failed regressions and the final passing run are preserved
in the action build directory. See `regression3-actions/` for the final
pose, timing, command and map records.

The records are in `Rover/artifacts/navigation/e-actions-20261229/`.
See `run1` through `run6` for failed attempts, `run7` for the first
completed sequence, `run8` for the restored sink check and `blocked1`
for the initial interruption. The test also writes the plan, action
results and dwell measurements, sink events and sampled poses.

## Boundary and reproduction

The tests do not establish physical tracking, clearance, braking,
route coverage or autonomous recovery. The fixture sequences the
detour through rejoin. The next review decision is whether to integrate
this sequence into the navigation executive with a verified authority
lease and fault handling. The wheel-only demo remains isolated and
all seven saved score hashes matched.

The first combined regression encountered an E0 Spin rejection on its
initial cycle. A free grid was visible to the test sink, but the fixture
had only waited for the controller mirror. The [action fixture](../../Rover/tests/navigation/e0/test_actions.py)
now waits for all three snapshot subscribers and a newer matching
generation before sending a goal. Both isolated action cases passed
after that change. The second regression missed a one-shot obstacle
at startup in the perception fixture. The [costmap test](../../Rover/tests/perception/test_costmap_ros.py)
now verifies the internal marking endpoints and waits for a valid
snapshot before sending the obstacle. The earlier failures are in
`regression1-evidence/` and `regression2-evidence/`.

Logs and the installed overlay are in
`Rover/artifacts/navigation/e-detour-20261229/`. The first failure,
diagnostic traces, corrected tests and combined regression are recorded
in `test1.log` through `test7.log`, `ready1.log` and the three regression logs.

From the Jazzy container's Rover directory with the existing workspace
install available, run this in a fresh output directory.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=$(mktemp -d artifacts/navigation/e-detour-XXXXXXXX)
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_perception \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$out/install/local_setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=217
colcon --log-base "$out/log-test" test --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_perception \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base "$out/build" --verbose
```
