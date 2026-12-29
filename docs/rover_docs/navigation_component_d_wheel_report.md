# Navigation D — wheel-only Gazebo demo

[Scope](navigation_component_d_wheel_demo.md) · [Sensor-integrated results](navigation_component_d_feedback_report.md)

**Functional pass, accuracy miss.** One complete obstacle-free route passed
after fresh qualification and two successful lane runs. The physical
rover finished 1.204 m from the target. Full-route repeatability remains
unmeasured. Production settings are unchanged and the original
sensor-integrated Component D gate remains open.

## Results on December 29, 2026

The batch is `Rover/artifacts/navigation/wheel-demo-20261229T0930Z/`.
All stage names below have suffix `-13e460afbe59`. The source snapshot
is `sources-13e460afbe59/` with the 104-input manifest. The build passed
all three controller tests. The regression run passed 341 tests with three
protobuf deprecation warnings. These cover reference, route, tracking,
authority, clock confirmation, shutdown and wheel feedback rejection.

The matched count covers every wheel stamp in the scored window through
the end of observation. Gap is the longest interval from the previous
odometry receipt to the next usable match, in wall milliseconds. The
limit is 300 ms. The real-time factor is simulated time divided by wall time.

| Stage | Matched | Gap (ms) | Real-time factor | Physical result | Accuracy |
| --- | ---: | ---: | ---: | --- | --- |
| ready | 204 | 32.83 | 0.650 | 4,077 stationary samples | — |
| ready2 | 204 | 33.86 | 0.650 | 4,078 stationary samples | — |
| lane1 | 1,142 | 47.41 | 0.650 | 2.35434 m | Pass |
| lane2 | 1,142 | 35.49 | 0.650 | 2.35405 m | Pass |
| left | 504 | 35.80 | 0.650 | +76.39° | Miss |
| right | 503 | 33.28 | 0.650 | −76.35° | Miss |
| route | 4,346 | 41.55 | 0.649 | 5 translations, 4 turns, 9 stops | Miss |

The two 2.4 m trials held still through 6.100 and 6.101 wall seconds
after completion. Their endpoints were 45.66 and 45.95 mm short with
negligible cross-track and heading error. Dwell began 27 and 15 ms
after the stop requests. The corresponding 4,181 and 4,178 physics
samples showed zero speed and drift.

Wheel odometry reported +90.37° and −90.32° at the isolated stops.
The physical turns fell short by 13.61° and 13.65°. Both completed
in the requested direction. The body continued braking for 62 and 33 ms
after the stop requests. Dwell began after 132 and 93 ms respectively.
All 4,189 and 4,185 samples through the 6.102 s observations showed zero
motion. The yaw difference is consistent with skid during turns.

## Full route

The route took 124.854 wall seconds (81.044 simulated seconds) from
the first request to final observation. All nine actions returned status
4 and error 0 in order, with no cancellations, skipped segments or
authority faults. All 2,322 nonzero selected messages matched distinct
original Nav2 commands. The gateway sent 2,335 nonzero outputs including
deceleration. Speeds stayed within 0.15 m/s and 0.5 rad/s. No command
needed the two-tick hold in any of the seven final trials.

Each row ends in a stop. Motion is physical displacement or signed rotation.
Coordinates and heading are relative to a single start pose. Delay runs
from the stop request to the first dwell sample. Dwell gives elapsed
simulation time. Sample counts cover the entire stopped period through
the next request or the end of observation.

| Action | Motion | Actual x, y (m) | Heading | Delay (ms) | Dwell (ms) | Stationary samples |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Lane 1 | 2.353 m | 2.353, 0.000 | 0.00° | 22 | 200 | 211 |
| Left | +76.30° | 2.353, 0.000 | 76.30° | 99 | 201 | 212 |
| Connector 1 | 0.755 m | 2.574, 0.722 | 76.82° | 19 | 200 | 211 |
| Left | +75.44° | 2.574, 0.722 | 152.27° | 47 | 200 | 211 |
| Lane 2 | 2.356 m | 0.510, 1.858 | 152.14° | 22 | 200 | 211 |
| Right | −76.24° | 0.510, 1.858 | 75.90° | 81 | 201 | 212 |
| Connector 2 | 0.756 m | 0.653, 2.600 | 75.35° | 26 | 200 | 211 |
| Right | −75.49° | 0.653, 2.600 | −0.14° | 93 | 200 | 211 |
| Lane 3 | 2.355 m | 3.008, 2.640 | 0.003° | 24 | 220 | 4,198 |

All nine dwells began strictly after acknowledgement on both clocks
and lasted 307–338 wall milliseconds. The peak physical linear and
angular rates and drift were zero at every stop. Selected and downstream
commands stayed zero during each stopped period, including the final
6.101 wall seconds. The independent check found no uncommanded planar
motion in 19,096 idle samples from spawn through shutdown.

The final wheel estimate was (2.353, 1.600) m for a target of (2.400,
1.600) m. The two physical left turns accumulated a heading shortfall
of almost 28° by the return lane. The right turns largely restored the
heading while the position error remained. The original native scorer
in `verification.json` confirmed completion and measured 1.204 m endpoint
error and 1.040 m p95 cross-track error across 5,660 samples. Both exceed
100 mm. Final heading error passed at 0.003°. Peak wheel-to-body position
disagreement was 1.234 m. The test makes no claim about obstacle
avoidance, hardware or physical coverage of the nominal lanes.

Startup logs include invalid clock and rejected timestamp messages
while disarmed in some trials. No nonzero command was sent then.
The full route had no gateway rejection. On teardown ROS launch reported
the gateway child exiting on SIGINT (−2) after observation and revoke.
Both Nav2 processes and the supervising launch returned zero. The
container was restored to `exited 0`. About 935 MiB remained free.

## Feedback and stopping

The flat, obstacle-free fixture uses measured joint positions from the twelve
distributed contacts. The drive has `position_feedback=true`, `open_loop=false`
and `enable_odom_tf=true`. The wheel probe found the reliable, transient-local
publisher at `/diff_drive_controller/odom` with frames `odom` and `base_link`.
The test harness relays the original serialized bytes to `/odom` in order,
once the clock is at least 10 ms past acquisition. A separate raw subscriber
checks hashes, and the normal subscriber checks message equality. Nothing
rewrites stamps. The drive alone publishes `/tf`. The model's joint transforms
use `/wheel_demo/joint_tf` in this launch. Static TF cannot supply a base pose.
No Point-LIO, body odometry, IMU, LiDAR or truth bridge runs here.
The hardware check requires all twelve velocity interfaces claimed
and twelve position interfaces available. The controller manager runs
at 100 Hz and the drive publishes odometry at 50 Hz. The harness checks
the owner names and endpoint IDs at runtime. This Jazzy callback returned
no per-sample publisher ID for TF. Ownership evidence comes from the
publisher graph and matching each transform to the wheel message.

The map is synthetic known-free space. Nav2 gets one bounded path at a time.
The [goal-entry controller](../../Rover/tests/navigation/goal_entry/controller.cpp)
replaces its endpoint on every setPlan, so it works for each separate lane
and connector. It requests zero inside 50 mm and 5° while retaining pursuit
collision checks, progress checks and the 10 mm/s, 0.03 rad/s stopped checker.
Each spin uses the previous stop pose and the next segment's heading.
The 15 mm/s settling option applies only to the two single-lane tests.
Transitions and full-route completion use 10 mm/s. The gateway and selector
are unchanged. Zero acknowledgement and 200 ms dwell on both clocks precede
the next action. Final observation lasts at least six wall seconds.

The test builds a [sensor-free copy](../../Rover/tests/navigation/wheel_demo/sensorless.patch)
of the motor-response observer, since the original requires an IMU entity.
The observer records base pose at the 1 ms physics step. The
[scorer](../../Rover/tests/navigation/score_wheel_demo.py) reads it after shutdown.
It compares 3D translation and rotation rates at every dwell sample and
through the next action or end of observation, including any physical drift.
The physical limits remain 10 mm/s and 0.03 rad/s. Accuracy uses one
reference at the initial body pose, without resetting at turns. The comparison
limits are 100 mm endpoint, 10° heading and 100 mm p95 cross-track on
translations. These accuracy comparisons are separate from functional checks.

## What changed during qualification

The first batch is in `Rover/artifacts/navigation/wheel-demo-20261229T010251Z/`.
The following directories retain the disarmed investigations.

* `probe` found matching wheel odometry and TF but no canonical odometry.
  The selector still had a zero clock at the initial revoke. The fixture
  now uses the existing loopback clock bridge and waits for advancing time.
* `inspect` failed the byte comparison after reserialization. The relay
  now forwards the original bytes. In `inspect2` a startup pause of
  approximately 333 ms exceeded the 300 ms budget. The harness defers
  full garbage collection and starts the subscription after clock startup.
  `inspect3` still showed a disarmed odometry timing rejection during
  discovery. The fixture allows two seconds for discovery before subscribing
  and checks the age of queued samples before release.
* `verify` failed to serialize inactive controller limits containing NaN.
  `verify2` captured them in YAML and completed a preliminary disarmed window.

On manifest `7fdcb271fd4a`, the first two disarmed checks, two lanes
and both isolated turns passed. The first full route **failed**. All nine
actions succeeded and the recorded body was still during each dwell.
However, stops 1, 7 and 9 started counting samples acquired 6, 6 and 5 ms
before revoke acknowledgement. The first sample was stamped 26.070 s
and acknowledged at 26.076 s. It arrived after acknowledgement because
the wheel relay waits for the simulation clock. Resetting the dwell timer
on receipt of the revoke response was insufficient.

The [wheel harness](../../Rover/tests/navigation/run_wheel_demo.py) now
keeps every feedback sample in the normal validation path and clears the
dwell start whenever either timestamp is at or before acknowledgement.
The tracker resets that acknowledgement on each new stop. The single-lane
fixture retains its existing acknowledgement check. Five regression cases
exercise missing, equal and earlier timestamps. The scorer and stop limits
are unchanged. The enclosing route watchdog is back at the original
150 wall seconds after the first harness used 220 s. Individual action
deadlines and the three-second settling deadline stayed in force throughout.

An additional [offline audit](../../Rover/tests/navigation/audit_wheel_demo.py)
checks source selections, action bindings, terminal acknowledgements,
selected Nav2 commands and downstream motion windows. It counts any
physics sample above the rest thresholds outside the interval from the
first nonzero downstream command to the start of that action's stopped
dwell. This allows braking after a stop request and forbids motion
between actions. The run command stops at the first failed stage.

The next batch, `wheel-demo-20261229T0925Z` on `5d6fb30359e8`, passed
three plugin tests, 339 Python tests, both disarmed checks, two lanes
(2.35363 and 2.35340 m) and both isolated turns (+76.19° and −76.40°).
The route **failed before arming**. During discovery of the controller
lifecycle service, raw wheel callback receipts were 347.775 ms apart
for stamps 5.220 and 5.240 s. TF receipts also paused for 316.842 ms.
Simulation and command timestamps kept advancing. The queued sample
expired under the 300 ms guard. The trace locates the stall during
discovery but does not establish its underlying cause. The same expired
item interrupted cleanup calls. No action was requested. The selector
logged a disarmed revoke, the gateway logged a signal exit and the three
supervised processes exited.

The final startup order completes lifecycle discovery, configuration
and activation while disarmed before subscribing to live wheel samples.
It retains the unconfigured-state check, all timing limits and fresh
stationary windows. An expired queue entry now cancels the relay timer
and fails the attempt immediately so the stale item cannot interfere
with revocation. Tests cover both wall and simulation expiry.

## Reproduction

Run from the host repository root with the verified Jazzy container initially
stopped. Use the existing workspace install and the local clock bridge in
`Rover/artifacts/navigation/d-clock-delivery-20261224T045251393916Z/bridge-v2-install`.
The tests use ROS domain 219, seed 42, independent Gazebo partitions and
a 0.65× pacing request. Each command is single-use. The script checks free
space before each step. If any stage fails, inspect its output before
changing anything. Keep the entire failed directory.

```bash
set -eo pipefail
df -h .
test "$(docker inspect -f '{{.State.Status}}' thirsty_easley)" = exited
name="wheel-demo-$(date -u +%Y%m%dT%H%M%S%NZ)"
echo "$name"
docker start thirsty_easley
trap 'docker stop thirsty_easley' EXIT
docker exec -i -u 1000:1000 -e DEMO="$name" thirsty_easley bash -e <<'ROS'
cd /workspaces/Payload26_27/Rover
for stage in build test ready ready2 lane1 lane2 left right route
do
  bash tests/navigation/wheel_demo.sh "$DEMO" "$stage"
done
set -o pipefail
p="$PWD/artifacts/navigation/$DEMO"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source "$p/install/local_setup.bash"
export D_GOAL_ENTRY_PREFIX="$p/entry-install"
export AMENT_PREFIX_PATH="$D_GOAL_ENTRY_PREFIX:$AMENT_PREFIX_PATH"
export ROS_DOMAIN_ID=219 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -B tests/navigation/verify_wheel_demo.py "$p" | tee "$p/verification.json"
ROS
docker stop thirsty_easley
trap - EXIT
```

The shell script sources Jazzy, the workspace and the overlay. The runner
pins sources, effective profiles and binaries, then independently rescores
prior recordings on the same manifest before each stage. Stage folders
contain the full attempt. Review `command-audit.json`,
`summary.json`, `score.json`, `requests.json`, `actions.json` for motion,
`dwells.json`, `owners.json`, `drive.yaml`, `hardware.json`, `wheel.json`,
`tf.json`, `wire.json`, `selector-timing.json` and `physics.csv`.

To verify an existing batch without launching Gazebo, use the same shell
block with `name` set to the saved directory basename. Omit the entire
`for` loop and remove `| tee "$p/verification.json"` to keep the original
output. The [verifier](../../Rover/tests/navigation/verify_wheel_demo.py)
checks the manifest, prerequisite hashes, partitions and all seven scores
and command audits. It extends the planar motion check from initial spawn
through shutdown, including the time the body settles vertically under
gravity. It also runs the original
[route scorer](../../Rover/tests/navigation/score_authority_sim.py)
against the separate native pose journal in a temporary directory. It
maps the recorded reference stamp and completion phase into that scorer's
input format. This last comparison is offline only.
