# Component D — first-lane prototype, Gazebo

December 28, 2026. This is a test of the [prototype plan](navigation_component_d_prototype.md).
The starting point is [J](navigation_component_d_lane_repair_report.md#fifth-declared-lane-launch-j)
with the archived R/v4 estimator, distributed drive, 2.4 m first translation,
seed 42 and the four original loopback UDP profiles. No turns, other
route segments or production adoption. Further LiDAR model work is deferred.

For the current checkpoint see the [feedback and repeatability report](navigation_component_d_feedback_report.md).
The [reproduction commands](#reproduction) below track the current checkout.

## Earlier result — two physical finishes, one full pass

**Component D remains partial.** On the final setup Nav2 completed both
2.4 m translations and both stops were acknowledged and physically verified.
The second run tripped the feedback freshness guard during the subsequent
observation period. The first lane passed the original scores without any
accuracy exception. End-to-end repeatability remains open. Pause here before
new driving or turns.

| Complete attempt | Original | Qualified | Prototype | Error at stop | Dwell physics samples |
| --- | --- | --- | --- | ---: | ---: |
| [First lane](../../Rover/artifacts/navigation/d-prototype-20261228T161058Z-lane1/) | PASS | PASS | PASS | 13.97 mm | 274 |
| [Confirmation](../../Rover/artifacts/navigation/d-prototype-20261228T161058Z-lane2/) | FAIL | FAIL | FAIL | 24.75 mm | 275 |

The [final overlay and qualification](../../Rover/artifacts/navigation/d-prototype-20261228T161058Z/)
used the named lifecycle probe, 0.65× test-world pacing, priority clock
dispatch, the two-tick selector and the 15 mm/s final settling option.
The four profiles and R/v4 binary were unchanged. Earlier comparisons
cover the [clock](navigation_component_d_clock_profile_report.md),
[IMU](navigation_component_d_imu_profile_phase1_report.md),
[LiDAR](navigation_component_d_phase2_lidar_report.md) and
[estimator](navigation_component_d_phase2_estimator_report.md).
Bridge changes alone previously left estimator intake failures. The present
result is scoped to the combined profile and paced simulator. The two runs
cannot attribute reliability to one change or rule out another clock race.

199 navigation tests and 53 estimator tests passed. Both full stationary
scorers and live transport audits passed all three new disarmed windows.

| Window | Matching IMUs | Peak ROS age (ms) | Peak receipt age (ms) | Queue peak |
| --- | ---: | ---: | ---: | ---: |
| Aid off | 6,402 | 18 | 34.581 | 19 |
| Aided 1 | 6,436 | 13 | 25.684 | 24 |
| Aided 2 | 6,455 | 19 | 31.791 | 19 |
| First lane | 21,980 | 28 | 46.413 | 38 |

Both preflights verified the same 172 identities and rescored the same
three reports. The launcher verified libraries, process identities, profiles
and actual UDP transports before motion. Both records contain eight
acknowledged lifecycle transitions. Independent rescoring reproduced all
results. Each row above covers the entire predefined validation window.
The confirmation has no validation end and therefore no input-fidelity
qualification. All 1,147 raw cloud hashes matched in the final set.
Each recording retained its own three estimator logs. Original logs and
the stopped container state were restored.

### What actually moved

The [first stop](../../Rover/artifacts/navigation/d-prototype-20261228T161058Z-lane1/stop-review.json)
followed 26.889 s of wall time from FollowPath request to stop request.
One of 527 track receipts led by 1 ms. Local confirmation arrived after
0.333980 ms. Release took 0.470237 ms, unchanged. There was no timing
rejection. The 28.000–28.273 s dwell lasted 431.201 ms by steady receipt,
with peak estimated speed 8.991 mm/s. Heading error was 0.954° and
cross-track p95 was 0.253 mm. All 31 full late estimates were below
10 mm/s with peak 3.259 mm/s. A 406.835 ms receipt interval straddled the
end of validation during teardown. It ended after the scoring window
and the tracker recorded no fault on that run.

The [confirmation stop](../../Rover/artifacts/navigation/d-prototype-20261228T161058Z-lane2/stop-review.json)
followed 28.485 s from FollowPath request to stop request. One of 559
track receipts led by 1 ms. Local confirmation arrived after 0.741962 ms.
Release took 0.888646 ms, unchanged. No early command was rejected.
The 28.273–28.546 s dwell lasted 411.638 ms by steady receipt. Its peak
estimated speed was 12.782 mm/s, so this dwell used the prototype allowance.
Heading error at stop was 0.019°. The confirmation endpoint is an offline
measurement at the dwell end. It cannot replace a missing full-window score.

In both drives the selector and gateway commands were zero throughout the
dwell. Every 1 ms step from its start through the last recorded physics
sample had zero linear and angular speed (5,926 and 4,511 steps).
The separate `inspect-stops.py` in the evidence root checked the original
recordings, including the failed one. It matched the reference stamp to
the nearest physics tick within 1 ns for this diagnostic only.

### Why the confirmation failed

The tracker recorded COMPLETE, then FAULT 4.027 s later. See
[states](../../Rover/artifacts/navigation/d-prototype-20261228T161058Z-lane2/first-lane/states.json)
and [controls](../../Rover/artifacts/navigation/d-prototype-20261228T161058Z-lane2/first-lane/controls.json).
The tracking field in the summary is a snapshot taken before the 6 s
post-stop observation. Matched odometry advanced from 30.819 to 30.910 s
but its steady receipt gap reached 438.669 ms against 300 ms. The next
gap was 486.604 ms. The original terminal and stop revoke had succeeded.
The additional fault revoke returned `expired or future control request`
while already disarmed. Teardown revoke succeeded. No rearm or retry.

Full estimator output also had a 433.720 ms receipt gap. One recorded
estimator phase took 153.624 ms wall and 32.590 ms CPU. Nearby maximum
bridge clock, IMU receipt and selector clock gaps were 23.013, 23.298
and 38.366 ms respectively. The records cannot separate simulator slowdown,
scheduling and callback delays, or tell which side of the request stamp
check failed. The late fault is a freshness failure and remains disqualifying
under the accuracy allowance. Next investigate this interval disarmed,
recording native tick times, estimator publication and harness dispatch
together. Keep the freshness guard unchanged. No full route or physical
watchdog matrix has been validated.

## December 28 follow-up — clock dispatch and lifecycle discovery

The opt-in two-tick selector now uses a single-threaded executor that checks
for **one already available clock sample before taking a track message**.
The normal Jazzy wait set can be out of date by the time it dispatches a
subscription. The executor makes a nonblocking read on the node's existing
depth-one subscription and calls the same TimeSource callback. It leaves
pending commands on the normal confirmation path. It never waits here,
changes a stamp or takes time from the command. A backward update revokes
authority. The normal receipt check and two-tick pending rules below still
apply. This uses private Jazzy executor and TimeSource interfaces and needs
retesting on ROS updates. No production setting changed.

In the isolated [sink tests](../../Rover/tests/navigation/test_selector_clock_wait.py)
the command was stamped seven ticks ahead of the last applied clock. An
available seven-tick clock advance produced one unchanged forward. A four-tick
advance left three ticks of lead and caused a stop. No available update or a
rewind also stopped. These tests establish dispatch behavior only. The earlier
bridge trace cannot establish DDS availability at the selector.

### First dispatch trial

The [first overlay](../../Rover/artifacts/navigation/d-prototype-20261228T154928Z/)
passed 174 navigation tests, 53 estimator tests and both full scores on all
three disarmed windows (8,904 / 8,806 / 8,793 matching IMUs). All 168
preflight identities and four transports passed. The
[lane startup](../../Rover/artifacts/navigation/d-prototype-20261228T154928Z-lane1/)
failed before motion. The change-state client was ready, but the independent
controller lifecycle query returned `Node not found` after 1.166 s. Jazzy's
CLI returns this when its graph lookup misses the node, before the state
request. Later queries showed both processes unconfigured. Deactivation of
the unconfigured behavior server also failed during teardown. Revoke succeeded
and all processes exited cleanly. There were no arm or path requests and no
nonzero selected or downstream commands. Both original scores and the
prototype result are FAIL. There was no validation window or dwell.
The prototype scorer initially raised on absent `actions.json`. It now
records failed collection directly and was rerun offline. All 722 cloud
hashes, gate files and three estimator logs per recording were checked.

### Direct discovery

Only in the lane prototype, the single independent readiness query now uses
`ros2 lifecycle get /navigation_c_fixture/<server> --no-daemon --spin-time 2`.
This gives the query its own discovery interval within the same 10 s budget.
It still requires success, unconfigured state, a ready change-state service,
and a separate acknowledged mutation within 15 s. There is no retry.
The new overlay pins the additional scorer and lifecycle regression file.

The [direct-discovery overlay](../../Rover/artifacts/navigation/d-prototype-20261228T155406Z/)
passed 180 navigation and 53 estimator tests. Both scores passed the three
disarmed windows (8,338 / 8,709 / 8,637 matching IMUs). The
[first lane](../../Rover/artifacts/navigation/d-prototype-20261228T155406Z-lane1/)
passed 170 preflight identities and four live transport checks. Both state
queries returned unconfigured within 4.71 s. All transitions were acknowledged.
All 18,877 IMUs matched, peak callback ages were 54 ms ROS and 58.605 ms
steady, and the queue peaked at 58.

All three lane scores failed. The rover stopped at 1.973257 m after
334 forwards in 337 track receipts. Priority dispatch took 16 queued
clocks, none for the offending command. The
[timing reconstruction](../../Rover/artifacts/navigation/d-prototype-20261228T155406Z-lane1/clock-dispatch.json)
shows one unheld, rejected 28.739 s command at local 28.735 s. The bridge
publication had returned 1.380 ms earlier. The prior local update was
8.562 ms old. Zero publication started after 0.061 ms, and the next clock
update arrived at the selector hook after 1.657 ms. This does not establish
that release would have met the deadline. Nav2 acknowledged cancellation.
The downstream command reached sustained zero at 29.106 s. The estimated
late peak was 9.635 mm/s and 3,902 late physics samples were stationary.
There was no accepted dwell. All 896 raw clouds were verified across the set.

### Pacing the test world

The next experiment changes only the prototype world's real-time factor
from 1 to 0.65. It targets bursty clock delivery by providing more wall
time per simulated step. A 19.112 s simulated translation like J would
take about 29.4 s at this rate, within the unchanged 37 s action deadline.
Actual wall time is measured. The test saves the generated server SDF as
`server-world.sdf` before the temporary file disappears. The runner and
transport audit check the requested factor and the original 1 ms physics
step. The stock world, sensor periods, clock/IMU/LiDAR/estimator profiles,
selector limits, Nav2 and physical requirements remain unchanged.

The [first paced set](../../Rover/artifacts/navigation/d-prototype-20261228T160527Z/)
passed all three stationary windows (6,319 / 6,183 / 6,352 IMUs), 180
navigation and 53 estimator tests. The
[lane](../../Rover/artifacts/navigation/d-prototype-20261228T160527Z-lane1/)
passed 170 identities and all transport, input and authority checks. All
25,874 IMUs matched. FollowPath succeeded in 33.045 s. Two commands led
by 1 and 2 ms. Both waited and were released unchanged after 0.435123
and 0.619254 ms respectively. None was rejected for timing. The physical
endpoint error was 62.643 mm, heading error 0.108°, cross-track p95
2.226 mm. The rover stopped at x = 2.462606 m.

The accepted dwell at 35.455–35.728 s spanned 273 ms simulated and
439.185 ms steady time. All 275 covering physics samples had zero
translation and rotation and both command streams were zero. Estimated
speeds were 8.012, 10.140, 13.718 and 7.131 mm/s. In the separate full
late window, all 2,720 physics samples were at rest but one of 30
estimates reached 10.131 mm/s. **Original, qualified and prototype
scores all FAIL** on that late estimate.

### Functional comparison and its limits

The user allowed poor accuracy for a working Gazebo demonstration. After
the above result, I added a separate [offline review](../../Rover/tests/navigation/review_lane_function.py).
It reruns both scorers and the dwell verification. Only for the demonstration,
it identifies a completed run with an estimated late linear peak above
10 and at most 15 mm/s as `COMPLETE_WITH_ESTIMATE_LIMITATION` if all
other requirements pass. I selected this ceiling to match the existing
settling experiment. The first paced result was reviewed retrospectively.
This leaves the three failures, original lane2 gate and runtime checks intact.
It permits preparing a single separately labeled confirmation after that
outcome, using the same preflight and only changing the output path.

The [functional confirmation](../../Rover/artifacts/navigation/d-prototype-20261228T160527Z-functional-confirmation/)
failed before arming. The direct CLI query missed the controller after
2.930 s and teardown again attempted deactivation before configuration.
Both original scores and the prototype failed. Their reasons differed.
The baseline found no validation window and the qualified audit lacked
the generated server SDF because the copy happened after readiness.
The score comparison assertion reported this discrepancy. The four live
transport snapshots succeeded. No path or nonzero command was issued.
All 980 cloud hashes and the three logs per recording were checked.

### Named lifecycle service

The next version saves the server SDF before starting the controller and
uses a separate read-only process for each readiness probe. It waits for
the named GetState service, allows 0.2 s for reply endpoint discovery,
then sends one request. The parent still enforces the shared 10 s budget.
It requires the exact `unconfigured [1]` reply and a ready ChangeState
service. It retains the independent 15 s mutation acknowledgment check.
No daemon or one-time graph listing is needed for the probe. Missing or
negative results stop the attempt.

## Original prototype experiment

The existing clock-wait switch alone still permits only a 1 ms lead. The
prototype additionally sets `experimental_two_tick_wait:=true` on the
simulated selector. An otherwise eligible, armed, bound, nonzero track
command exactly 1 or 2 ms ahead may use the one pending slot. The original
receipt, lease, message, confirmation, authority checks, conflict behavior
and strict decision time under 2 ms remain in effect. Defaults are off.

In the single-lane test harness, `--experimental-lane-prototype` requests
that selector option and the separate settling experiment. The tracker
can use 15 mm/s estimated 3D speed only after a successful final FollowPath,
terminal acknowledgement and successful stop revoke with disarmed authority
and no outstanding action. Both sample stamp and receipt must advance past
that acknowledgement. The 200 ms dwell must elapse on both clocks.
The original angular, freshness, 50 mm and 5° estimated pose checks, 37 s
action deadline and 3 s settling deadline remain. Readiness, Nav2, handover,
fault and cancellation retain the original thresholds.

The [additional offline score](../../Rover/tests/navigation/score_lane_prototype.py)
requires both original scores and checks the actual dwell against the
physical 10 mm/s and 0.03 rad/s limits at 1 ms resolution. It also checks
selected and downstream zeros, action and stop order, authority, transport,
cleanup and the recorded early command decisions. Simulator truth stays
outside the estimator and tracker. The original scorers take the tracker's
reported completion as input. Their results alone do not establish that
the original 10 mm/s tracker would have completed.

## Original regressions and stationary qualification

[Evidence root](../../Rover/artifacts/navigation/d-prototype-20261228T060622Z/).
The isolated overlay passed 170 navigation cases including the isolated
ROS sink. The archived R/v4 binaries passed 53 C++ cases. The J replay
found no original dwell and a 15 mm/s interval at 34.000–34.273 s.
Replaying Y's two-tick command with its observed local confirmation at
0.788961 ms allowed release in the core. M lacked an observed confirmation
time. Its replay used synthetic delays and released at 1.999999 ms and
rejected at exactly 2 ms. Neither replay measures a new live dispatch.

All three disarmed attempts passed the two original scorers and live
participant audits. All 24,935 native IMUs matched receipt and callback
records. The runs used distinct Gazebo partitions and ROS domain 219.

| Run | IMUs | Peak ROS age (ms) | Peak receipt age (ms) | Queue peak | Applied rest updates |
| --- | ---: | ---: | ---: | ---: | ---: |
| Aid off | 8,449 | 29 | 58.390 | 40 | Disabled |
| Aided 1 | 8,432 | 30 | 38.308 | 33 | 31 |
| Aided 2 | 8,054 | 47 | 72.739 | 46 | 29 |

R/v4 SHA-256 is `6bcdd8bc9ba747203036059b07955503b4e3b2d2f2b705e7fae3bc58095016af`.
The procedure pins 165 files. Preflight verifies 168 files, re-scores
the three windows and checks the XML schema, sources, overlay, binary,
settings, report identities and command against J. The launcher checks
the live clock, IMU, LiDAR and estimator processes, loaded libraries,
profile hashes, UDP receive sockets and absence of shared memory threads
before motion. Lifecycle readiness and selector ownership remain required.

## Original first lane — stopped by command authority

| Complete trial | Original scorer | Qualified scorer | Additional prototype checks |
| --- | --- | --- | --- |
| [J baseline](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-repeat-scan/) | FAIL | FAIL | Historical dwell screen only |
| [Prototype lane 1](../../Rover/artifacts/navigation/d-prototype-20261228T060622Z-lane1/) | [FAIL](../../Rover/artifacts/navigation/d-prototype-20261228T060622Z-lane1/original-score.json) | [FAIL](../../Rover/artifacts/navigation/d-prototype-20261228T060622Z-lane1/qualified-score.json) | [FAIL](../../Rover/artifacts/navigation/d-prototype-20261228T060622Z-lane1/prototype-score.json) |
| Confirmation | Skipped | Skipped | Requires lane 1 PASS |

The selector rejected one command **7 ms ahead** at 18.294 s while its
local clock read 18.287 s. The command requested 0.15 m/s forward.
Of 164 track receipts, 161 were forwarded, one was early, zero entered
the pending slot and zero were released from it. The rejected nonzero
command never appeared on the selected output. Nav2 confirmed cancellation.
There was no successful action, accepted final dwell or live exercise of
the 15 mm/s threshold. The program's collection exit code 0 only means it
saved the failed run.

The [dispatch reconstruction](../../Rover/artifacts/navigation/d-prototype-20261228T060622Z-lane1/clock-dispatch.json)
uses 19,816 local clock hooks aligned to the receipts. Steady times below
are relative to the offending command receipt.

| Event | Time (ms) |
| --- | ---: |
| Last local clock advance, to 18.287 s | −9.733701 |
| Bridge finished publishing 18.294 s | −2.679263 |
| Selector received the command | 0 |
| Stop decision trace | +0.052457 |
| Zero publication began | +0.812103 |
| Next local clock advance, to 18.296 s | +4.276970 |

The bridge callbacks for 18.287 and 18.288 s were separated by 7.429 ms
of wall time. The bridge then handled seven ticks in a burst. Publication
of the command's clock stamp had already returned at receipt. The
selector's local clock had a 14.011 ms gap between applications. Local
confirmation arrived 2.277 ms beyond the strict deadline. These traces
cannot separate middleware delivery, process scheduling and callback
dispatch. Expanding lead eligibility alone would still have missed the
release deadline.

All four live transports passed before motion. Lifecycle transitions were
acknowledged. All 53 controller parameters matched the stationary setup.
The 83 estimator parameters differed only in the per-run log directory.
All 10,816 native IMUs matched, with queue peak 68 and peak ROS and
receipt ages of 69 and 84.779 ms. Final physical progress was 0.938037 m
of 2.4 m, with 1.461963 m endpoint error, 0.00000131 rad heading error and
0.00303 mm cross-track p95. The endpoint failed.

**Stopping evidence.** There is no accepted prototype dwell to assess.
The separate fault stop was verified after cancellation. During
19.091–19.364 s the original 10 mm/s check had four qualifying estimates,
spanning 273 ms in ROS time and 322.544 ms by receipt. All 274 physical
steps had zero translation and rotation. Selected and downstream commands
were zero throughout. The downstream gateway ramp reached sustained zero
at stamp 18.683 s. The unchanged full late window had 30 estimated samples
peaking at 7.939 mm/s and 0.000125 rad/s and 2,747 physical samples at
zero. See [fault-stop checks and bridge events](../../Rover/artifacts/navigation/d-prototype-20261228T060622Z-lane1/postcheck.json).
All 780 raw cloud file hashes matched across the four recordings. Each
has its own three estimator logs. The original R/v4 logs were restored,
the ROS daemon stopped and the existing container returned to exited
state with code 0.

## Historical review decision after the seven-tick failure

Pause here. Component D remains partial. The 7 ms lead exceeds this
prototype's scope. Keep the 2 ms deadline, two-tick ceiling, all authority
and settling gates, and the archived failure. The next proposed experiment
is a disarmed, isolated selector sink with read-only timestamps for
clock sample availability, callback start, local application and command
receipt under bursty clock delivery. Compare the current executor with
a separate clock callback thread only after measuring which stage stalled.
There is no evidence here that a longer wait is safe or needed. Do not
repeat this lane unchanged. Any relevant implementation change requires
fresh qualification. Turns and the full route remain out of scope.

## Reproduction

Use these commands on the same checkout and archived inputs. Both source
trees, the existing Jazzy container, the R/v4 installation, J templates
and the mounted workspace are required. The original invocations are in
the evidence roots in `*-command.json`. These commands use fresh directories
because the runners refuse reuse. Consult the feedback report for the latest outcomes.
Use the new-trial section only after review. Earlier recordings pin older
source files. Revalidating those identities requires the matching checkout.

### Read-only review of the earlier first lane

From the repository root with the existing container initially stopped,
this rescoring does not start Gazebo or authorize motion. Use the matching
pre-experiment checkout for this historical run. The guard checks source
hashes and rejects a newer checkout.

```bash
set -eo pipefail
docker start thirsty_easley
docker exec -i -u 1000:1000 thirsty_easley bash -e <<'ROS'
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
p="$PWD/artifacts/navigation/d-prototype-20261228T205933Z"
b="$PWD/artifacts/navigation/d-lane-repair-20261226T174457871537613Z"
source "$p/install/local_setup.bash"
export ROS_DOMAIN_ID=219 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
for o in "$p-lane1"
do
  python3 -B "$b/verify-recording.py" "$o"
  PYTHONPATH=tests/navigation python3 -B -c 'from score_lane_prototype import score, Path; import sys; print(score(Path(sys.argv[1])))' "$o"
done
ROS
docker stop thirsty_easley
```

### New-trial commands for reuse after review

These commands build the current checkout, including priority clock dispatch,
named service discovery, 0.65× pacing, the 18 cm approach, four-CPU
placement and deferred full garbage collection. The isolated goal-entry
plugin below is enabled only by setting `D_GOAL_ENTRY_PREFIX` with the
prototype flag. Omit the plugin build and both environment exports in each
shell to exercise the earlier controller. Leave the variable unset outside
these test shells. The experiment disallows turns.

Use Bash from the repository root with the container initially stopped.
The host block checks the original container state and mounts, records
them for preflight, starts the container, and restores it on exit. The
stationary suite stops at the first failed guard. The two lane commands
are separate invocations. Use the second only after verifying the first
prototype PASS. There is no automatic retry.

```bash
set -eo pipefail
nav=Rover/artifacts/navigation
name=d-prototype-$(date -u +%Y%m%dT%H%M%S%NZ)
mkdir "$nav/$name"
touch "$nav/$name/COLCON_IGNORE"
entry=$(docker inspect --format '{{.Id}} {{.State.Status}} {{.State.Pid}} {{.State.ExitCode}}{{range .Mounts}} {{.Source}}:{{.Destination}}{{end}}' thirsty_easley)
python3 - "$nav" "$name" "$entry" <<'PY'
from pathlib import Path
import json, sys
nav, name, entry = sys.argv[1:]
j = Path(nav)/'d-lane-repair-20261226T174457871537613Z-repeat-scan'
assert entry == json.loads((j/'entry.json').read_text())['entry']
with (Path(nav)/name/'entry.json').open('x') as f:
    json.dump(dict(entry=entry), f)
PY
docker start thirsty_easley
trap 'docker stop thirsty_easley' EXIT
docker exec -i -u 1000:1000 -e PROTOTYPE="$name" thirsty_easley bash -e <<'ROS'
set -o pipefail
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
p="$PWD/artifacts/navigation/$PROTOTYPE"
b="$PWD/artifacts/navigation/d-lane-repair-20261226T174457871537613Z"
export ROS_DOMAIN_ID=219 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1
cp -a "$b/v4/src/point_lio/Log" "$p/original-logs"
trap 'cp -a "$p/original-logs/." "$b/v4/src/point_lio/Log/"' EXIT
colcon --log-base "$p/build-log" build --base-paths src --packages-select rover_navigation \
  --executor sequential --build-base "$p/build" --install-base "$p/install" \
  --cmake-args -DBUILD_TESTING=OFF >"$p/build.log" 2>&1
source "$p/install/local_setup.bash"
export D_GOAL_ENTRY_PREFIX="$p/entry-install"
cmake -S tests/navigation/goal_entry -B "$p/entry-build" \
  -DCMAKE_INSTALL_PREFIX="$D_GOAL_ENTRY_PREFIX" -DBUILD_TESTING=ON >"$p/entry-cmake.log" 2>&1
cmake --build "$p/entry-build" --target install >"$p/entry-build.log" 2>&1
export AMENT_PREFIX_PATH="$D_GOAL_ENTRY_PREFIX:$AMENT_PREFIX_PATH"
"$p/entry-build/test_goal_entry" | tee "$p/entry-tests.log"
python3 -B tests/navigation/replay_lane_prototype.py | tee "$p/replay.log"
export WHEEL_RUNTIME_TEST_ROOT="$p"
for t in test_odometry test_native_output test_wheel_measurement test_input_admission test_scan_motion test_wheel_runtime
do
  "$b/v4/unit-build/rover_localization/$t" >"$p/$t.log" 2>&1
done
mkdir "$p/sink"
SELECTOR_FIXTURE_OUTPUT="$p/sink" python3 -B -m pytest -q tests/navigation/test_{authority,authority_ros,selector_clock_wait,clock_bridge_trial,wheel_aid_scoring,delivery_input_analysis,tracking,disarmed_teardown,review_lane_function,feedback_window,feedback_delivery}.py | tee "$p/nav-tests.log"
python3 -B tests/navigation/prepare_lane_prototype.py "$p" stationary
python3 -B "$p/run-stationary.py" 2>&1 | tee "$p/batch.log"
python3 -B "$p/independent.py" | tee "$p/independent.log"
ROS
```

In the same host shell, define the one-trial function. It checks the
stationary evidence again, records the run and invokes both scorers
and the separate physical dwell check on the full recording.

```bash
run_component_d_lane() {
  docker exec -i -u 1000:1000 -e PROTOTYPE="$name" -e TRIAL="$1" thirsty_easley bash -e <<'ROS'
set -o pipefail
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
p="$PWD/artifacts/navigation/$PROTOTYPE"
b="$PWD/artifacts/navigation/d-lane-repair-20261226T174457871537613Z"
source "$p/install/local_setup.bash"
export D_GOAL_ENTRY_PREFIX="$p/entry-install"
export AMENT_PREFIX_PATH="$D_GOAL_ENTRY_PREFIX:$AMENT_PREFIX_PATH"
export ROS_DOMAIN_ID=219 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
trap 'cp -a "$p/original-logs/." "$b/v4/src/point_lio/Log/"; ros2 daemon stop || true' EXIT
case "$TRIAL" in
  lane1|lane2) python3 -B tests/navigation/prepare_lane_prototype.py "$p" "$TRIAL" ;;
  functional-confirmation)
    python3 -B tests/navigation/review_lane_function.py "$p-lane1" --prepare-confirmation ;;
  *) exit 2 ;;
esac
o="$p-$TRIAL"
python3 -B "$o/run-once.py" 2>&1 | tee "$o/run.log"
rc=0
python3 -B "$o/audit_lane.py" first-lane 2>&1 | tee "$o/audit.log" || rc=1
python3 -B "$o/export-scores.py" 2>&1 | tee "$o/export.log" || rc=1
python3 -B tests/navigation/score_lane_prototype.py "$o" 2>&1 | tee "$o/prototype.log" || rc=1
exit "$rc"
ROS
}
run_component_d_lane lane1 || echo 'Review the complete failure before any further run'
```

Only after a verified first pass, the strict confirmation command in that
shell is `run_component_d_lane lane2`. For the separately authorized
accuracy-limited comparison only, after a verified late-estimate-only
failure, the alternative command is `run_component_d_lane functional-confirmation`.
Use at most one confirmation. Both reuse the same overlay and three reports.
Review the result offline in the container with the same environment using
`python3 -B tests/navigation/review_lane_function.py "$o"` where `o` is
the trial directory. Finish with `docker stop thirsty_easley` and `trap - EXIT`.
For a recorded clock failure, the offline reconstruction command from
the container's Rover workspace is
`python3 -B "$b/clock-dispatch.py" "$o"` in a fresh lane directory with
no existing `clock-dispatch.json`.
