# Navigation F · Executive termination, continuation and manual handover

December 30, 2026. This extends the [disconnected ROS gate](navigation_component_f_ros_report.md).
**The disconnected gate passed.** Trial 12 passed all six ROS cases in
139.89 s. The separate navigation regression passed 316 tests.
The Jazzy container was returned to stopped.
The checkout started at `c65acd4`. The saved E results and all seven
wheel-stage hashes passed verification against the [wheel-only checkpoint](navigation_component_d_wheel_report.md).
D remains partial. The wheel-only route still missed its physical accuracy
objectives with 1.204 m endpoint error and 1.040 m p95 cross-track error.

## Executive termination

The [process fixture](../../Rover/tests/navigation/f/test_process.py) starts
the Python executive in a spawned child. It receives a copy of selector
state and returns goal and renewal requests through a pipe. The parent owns
the selector, independent steady timer, ROS subscriptions, Nav2 client
and recording sink. It checks the requests against its own current state.
The child has no output publisher. The fixture keeps the synthetic pose
stationary while FollowPath publishes candidates.

After three or more renewals and an accepted command, the fixture kills
the executive with SIGKILL. The selector continues processing ROS messages
and detects the closed pipe. It retains the original expiration deadline.
The test checks that FollowPath is still active, no command is accepted
at or after the deadline and no nonzero output appears after it. The
fixture cancels the goal during teardown.

| Trial | First zero after final renewal | Expiry zero after final renewal | Later candidates rejected |
| --- | --- | --- | --- |
| 6 | 87.0 ms | 260.3 ms | 5 |
| 10 | 122.8 ms | 251.2 ms | 6 |
| 12 | 87.2 ms | 250.8 ms | 6 |

In each trial the map changed before expiration and withdrew motion.
The expiry event then disarmed the selector. The measured expiry dispatch
overshoot ranged from 0.8 to 10.3 ms. The test demonstrates a hard
forwarding cutoff with a separately scheduled zero request. It does not
establish a guaranteed wall-clock zero dispatch deadline.

## Nominal continuation

The [ROS fixture](../../Rover/tests/navigation/f/test_executive_ros.py)
uses a single 2.4 m lane from the original route configuration. After
four Spins and three detour translations, the executive verifies the
rejoin and records a 0.75 m bypass. The eighth goal uses the original
path samples from 0.75 m through 2.4 m. The fixture requires the stopped
endpoint, successful action results, a disarmed selector and COMPLETE.

The first trials exposed intermittent source expiry and insufficient
progress within the action deadline. The 20 Hz mirror trials 1 and 7
expired during pivots. Trial 2 reached 1.990 m before timeout. A 40 Hz
mirror experiment reached 2.214 m in trial 9 and also timed out. During
the final translation those two runs advanced simulated time at 0.733
and 0.626 times wall time respectively. All failed runs are retained.

The [clock fixture](../../Rover/tests/perception/test_costmap_ros.py)
now lets F account for callback and executive work inside the 10 ms
tick before sleeping for its remainder. The previous loop slept before
draining additional callbacks. The final fixture uses the original
20 Hz mirror, 20 Hz controller and 10 Hz perception. The 250 ms command
and authorization limits, 300 ms evidence budget and action deadline
formula stayed in force. Trial 11 reached COMPLETE with all eight actions
successful. The final translation took 22.21 s at 0.948 times wall time.
Endpoint error was 49.09 mm and heading error was 0.0041° against the
50 mm and 5° limits. The final stop was verified.

Trial 12 repeated the full continuation in the combined suite. All eight
actions succeeded again. The last translation took 17.11 s, with
48.44 mm endpoint error and 0.0042° heading error. The executive
verified the stop and reported COMPLETE. Both successful trials finished
within 2 mm of the position tolerance boundary.

## Manual takeover

The [executive](../../Rover/src/rover_navigation/python/executive.py)
suspends an active nominal translation on takeover. It revokes
autonomy, cancels the goal and waits for terminal acknowledgement and
the stopped dwell. A manual release and neutral input, 500 ms of
advancing stationary readiness, the retained reference and a clear
continuation are required for explicit resume. The pose must agree
with retained progress, lateral position and heading within tracking
tolerances. Resume prepares a new UUID and requires fresh selector
arming. The original segment and bypass record are retained.

The [controlled-clock tests](../../Rover/tests/navigation/test_executive.py)
exercise manual authority and reject held input, off-route or advanced
poses, a blocked continuation, stale evidence and rewind. The ROS
case cancels a real FollowPath goal, waits in suspension, supplies
neutral input, resumes on the same segment, rejects the earlier command
and verifies the next cancellation. This case uses an injected manual
input. Resume is scoped to an interrupted nominal translation.

## Review boundary

The supervisor and selector process test used a stationary synthetic
pose. The continuation and handover tests used kinematic feedback.
These results cover one nominal lane and a test-only controller server.
The remaining integration decision is how to carry goal identity and
independent authorization into the runtime selector with the existing
gateway. The timing data and the open sensor-integrated D gate require
review before driving or G validation.

## Reproduction

The fresh overlay and logs are under
`Rover/artifacts/navigation/f-process-QZu6mmmf/`. The initial spawn
attempt timed out waiting for the child. The fixture now completes its
startup handshake before collecting the reference and polls the pipe
without blocking the selector. A second attempt showed that copies of
the same sample across processes require value comparison. Trial 5
exposed the distinction between issue-time and receipt-time expiry.
Both paths are now checked against the original issue deadline.

From the Jazzy container's Rover directory with the existing underlay.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=$(mktemp -d artifacts/navigation/f-process-XXXXXXXX)
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_navigation rover_perception \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$out/install/local_setup.bash"
python3 -B -m pytest -p no:cacheprovider -q --tb=short tests/navigation/test_executive.py \
  tests/navigation/test_{authority,tracking,reference,route,selector_clock_wait}.py
PYTHONPATH="$out/build/rover_perception:$PYTHONPATH" python3 -B -m pytest -p no:cacheprovider \
  -q --tb=short --basetemp "$out/actions" tests/navigation/f/test_process.py \
  tests/navigation/f/test_executive_ros.py
```
