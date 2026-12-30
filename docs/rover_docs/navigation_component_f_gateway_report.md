# Navigation F · Selector and gateway boundary

December 30, 2026. This gate extends the [disconnected process tests](navigation_component_f_process_report.md)
with the actual C++ command gateway. The fixture runs on an isolated ROS
domain with a recording subscriber as the only downstream consumer.
There is no drivetrain, Gazebo or ground-truth input.

## Runtime path

The opt-in [autonomous selector](../../Rover/src/rover_navigation/python/autonomous_ros.py)
runs in place of the existing D selector. Its executable is
`rover_navigation/autonomous_selector`. The production launchers still
use their existing settings. The selector subscribes to checked Spin
and FollowPath candidates, the raw and applied grids, pipeline and
costmap health, odometry and TF. Only manual and scripted sources use
plain stamped inputs. The [swept corridor check](../../Rover/src/rover_navigation/python/corridor.py)
is shared with the disconnected E0 tests.

The trusted control client selects the source through
`/navigation/authority`. Autonomous arm requires the authority generation,
ROS stamp, goal UUID, map epoch and generation. Renewal additionally
carries the original steady issue time. The selector compares the
candidate against the active binding and paired pose evidence, validates
the swept arc and rechecks the lease before publishing the original
command. It withdraws motion on map turnover and requires fresh
authorization. A steady 10 ms timer checks expiry even during silence.
Plain autonomous heartbeat and bind requests are rejected.

The [gateway](../../Rover/src/rover_control/cpp/command_gateway.cpp)
receives `/rover/cmd_vel` and owns `/diff_drive_controller/cmd_vel`.
Its independent receipt watchdog is 250 ms and its ramp runs at 20 Hz
with the existing 0.30 m/s² and 0.75 rad/s² acceleration bounds.
The downstream recording measures command output. Braking distance
and physical rest require separate evidence.

## Test boundary

The [gateway fixture](../../Rover/tests/navigation/f/test_gateway.py)
uses real Nav2 actions, the test-only UUID-aware FollowPath server,
guarded perception and stationary synthetic odometry. An isolated
client sends the authority requests. The full executive still needs
a runtime client for this protocol. This test checks the selector's
response when renewals cease, when the selector process is killed,
on manual takeover, and during explicit Spin revocation.

The first runs exposed startup and scheduling races. The fixture now
waits for a valid gateway clock and matching grid before selection.
The selector stays silent before explicit selection, while the gateway
starts with a zero target. The fixture uses a single readiness response
per decision and observes a live candidate before arming. It supplies
matched odometry at TF acquisition without a second reference session.
Trials with gateway timestamp rejection, expired source or stale map
remain in the evidence. The watchdog and freshness budgets were retained.

## Results and review

Trial 14 passed all four cases in 47.34 seconds. The gateway reported
zero rejected commands. The separate navigation and E0 regression
passed 348 tests with two stationary action cases deselected. The
gateway's C++ motion test passed. The container was returned to stopped.

| Case | Measured result |
| --- | --- |
| Renewal loss | With FollowPath still active, the map withdrew motion 44.5 ms after the last renewal. The downstream target reached zero at 77.6 ms. The selector latched authorization expiry. The first observed zero after the deadline arrived at 262.5 ms. No nonzero target was observed after expiry. |
| Selector killed | The gateway logged its 250 ms source timeout. The output rose to 0.0754 m/s and then ramped to zero. The recorder saw zero 485.7 ms after the kill was confirmed, 519.4 ms after the last selected request. |
| Manual takeover | The selector changed generations, refused the old renewal and refused manual arm before terminal acknowledgement and neutral input. The original goal was cancelled. |
| Spin | The selector forwarded 0.5 rad/s with zero translation. The gateway peaked at 0.0379 rad/s and returned to zero after revoke. |

These are subscriber receipt times. The 262.5 ms observation includes
callback and transport latency. The earlier map withdrawal means it
cannot measure the first zero caused solely by expiry. The selector
kill case demonstrates that a gateway can keep ramping toward the last
target until its own watchdog acts.

The successful trial used 50 ms renewal spacing on an unchanged grid,
with fresh authorization on a new generation. Earlier trials failed
on DDS discovery, source expiry, intermittent map availability and a
clock stall. Trial 13 stopped on the ROS clock watchdog during Spin.
One combined pass leaves timing repeatability open. The saved E and
wheel checks passed again. D remains partial. The next review decision
is whether to connect the executive to this selector protocol and
qualify the complete disconnected chain under repeated timing faults
before any driving or G validation.

## Reproduction

From the Jazzy container's Rover directory with the underlay available.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=$(mktemp -d artifacts/navigation/f-gateway-XXXXXXXX)
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_control rover_navigation rover_perception \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$out/install/local_setup.bash"
PYTHONPATH="$out/build/rover_perception:$PYTHONPATH" python3 -B -m pytest -p no:cacheprovider \
  -q --tb=short --basetemp "$out/actions" tests/navigation/f/test_gateway.py
```

The fresh overlay and evidence are under
`Rover/artifacts/navigation/f-gateway-tNypcAKX/`.
Each trial records authority requests, candidate IDs and stamps, selector
output and downstream commands in `gateway.json` alongside process logs.
