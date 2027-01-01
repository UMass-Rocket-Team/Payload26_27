# Navigation F · Disconnected Jazzy integration

December 29, 2026. The integration checkout started at `c65acd4`,
which includes the E work and the [first F gate](navigation_component_f_report.md).
The [wheel-only checkpoint](navigation_component_d_wheel_report.md) checks
passed again, including all seven wheel-stage hashes. D remains partial.

## Action identity and planning

The [executive fixture](../../Rover/tests/navigation/f/test_executive_ros.py)
uses the [E planner binding](../../Rover/tests/navigation/e/detour_fixture.cpp)
with the original C++ planner, guarded perception and a 20 Hz controller
mirror. The executive requests a plan after a verified stop. The fixture
passes the original segment, stopped pose, frozen progress and current
snapshot to the planner with the E fixture's 50 mm tracking reserve.
The executive receives the corners and rejoin distance. It checks the
remaining path on each new grid and goal transition, and the E0 sink
checks each candidate's swept arc. The C++ planner verifies the stopped
rejoin and continuation before the executive records the bypass.

The [checked message](../../Rover/src/rover_map_bridge/msg/CheckedCommand.msg)
now carries a 16-byte goal UUID. The [Spin adapter](../../Rover/src/rover_map_bridge/cpp/actions.cpp)
reads the executing action handle. Jazzy's FollowPath controller plugin
receives a path without the handle. A [test-only controller server](../../Rover/tests/navigation/f/controller_server.cpp)
exposes the executing goal through a [small interface](../../Rover/src/rover_map_bridge/include/rover_map_bridge/goal_source.hpp).
The controller checks the UUID before and after pursuit. A stock server
without that interface produces unbound FollowPath candidates, which are
ineligible for F. The fixture sends the executive's UUID in the actual
Nav2 request and compares it with the accepted handle. Native velocity
topics are remapped to isolated discard topics.

The [selector](../../Rover/src/rover_navigation/python/autonomous.py)
tracks map changes independently of pose updates. A changed grid withdraws
the grant before mirror agreement. The selector matches a candidate's
original pose stamp against a bounded history of paired odometry and TF
and checks the configured position and angular tolerances. The selector
still checks command ordering, source and lease independently. The fixture
runs a 10 ms steady timer and checks authorization at input events. It
pauses only executive work for the expiry case.

## Trial history

The first startup attempt collected pose evidence during server configuration
and encountered a gap. The fixture now begins observation after discovery
and collects a fresh stopped dwell. Subsequent runs hit the source watchdog
when commands arrived before the fixture's matching odometry. The fixture now
publishes odometry at the TF acquisition. A later Spin exposed floating-point
differences between equivalent poses. Matching now uses the existing TF
tolerances with the exact acquisition stamp.

Runs 7 and 8 passed the obstacle, expiry and rejoin cases. Run 9 exposed
an unavailable Python timer API in the installed Jazzy version. The fixture
now records steady callback times directly. Run 10 passed obstacle and
expiry but stopped during the final pivot. The pipeline reported stale
observation and the selector latched map expiry. That failure remains in
the evidence. The fixture now avoids duplicate full-grid serialization
between map and goal changes. The 250 ms authority and 300 ms evidence
budgets were retained.

## Disconnected results

Run 11 passed all three ROS cases in 75.70 seconds. The separate
navigation regression passed 309 tests. The map bridge and perception
regression passed 151 tests with zero errors, failures or skips, including
the original E action cases. The separate runs are recorded in
`run11.log`, `logic1.log`, `regression1.log` and `results.log`.
The Jazzy container was returned to stopped.

| Case | Recorded result |
| --- | --- |
| Rejoin | Four Spins and three FollowPath goals succeeded. The selector accepted 553 of 577 checked candidates presented to it. It rejected a replay from the first translation during a later FollowPath goal. |
| Obstacle | A map change withdrew motion 59.2 ms after injection. The executive detected the obstruction and requested zero at 112.3 ms. FollowPath aborted with code 106. The executive settled in BLOCKED with no further accepted command or bypass. |
| Executive paused | The map change withdrew motion 71.3 ms after the final renewal. The selector latched expiry and issued zero at 252.7 ms, 2.7 ms after the 250 ms deadline. One later candidate reached the selector and was rejected. |

The 0.997 m detour rejoined at estimated (0.71417, −0.03341) m.
Position error was 48.98 mm and absolute heading error was 0.019°
against 50 mm and 5° limits. The executive recorded the 0.75 m bypass
and prepared the next goal on the same segment. The case ended before
dispatching that continuation. The steady timer's median callback interval
was 12.68 ms and the maximum was 64.63 ms during rejoin, with a nominal
10 ms period. These intervals include executor scheduling. They do not
establish a guaranteed dispatch deadline.

## Reproduction

From the Jazzy container's Rover directory with the existing underlay.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=$(mktemp -d artifacts/navigation/f-ros-XXXXXXXX)
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_navigation rover_perception \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$out/install/local_setup.bash"
PYTHONPATH="$out/build/rover_perception:$PYTHONPATH" python3 -B -m pytest -p no:cacheprovider \
  -q --tb=short --basetemp "$out/actions" tests/navigation/f/test_executive_ros.py
```

The ROS test is registered in the perception package alongside the E action
tests. Each case records state changes, accepted candidates, output targets
and timer dispatch times in `f.json`, action results in `actions.json`,
synthetic pose samples in `samples.json` and grid changes in `sink.json`.
The preserved overlay and trial logs are under
`Rover/artifacts/navigation/f-ros-J5sjoHDa/`.

## Review boundary

This gate used real ROS messages and Nav2 actions with synthetic feedback
and a recording sink. The selector and executive ran in the same test
process. The expiry injection paused executive work while the selector
continued. There was no gateway, simulator or drivetrain connection.
Physical braking, separate-process supervision, manual resume and the
sensor-integrated D gate remain open.

The next review decision is whether to test a separate selector process
with actual executive termination, a full nominal continuation and
explicit resume after takeover, still using a disconnected sink.
