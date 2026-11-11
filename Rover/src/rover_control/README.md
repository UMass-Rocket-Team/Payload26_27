# Rover Command & Control MVP

Python generates requests; C++ owns validation, freshness, command limits, and
downstream publishing. Owner: rover C&C workstream. License: Proprietary.

```text
Python command_source (pygame keyboard OR YAML script)
    /rover/cmd_vel: geometry_msgs/msg/TwistStamped
C++ command_gateway (ROS-independent MotionLimiter)
    /diff_drive_controller/cmd_vel: geometry_msgs/msg/TwistStamped
Existing diff_drive_controller -> gz_ros2_control -> existing rover
```

There is no new wheel-kinematics implementation or ROS–Gazebo command bridge.
The existing controller owns wheel conversion. Exactly one source is selected
at startup. Do not run teleop or another source concurrently; there is no source
arbitration. Future Nav2 integration must use the request interface or an
explicit source selector. The gateway must remain the only downstream publisher.

## Source layout

Paths below are relative to `Rover/`, the workspace root:

| Path | Purpose |
| --- | --- |
| `src/rover_control/cpp/` | C++ gateway and ROS-independent motion limiter |
| `src/rover_control/python/` | Python source node and input strategies; imported as `rover_control` |
| `launch/cnc_sim_launch.py` | Complete simulation and C&C startup |
| `launch/rover_control/` | C&C-only launch |
| `launch/simulation/` | View-only Gazebo launch |
| `scripts/rover_control/` | Executable entry point for the source node |
| `config/rover_control/` | C&C ROS parameters and example maneuver |
| `config/drivetrain/` | Existing controller settings; `legacy_*` is an unused demo |
| `tests/rover_control/` | C++ and Python tests |

Build from `Rover/`. CMake registers `python/` as the `rover_control` Python
module and installs the shared launch/config files into the ROS package.
Installed commands such as `ros2 launch rover_control cnc_launch.py` retain
their names. Tests use the registered module from the build directory.

## Build and run

Use the ROS 2 Jazzy development container. Rebuild it for the added pygame
dependency, or install it into an existing container:

```bash
sudo apt-get update
sudo apt-get install python3-pygame python3-yaml
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Close earlier simulation sessions. From `Rover/`, launch the complete simulation
and C&C (this activates motion controllers):

```bash
ros2 launch ./launch/cnc_sim_launch.py
# Or select the scripted source:
ros2 launch ./launch/cnc_sim_launch.py input_mode:=scripted
```

The new launch includes the existing `view_rover_launch.py`, waits for the
controller manager, activates the joint-state broadcaster and drivetrain, then
starts C&C only after successful activation. Ctrl+C stops the launch. The existing
`scripts/start_rover.sh` and view-only workflow remain unchanged. Use the same
display preparation and environment as that workflow.

For an already-running rover with active controllers, start only C&C:

```bash
ros2 run rover_control cnc_console input_mode:=keyboard
ros2 run rover_control cnc_console input_mode:=scripted script_path:=/absolute/path/steps.yaml
```

Run only one of these commands at a time. To activate controllers after view-only
startup, first use:

```bash
ros2 run controller_manager spawner joint_state_broadcaster diff_drive_controller \
  --controller-manager /controller_manager --controller-manager-timeout 60
```

Standalone nodes require the parameter file, e.g. for diagnostics without Gazebo:

```bash
ros2 run rover_control command_gateway --ros-args \
  --params-file config/rover_control/cnc.yaml -p use_sim_time:=false
ros2 run rover_control command_source --ros-args \
  --params-file config/rover_control/cnc.yaml -p use_sim_time:=false
```

### Keyboard

Focus the pygame window and hold W/S for forward/reverse, A/D for left/right.
Diagonal combinations work; W+S cancel linear motion and A+D cancel yaw.
Release updates the request on the next source tick. Focus loss clears held
keys; refocusing requires a new press. Closing the window publishes a final zero
and stops publication; the node remains until launch shutdown. The gateway ramps
to zero. A GUI stall clears held/queued key events after `input_timeout_sec`;
event pumping and publishing share one thread, so the gateway timeout also
covers a blocked GUI. This uses real down/up events, not terminal key-repeat.

### Script

`config/rover_control/example_script.yaml` demonstrates forward, reverse, left/right turning,
and combined requests. Example format:

```yaml
steps:
  - {linear_mps: 0.0, angular_radps: 0.0, duration_sec: 1.0}
  - {linear_mps: 0.3, angular_radps: 0.0, duration_sec: 3.0}
  - {linear_mps: -0.3, angular_radps: 0.0, duration_sec: 3.0}
```

Durations are monotonic seconds spent requesting each target, including ramps;
they do not specify travel distance or steady physical velocity. Invalid or
unknown fields, nonfinite numbers, and nonpositive durations fail startup. After
the last step, zero requests continue at 20 Hz. An empty list requests zero.
The first source message is zero. With simulation time, scripts wait for an
initial nonzero `/clock`, then use monotonic scheduling even while Gazebo pauses.

## Configuration and precise behavior

`config/rover_control/cnc.yaml` is a ROS parameter file. Both launch files accept
`config:=/absolute/path/cnc.yaml`; `input_mode` and `script_path` launch arguments
override their source YAML fields. The standalone C&C launch also accepts
`use_sim_time:=false`. Parameters are startup-only; restart nodes after edits.

| Setting | Initial value |
| --- | --- |
| Linear velocity min/max | -0.30 / +0.30 m/s |
| Angular velocity min/max | -0.75 / +0.75 rad/s |
| Linear acceleration min/max | -0.30 / +0.30 m/s² |
| Angular acceleration min/max | -0.75 / +0.75 rad/s² |
| Source and gateway rates | 20 Hz each |
| Source timeout | 0.25 s |
| GUI input timeout | 0.25 s |
| Desired independent controller timeout | 0.50 s |
| Body frame | `base_link` |

Each velocity/acceleration bound is signed and supports asymmetry. Bounds must
be finite and satisfy `min < 0 < max`. Rates/timeouts must be finite and positive;
the gateway period must be shorter than the desired controller timeout. Keep
the source period below `source_timeout_sec`. Keep source/gateway frame names
and keyboard target bounds consistent. The gateway always enforces its own
bounds, regardless of source configuration.

`downstream_topic` is configurable. `downstream_type` currently accepts only
`geometry_msgs/msg/TwistStamped`, the interface verified for this drivetrain;
unsupported types fail startup. A future different drivetrain needs an adapter
in the gateway only. The existing configuration has a ±0.3 m/s linear limit,
±1.0 rad/s angular limit and `cmd_vel_timeout: 0.5`. Update and validate controller
settings too if changing the gateway envelope. `controller_timeout_sec` declares
the desired setting; it neither sets the controller parameter nor substitutes
for its watchdog. The simulation still uses the original controller YAML.

All six twist values must be finite. Nonzero unsupported axes, wrong/empty
frames, zero/malformed stamps, and stamps more than one source timeout into the
past or future are rejected. Invalid traffic immediately selects a zero target
and never refreshes freshness. Valid out-of-range velocities are clamped.
Stamp plausibility uses ROS time; liveness uses monotonic receipt time. A ROS
clock rewind invalidates the cached request. Source and gateway timers use
steady time and keep running when simulation time pauses.

The output starts at zero. First tick and nonpositive elapsed time produce no
increment; a monotonic rewind invalidates the request. Each subsequent tick
independently clamps linear/angular delta to the signed acceleration bounds
times actual elapsed time, capped at two nominal periods (0.10 s by default).
This intentionally slows catch-up after a scheduler stall. Source expiry selects
zero and continues publishing the deceleration ramp. Timeout/recovery logs occur
once per transition. The limiter state is commanded output, not sensed velocity.

At +0.30 m/s a stop request needs about 1 s of command deceleration. Source loss
adds approximately 0.25 s before that begins. Healthy ramp publishing prevents
the downstream watchdog from expiring. Gateway loss is covered independently by
the controller timeout, **in simulation time**: paused Gazebo cannot demonstrate
a wall-clock watchdog. These are command limits, not proof of physical braking,
traction, acceleration, or hardware emergency-stop performance.

## Console-only event logging

C++ gateway events use native `rclcpp`; Python source events use `rclpy`.
The source reports its active mode once on startup (changing modes requires a
restart). The gateway reports startup and each transition into a controlled stop,
including whether zero input, invalid input, source timeout, or ROS time reset
caused it. These are commanded stops, not confirmation of physical braking.

Timeout warnings occur once after a previously valid source becomes stale, even
if invalid messages keep arriving. Valid input rearms timeout reporting. Invalid
commands produce one ERROR per distinct reason until valid input resumes.
Clamping warnings include requested and limited linear/angular speeds and units.
Identical violations are suppressed; a change of at least 0.01 SI units can be
reported at most once per second while a violation persists. An in-range request
rearms its axis immediately. Invalid configuration logs an ERROR and exits.
There are no periodic status or per-command logs.

Both executables disable the external ROS file sink and `/rosout` before ROS
initialization, including when run directly. Their console output remains enabled.
Both launch nodes use `output="screen"`. For a C&C-only run without any ROS log
files, use the dedicated launcher against an already active drivetrain:

```bash
ros2 run rover_control cnc_console input_mode:=keyboard
# Standard ROS severity selection, forwarded to both nodes:
ros2 run rover_control cnc_console input_mode:=keyboard log_level:=warn
```

`ros2 launch` itself opens `launch.log` before loading a launch file. Therefore
running `ros2 launch rover_control cnc_launch.py` directly cannot meet the
zero-file policy. `cnc_console` installs a standard null handler through launch's
handler-factory hook before creating its launch service. It does not redirect
`ROS_LOG_DIR`, create a log file, or alter other applications' logging settings.
The launch description remains available for inclusion in the full simulation.

The full `cnc_sim_launch.py` still permits launcher, Gazebo, and controller logs;
its two C&C nodes have their own file sinks disabled. The full launch can capture
console messages in its own log. This is outside the C&C-only zero-file scope.
For direct executables, standard `--ros-args --log-level warn` controls verbosity.
For the full simulation, use `log_level:=warn` to control the C&C nodes only.

## Tests and runtime acceptance checks

```bash
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

The suite includes C++ gtests, Python input/configuration and pygame event tests,
and real ROS DDS tests of the compiled gateway and Python scripted executable.
ROS tests use domains 173 and 175; keep those domains free during testing.
Pygame tests use SDL's dummy display with injected events; they do not certify
the team's desktop keyboard/display path.

With the full C&C simulation running, inspect:

```bash
ros2 control list_controllers
ros2 topic info /rover/cmd_vel --verbose
ros2 topic info /diff_drive_controller/cmd_vel --verbose
ros2 param get /diff_drive_controller cmd_vel_timeout
ros2 topic echo /joint_states
gz model -m tracked_rover -p
```

Expect active `joint_state_broadcaster` and `diff_drive_controller`, one Python
source on the request topic, and exactly one gateway on the downstream topic.
The inspected controller subscriber is best-effort/volatile; the gateway
publisher is reliable/volatile (compatible). Both C&C endpoints use depth 1 to
avoid retaining a long command backlog; DDS CLI reports endpoint depth UNKNOWN.

Manual desktop acceptance still requires: press/release W, S, A, D; hold W+A,
W+D, S+A, S+D; opposite keys; switch focus while moving; close the window; and
verify bounded ramps in the downstream topic and expected Gazebo directions.
Capture commands with:

```bash
ros2 bag record /rover/cmd_vel /diff_drive_controller/cmd_vel /joint_states /clock
```

For loss tests, identify each exact process PID from launch output. While moving,
send `kill -STOP SOURCE_PID` from another terminal; confirm the gateway begins
decelerating near 0.25 s after the last request and keeps publishing until zero.
Resume with `kill -CONT SOURCE_PID` (keyboard needs a fresh press after a stall).
Then, while moving again, send `kill -STOP GATEWAY_PID`; confirm driven roller
velocities stop near 0.5 simulation seconds after the last gateway output.
Resume or stop the launch afterward. Do these only in simulation. Restart the
launch twice and check there are no duplicate nodes or unexpected startup motion.

See [validation report](../../../docs/rover_docs/cnc_validation.md) for observed
results and remaining checks. The current tracked roller approximation and
unchanged model limitations still apply.
