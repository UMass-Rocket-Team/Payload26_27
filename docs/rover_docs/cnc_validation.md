# C&C MVP implementation and validation — November 10, 2026

## Repository and architecture findings

- `Rover/` is the colcon workspace; `src/` initially had no packages, manifests,
  C&C logic, or tests. No `rover_description` or `rover_sim` packages were added.
- Existing `view_rover_launch.py` expands the source Xacro, runs Gazebo, publishes
  robot state, bridges `/clock`, and spawns the rover. It does not activate the
  drivetrain. The new `cnc_sim_launch.py` includes it unchanged and activates
  controllers before starting C&C.
- The current model is a small tracked visual approximation with two driven
  front rollers and two passive rear rollers. The handoff's four-wheel project
  description does not imply four independently controlled joints. Existing
  geometry, URDF, world, drivetrain YAML and view-only startup were preserved.
- `gz_ros2_control/GazeboSimSystem` implements joint interfaces;
  `diff_drive_controller/DiffDriveController` owns body-to-wheel kinematics.
  `Rover/config/drivetrain/tracked_rover_controllers.yaml` is the actual configuration.
  `Rover/config/drivetrain/legacy_diff_drive_controller.yaml` is an unused older demo configuration.
- Runtime inspection confirmed `/controller_manager`, active
  `joint_state_broadcaster` and `diff_drive_controller`, body frame `base_link`,
  and `/diff_drive_controller/cmd_vel` with `geometry_msgs/msg/TwistStamped`.
  The controller subscriber is best-effort/volatile; the gateway's
  reliable/volatile publisher is compatible. Exactly one publisher and one
  subscriber were observed on each command topic in normal bringup.
- The existing controller reports `cmd_vel_timeout = 0.5`; it uses ROS simulation
  time. No command conversion or new command bridge is required. This also
  agrees with the [Jazzy controller migration documentation](https://control.ros.org/jazzy/doc/ros2_controllers/doc/migration.html).

The user approved a Python source (pygame and scripted inputs) with C++ gateway
and ROS-independent C++ core, in one `ament_cmake`/`ament_cmake_python` package.
This is the agreed language adjustment to the handoff's Python suggestion.
Pygame, separate motion bringup, and Proprietary package metadata were approved.

## Checks actually run

The host has no ROS installation. Validation used an isolated container from the
existing ARM64 Jazzy development image, with the workspace mounted and the new
pygame dependency installed. Build/install outputs went to `/tmp` in that
container. Source files remained in the workspace. Commands were:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rover_control --symlink-install \
  --build-base /tmp/cnc-build --install-base /tmp/cnc-install
source /tmp/cnc-install/setup.bash
colcon test --packages-select rover_control \
  --build-base /tmp/cnc-build --install-base /tmp/cnc-install
colcon test-result --test-result-base /tmp/cnc-build --verbose
```

- Build passed with the C++17 compiler and warning flags enabled.
- Five C++ gtests passed: independent bounds/ramping/reversal, timeout and
  recovery, invalid requests, asymmetric bounds/conservative elapsed time,
  invalid configuration.
- Twelve Python tests passed: script progression/parsing/final stop, invalid
  values/durations, keyboard combinations/releases/opposites, shipped config,
  and pygame down/up/focus-loss/repeat/close handling with SDL dummy display.
- Five ROS integration cases passed: compiled gateway over real DDS, real Python
  scripted source including final zero and clean SIGINT shutdown, and three
  invalid-startup-parameter cases. Gateway tests measured adjacent command
  increments, clamping, source expiry/recovery, unsupported-axis rejection, and
  continued ramp publishing.
- Colcon reports **25 tests, 0 errors, 0 failures, 0 skipped** (22 individual
  cases plus three CTest suite wrappers) for the full run. After the shutdown
  fix, the focused ROS rerun also passed; its result summary reports 23 because
  only one CTest wrapper was rerun, retaining the 22 individual case results.
- The installed source executable and both launch argument interfaces were
  exercised. C++ files were formatted with the repository's clang-format rules.

The first build exposed an integration-test environment variable issue, and the
installed source initially lacked its executable bit; both were corrected.
A simulation shutdown exposed double-SIGINT interruption of Python cleanup;
the source now ignores additional SIGINT during cleanup and has a regression
assertion for clean shutdown. Early Gazebo probes were retried after allowing
sufficient DDS discovery time; failed probes were not counted as passing checks.

## Gazebo measurements

The actual new `cnc_sim_launch.py` was run headlessly by placing a temporary
`gz` wrapper ahead of PATH that adds `-s` to `gz sim`. This bypassed only GUI
rendering, without editing the existing simulation launch or model. Scripted
bringup successfully activated both controllers and ran the supplied maneuver.

For controlled motion measurements, the source process was killed and replaced
by one test request publisher. The gateway remained the only downstream command
publisher. A temporary pose bridge provided Gazebo scene poses; the rover pose
entry was checked against `gz model -m tracked_rover -p`. Displacements below
are projected along the starting body direction, measured over approximately
2.3 seconds of each request, including ramp-up. Each case was separated by a
zero request and a stop interval.

| Request | Observed displacement / yaw change |
| --- | --- |
| +0.30 m/s forward | +0.537 m |
| -0.30 m/s reverse | -0.538 m |
| +0.75 rad/s left | +1.109 rad |
| -0.75 rad/s right | -1.113 rad |
| +0.15 m/s, +0.40 rad/s combined | +0.303 m forward projection, +0.663 rad |

The gateway reached the requested bounded outputs and returned to zero after
each stop request. These physical measurements reflect the existing skid/roller
simulation, not ideal wheel odometry or physical-acceleration guarantees.

- **Source loss:** stopping valid requests while the gateway remained active
  started command deceleration after approximately **0.261 wall-clock seconds**;
  output then reached zero while publishing continued.
- **Gateway crash:** SIGKILL while moving at a +0.30 m/s command stopped both
  driven rollers **0.512 simulation seconds after the last gateway stamp**.
  Joint-state velocity magnitudes fell below 0.01 rad/s and subsequently to
  numerical zero. The source test publisher continued requesting motion, so
  this exercised the independent drivetrain watchdog.
- **Keyboard-mode restart:** SDL dummy display produced zero downstream commands,
  exactly one publisher on each command topic, and ground-truth pose
  `(0, 0, 0.0275 m)` with zero yaw. There was no unintended startup movement.
  A final restart after the cleanup fix verified 50 consecutive zero outputs,
  one publisher per command topic, and clean exit of the launch and Python source.

Local logs, probe scripts, numeric measurements, and test-result summary are in
ignored `Rover/artifacts/cnc-validation/`. Probe scripts are session-specific
instrumentation, not general-purpose commands (one uses the isolated test PIDs).
Use the package README's procedures for repeatable team acceptance checks.

## Remaining verification and limitations

- The real desktop display path and human-held keyboard combinations, releases,
  and focus changes still need the manual checks in the
  [package README](../../Rover/src/rover_control/README.md). Automated SDL event
  tests and dummy-display startup do not certify physical keyboard interaction.
- GUI rendering was not retested. Gazebo dynamics and drivetrain behavior were
  checked headlessly. No hardware tests or hardware safety claims are made.
- During initial clock synchronization/load, invalid/stale stamps and controller
  timeout warnings were observed; zero output was retained. The 20 Hz timers are
  not hard real-time guarantees. The independent timeout is simulation-time
  based, not a wall-clock stop guarantee while simulation is paused.
- No source arbitration was added. Operators must avoid parallel teleop/source
  launches. Changing velocity envelopes or timeouts requires checking the
  independently configured controller limits too.
- Source script timing continues in monotonic time during simulation pauses.
  A pause can therefore consume script steps without physical travel. Restart
  the script after a pause if reproducible maneuvers are required.

## Workspace layout update — November 10, 2026

Launches, scripts, configuration, and tests now each have one directory directly
under `Rover/`, with component subfolders. The control package contains only
its build/manifest files, README, `cpp/`, and `python/`. CMake installs shared
resources from the workspace directories and registers `python/` under the
unchanged import name `rover_control`.

The model's controller-config reference, launch includes, shell-script root
discovery, devcontainer hooks, editor import paths, test paths, and documentation
were updated. Model geometry and controller settings did not change. The unused
demo YAML is retained as `config/drivetrain/legacy_diff_drive_controller.yaml`.
The implementation handoff retains its original suggested layout as a historical
specification. Keep the complete `Rover/` tree together when building.

Checks repeated after the move:

- Fresh symlink build and full test suite in `/tmp/cnc-layout-build` and
  `/tmp/cnc-layout-install`: **25 reported tests, zero errors/failures/skips**
  (22 individual cases and three suite wrappers). Tests passed without sourcing
  the new install first, checking that the build provides the Python import path.
- Incremental rebuild in the previous `/tmp/cnc-build` and `/tmp/cnc-install`:
  passed; Python imports and installed launch defaults resolved correctly.
- Full headless keyboard-mode simulation: controllers activated, one publisher
  on each command topic, 50 consecutive zero outputs, and clean shutdown.
- Full headless scripted simulation: all five nonzero maneuver requests from
  the installed example were observed, joint feedback confirmed moving wheels,
  the gateway ramp finished at zero, and shutdown completed cleanly.
- Relocated `scripts/environment/verify_environment.sh`: all checks passed,
  including workspace paths and ROS talker/listener communication.
- Python compilation, shell syntax, JSON parsing, local documentation links,
  and `git diff --check`: passed.

New session logs are in ignored `Rover/artifacts/cnc-validation/`, including
`layout-scripted.log`, `layout-environment.log`, and `restart-final.log`.
Live desktop keyboard interaction and GUI rendering remain manual checks.

## Event logging and C&C-only persistence (2026-11-10)

The gateway retains C++ motion handling and uses native `rclcpp` logging; the
Python source uses `rclpy`. Motion equations, message interfaces, drivetrain,
URDF, and Gazebo configuration are unchanged.

Changes are in:

- `Rover/src/rover_control/cpp/command_gateway.cpp`: event detection, deduplication,
  native logging, and disabling file/rosout sinks before initialization.
- `Rover/src/rover_control/cpp/motion.hpp`: configuration errors identify the
  invalid velocity or acceleration bounds; control behavior is unchanged.
- `Rover/src/rover_control/python/command_source.py`: active-source and
  configuration-error events, plus console-only ROS initialization.
- `Rover/src/rover_control/python/console_launch.py` and
  `Rover/scripts/rover_control/cnc_console`: dedicated C&C-only launcher using
  launch's null-handler hook before any launch logger is initialized.
- `Rover/launch/rover_control/cnc_launch.py`, `Rover/launch/cnc_sim_launch.py`, and
  `Rover/src/rover_control/CMakeLists.txt`: severity forwarding and installation.
- `Rover/tests/rover_control/test_ros.py` and package README: regression coverage
  and the console-only startup procedure.

Events cover startup, active source, controlled stops, source timeouts, linear
and angular clamping, invalid commands, and configuration failures. Stops and
source timeouts log once per transition. Each invalid reason logs once until
valid input resumes. Identical clamp warnings are suppressed; changed violations
use a 0.01 SI-unit threshold and a one-second throttle while continuously out of
bounds. Returning in range rearms that axis's warning.

The C&C-only command is `ros2 run rover_control cnc_console`. Calling the launch
file directly with `ros2 launch` still permits the CLI's own `launch.log`, created
before it reads the file. Full simulation launcher/Gazebo/controller logging is
outside the console-only scope; its launcher can capture C&C console output.
No environment-wide logging setting is changed and no custom log file is added.

The active source is selected at startup; there is no runtime source switching
to observe. Stop events describe commanded deceleration, not measured stopping.
A source that has never delivered a valid command does not produce a healthy-to-
timeout transition. Invalid traffic still logs errors and cannot refresh valid
receipt tracking. Live desktop keyboard/Gazebo rendering were not revalidated
for this logging-only change.

Validation: the isolated ROS Jazzy container build passed. The complete suite
passed **34 individual cases** (5 C++ motion tests, 12 Python input tests, and
17 ROS integration/configuration/persistence cases), with zero failures.
Persistence tests ran direct executables and the installed `ros2 run` launcher,
using an isolated HOME and an existing sentinel log. They verified no new files
and no changes to existing file contents or modification times. Configuration
failure tests also verified that an initially absent log directory stayed absent.
Keyboard mode used SDL's dummy display. Severity filtering, source-mode argument
forwarding, terminal-style process-group shutdown, event counts, timeout rearming,
and rejection of invalid traffic were exercised. Two upstream pygame/setuptools
`pkg_resources` deprecation warnings remain; no test failed. Build/test tooling
produces its own reports, independently of the runtime logging policy.
