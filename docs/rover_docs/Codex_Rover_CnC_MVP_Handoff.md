# Codex Implementation Handoff — Rover Command & Control MVP

**Project:** UMass Rocketry four-wheel skid-steer rover  
**Status:** Architecture agreed; implementation not yet started in this handoff  
**Primary environment:** ROS 2 Jazzy, Ubuntu 24.04, Gazebo Sim; team may use an ARM64 Ubuntu devcontainer/VM  
**Existing asset:** A rover already drives in Gazebo. Preserve its working simulation and URDF.  
**Objective:** Add modular command-and-control (C&C) software that drives the *existing* simulated rover via keyboard and scripted velocity requests, without binding high-level command generation to its current drivetrain implementation.

> **Instructions to Codex:** Inspect the repository and running integration before editing. Implement the smallest maintainable working solution described below. Do not assume `diff_drive_controller`, `ros2_control`, or any particular Gazebo plugin is already used. Do not rewrite the existing rover model just to fit the proposed architecture. If a required independent drivetrain timeout cannot be established, explicitly document the gap; do not claim the fallback is verified.

## 1. Context, scope, and precedence

This handoff incorporates the finalized decisions from the C&C architecture discussion and supersedes conflicting details in the earlier *Rover Software Development Roadmap v0.3*. In particular, the older roadmap's 10 Hz publisher, direct publishing to `/diff_drive_controller/cmd_vel`, assumed drivetrain controller, and 0.5 rad/s nominal turn speed are **not** the final C&C specification.

**In scope:** Two ROS 2 nodes, keyboard and scripted request generation, a standard internal command topic, generic validation and velocity/acceleration limiting, controlled deceleration, input freshness detection, integration with the existing Gazebo drivetrain, configurable limits, unit/integration tests, and clear run instructions.

**Out of scope:** SLAM, LiDAR/IMU integration, localization, Nav2 itself, mission exploration, terrain perception, MCU firmware, real hardware actuation, complete emergency-stop hardware architecture, telemetry, and a URDF rewrite. A future Nav2 source is an interface design consideration, not something to implement now.

## 2. Agreed architecture

```text
         +-------------------------+
         | Command Source ROS node |
         |                         |
         |  KeyboardInput  OR      |
         |  ScriptedInput          |
         |  (select at startup)    |
         +------------+------------+
                      |
              geometry_msgs/msg/TwistStamped
                 /rover/cmd_vel
                      |
                      v
         +-------------------------+
         | C&C Gateway ROS node    |
         | - source freshness      |
         | - finite/value checks   |
         | - velocity bounds       |
         | - acceleration limiting |
         | - controlled stopping   |
         +------------+------------+
                      |
              drivetrain-specific
             topic/type (INSPECT)
                      |
                      v
         +-------------------------+
         | EXISTING drivetrain     |
         | controller / sim plugin |
         +------------+------------+
                      |
                      v
             Existing Gazebo rover
```

**Two nodes, not two repositories.** Prefer to implement both executables within a single `rover_control` ROS package. `rover_description` and `rover_sim` remain separate packages where they already exist. Reuse current workspace conventions and avoid duplicate packages.

**Command source node:** one active input strategy at a time: keyboard **or** scripted. Each strategy produces body-frame desired linear and angular velocities, using small ROS-independent Python value types where practical. The source node stamps and publishes `TwistStamped` to `/rover/cmd_vel` at 20 Hz, even when a key remains held or the requested target stays constant. On release/step completion it publishes a **zero target**; that does *not* mean the gateway immediately outputs zero. No simultaneous keyboard/script arbitration required in MVP.

**Gateway node:** sole owner/publisher of the *downstream* motion-command interface. It subscribes to `/rover/cmd_vel`; validates and clamps motion requests; retains latest **commanded** output and request freshness; computes acceleration-bounded next commands each cycle; stamps and publishes downstream at 20 Hz while operational, including while ramping down after a source timeout. No physical velocity feedback is necessary for the MVP. Keep the update/limiting function ROS-independent and unit-testable.

**Future Nav2:** Later, a Nav2 source can feed the same request interface (or an explicit selector can choose among separate source topics). Do not let multiple uncontrolled publishers fight on `/rover/cmd_vel`; MVP selects exactly one source at startup. Do not implement arbitration now.

## 3. Motion request contract

- **Internal topic:** `/rover/cmd_vel`.
- **Message:** `geometry_msgs/msg/TwistStamped`.
- **Header:** ROS-compatible timestamp; body frame `base_link` unless existing robot frame naming requires a documented configurable alternative.
- **Motion:** `twist.linear.x` in m/s, positive forward and negative reverse; `twist.angular.z` in rad/s, positive CCW/left and negative CW/right.
- **Unused components:** `linear.y`, `linear.z`, `angular.x`, `angular.y` remain zero; gateway should reject/handle unsupported nonzero components explicitly and document behavior.
- **Downstream:** DO NOT assume `/diff_drive_controller/cmd_vel` or a `TwistStamped` subscription until inspected. Adapt only the gateway's downstream interface as necessary (ROS topic, ROS–Gazebo bridge, or existing API). Avoid coupling input sources to the downstream choice.

Suggested ROS-independent data types (adapt to the repo's idioms):

```python
@dataclass(frozen=True)
class MotionCommand:
    linear_mps: float
    angular_radps: float

@dataclass(frozen=True)
class TimedCommand:
    motion: MotionCommand
    duration_sec: float
```

## 4. Agreed MVP parameters — configurable, not scattered literals

Provide a well-documented YAML configuration parsed as actual ROS 2 parameters (using the repo's existing parameter pattern). Code defaults may live in one central place; no repeated magic numbers.

| Parameter | Initial value | Units |
|---|---:|---|
| linear velocity min / max | -0.30 / +0.30 | m/s |
| angular velocity min / max | -0.75 / +0.75 | rad/s |
| linear acceleration min / max | -0.30 / +0.30 | m/s² |
| angular acceleration min / max | -0.75 / +0.75 | rad/s² |
| source publish rate | 20 | Hz |
| gateway publish rate | 20 | Hz |
| source timeout | 0.25 | s |
| desired drivetrain timeout | 0.50 | s, only if supported |

Use **signed min/max bounds** for both velocities and accelerations, not just a positive maximum. Validate at startup: finite parameters; `min < 0 < max` for current symmetric defaults; positive publish frequency/timeouts; sensible ordering and compatible downstream settings. Design underlying limiter to support asymmetric signed bounds when the parameters are changed later.

Suggested YAML *semantics*, not necessarily verbatim ROS parameter-file syntax:

```yaml
motion_limits:
  linear_velocity: {min: -0.30, max: 0.30}
  angular_velocity: {min: -0.75, max: 0.75}
  linear_acceleration: {min: -0.30, max: 0.30}
  angular_acceleration: {min: -0.75, max: 0.75}
command:
  publish_rate_hz: 20.0
  source_timeout_sec: 0.25
  controller_timeout_sec: 0.50
```

Note: `controller_timeout_sec` is a **desired configuration of the existing drivetrain**, not a gateway-side substitute for a real downstream watchdog.

## 5. Exact gateway behavior

**Every gateway cycle** (nominal 50 ms):

1. Determine whether a **new, valid** source request arrived within the last 0.25 s, using a monotonic clock for liveness (not wall-clock/ROS simulation-time jumps). The message stamp may be checked for plausibility as appropriate, but receipt freshness must not be prolonged by reusing cached input.
2. If fresh, use the most recent requested linear/angular velocities as the targets. If stale, set both **targets** to zero and report a source-timeout state once per transition (no log spam).
3. Reject NaN/infinite or malformed input, avoid refreshing liveness on rejected messages, and fail toward a zero target if input becomes unusable. Clamp valid target velocities to configured signed limits. Do not silently accept nonzero unsupported axes.
4. Independently approach each target from the last **published command**, using signed acceleration bounds and actual elapsed time `dt`:

   ```python
   desired_delta = target - previous
   bounded_delta = clamp(desired_delta, accel_min * dt, accel_max * dt)
   next_command = clamp(previous + bounded_delta, velocity_min, velocity_max)
   ```

   Handle first tick, nonpositive elapsed time, unexpectedly long scheduler delays and clock changes conservatively; do not generate an unbounded one-tick velocity jump after a pause. Document any bounded-dt policy.
5. Publish the calculated output through the verified drivetrain interface and retain that output for the next cycle. If the source has timed out, **continue publishing a controlled ramp toward zero** rather than retaining the last nonzero output forever.
6. Initialize the output state at `(0, 0)`; avoid injecting motion during startup or changing modes.

**Behavioral examples:**

- W press: target +0.30 m/s; linear output increases by at most +0.015 m/s per nominal tick. About 1 s from zero to +0.30 m/s.
- W release: target zero; linear output decreases at most 0.015 m/s per nominal tick until zero.
- W -> S: smooth signed transition through zero, then toward -0.30 m/s.
- A press: target +0.75 rad/s; angular output increases by up to +0.0375 rad/s per nominal tick. About 1 s from zero to +0.75 rad/s.
- W+D: linear and angular components ramp simultaneously and independently, subject to their limits.
- Source crash: 0.25 s after last **valid** received request, gateway **starts** bounded deceleration toward zero. The rover is not guaranteed physically stationary at 0.25 s.
- Gateway crash: it stops publishing; an independently configured drivetrain/MCU timeout should eventually stop motion if supported. Validate rather than presume behavior.

**Critical distinction:** Last gateway output is a *command*, not a measurement of vehicle velocity. This MVP enforces command slew rate; it cannot prove physical acceleration, traction, braking, or emergency-stop performance. Never claim these limits alone make hardware operation safe.

**Timeout interaction:** At 0.30 m/s, normal command deceleration to zero at 0.30 m/s² takes ~1 s after it starts. While the gateway is healthy and publishing the ramp, a 0.50 s downstream watchdog does **not** trip. The drivetrain timeout only covers loss of fresh **gateway output**, not loss of the upstream keyboard/script source. Set timeout and publish rate consistently with the actual controller and simulation clock behavior.

## 6. Input source behavior

### Keyboard mode

- Keys: W = forward, S = reverse, A = left/positive yaw, D = right/negative yaw.
- Concurrent W+A, W+D, S+A, S+D should combine nonzero linear and angular requests.
- On release of a movement key, update the corresponding target without waiting for controller timeout; no keys = `(0, 0)`.
- Handle opposite held keys deterministically (e.g. W+S cancel linear; A+D cancel angular); document convention.
- **Do not rely on a plain terminal's key-repeat as proof of key release.** Inspect the development environment (VS Code devcontainer / VM) and choose an input mechanism able to reliably track down/up events. If a terminal-only implementation cannot reliably detect key releases, use a small suitable key-event UI or another clearly documented solution; avoid presenting an unreliable solution as compliant. Preserve practical use inside the team's development environment. Avoid adding a large GUI framework without justification.
- Publish refreshed requests at 20 Hz even while a key stays held. On losing keyboard focus or input reliability, prefer zero target and/or stop source publication so the gateway timeout initiates deceleration.

### Scripted mode

- Read a simple configurable list of `TimedCommand` steps (velocity targets and duration in seconds), preferably YAML or another existing project convention.
- Publish each step's desired velocity at 20 Hz for its duration, transitioning to the next requested target without bypassing gateway acceleration limits.
- End with a zero target and allow the gateway to ramp down. Important: **duration refers to time spent requesting that target**, not guaranteed travel distance or duration at target physical velocity.
- Use monotonic elapsed time to schedule steps. Provide a documented example demonstrating forward, reverse, and turning.
- Startup chooses one active source; do not create a second active command publisher or a full source-arbitration service yet.

## 7. Repository reconnaissance — Codex must do this first

Before editing, inspect and report briefly:

1. Workspace structure and existing `rover_control`, `rover_description`, and `rover_sim` packages; build system, package manifests, config conventions, test framework, devcontainer/launch workflow.
2. How the existing Gazebo rover is actually driven: launch files, URDF/Xacro/SDF, Gazebo plugins, `ros2_control` configuration, ROS–Gazebo bridges, executable nodes, and demonstrated command interface.
3. Actual active drivetrain topic/service, full namespace, message type and QoS; whether a body `TwistStamped` can be consumed directly; whether conversion/bridging is needed.
4. Which controller, if any, owns wheel kinematics, and whether controller command timeout exists. Verify via source/config and runtime where possible; if `ros2 control list_controllers` is inapplicable, inspect Gazebo-native integration instead.
5. Any existing C&C code to reuse. Avoid duplicate logic and package names.

**Do not** assume there are three packages already, a particular controller, a particular wheel separation, or that an old roadmap snippet is authoritative. **Do not modify URDF** unless a concrete interface defect forces a minimal, documented correction and the change is necessary to meet the MVP acceptance criteria. Prefer a configuration/remap/bridge change where appropriate.

If the simulation cannot be launched in Codex's environment, still inspect the repository and implement what is verifiable; clearly distinguish static inspection from runtime verification and report exact commands the team must run. Do not invent passing Gazebo tests.

## 8. Suggested implementation organization (adapt, don't force)

```text
rover_ws/src/
  rover_control/                      # NEW or existing; Python ROS package
    rover_control/
      motion_command.py              # small ROS-independent types
      motion_limiter.py              # pure velocity/acceleration limiter
      keyboard_input.py              # interchangeable source strategy
      scripted_input.py              # interchangeable source strategy
      command_source_node.py         # source ROS node
      command_gateway_node.py        # gateway ROS node
      drivetrain_adapter.py          # only if inspected drivetrain requires it
    config/
      cnc.yaml                        # ROS parameters and documented limits
      example_script.yaml
    launch/
      cnc.launch.py                   # source mode and C&C bringup
    test/
      test_motion_limiter.py
      test_command_sources.py
      test_gateway_behavior.py
    package.xml
    setup.py / setup.cfg as appropriate
  rover_description/                  # existing; leave URDF unchanged
  rover_sim/                          # existing; integrate launch minimally
```

Avoid abstractions that don't have a concrete need. A simple function or class for the limiter is sufficient; do not create a plugin framework, hierarchy of abstract base classes, new custom ROS messages, or mission/navigation code.

**ROS parameters:** Expose at least limits, timeouts, rates, selected input mode and downstream topic/type adapter choices in documented configuration. Keep source/gateway settings names clear, and preserve use of `use_sim_time` if the existing simulation needs it; do not use ROS sim time alone for watchdog liveness.

## 9. Testing expectations

### Pure unit tests (no Gazebo required)

- Linear and angular acceleration/deceleration within min/max bounds, including negative motion.
- Forward -> reverse crosses zero while respecting signed acceleration bounds.
- Combined linear and angular inputs stay independently bounded.
- Saturation/clamping of out-of-range targets; validation rejects NaN and infinity and unsupported axes.
- Source timeout switches targets to zero and continues a bounded ramp down; valid messages restore desired target.
- Invalid inputs do not refresh source freshness.
- First cycle, zero/negative `dt`, significant callback delay and initial zero command.
- Script step progression, final zero target, opposite keyboard key handling and release.
- Configuration parsing/defaults and invalid parameter rejection.

### ROS integration / Gazebo tests

- Confirm exactly one intended publisher feeds the verified drivetrain command interface.
- Confirm `/rover/cmd_vel` has the agreed message type and commands use correct directions/units.
- Drive forward, backward, yaw left/right, combined linear+yaw, and repeatable script maneuvers with the existing rover.
- Capture published commands to show adjacent increments respect acceleration bounds (allow small timer jitter tolerances based on actual `dt`).
- Release movement key: gateway ramps down to zero; script completion does likewise.
- Kill/stop source node while gateway remains alive: after 0.25 s of stale input, gateway targets zero and ramps down.
- Kill/stop gateway while rover is moving: check whether the *existing* drivetrain stops following ~0.50 s without output; record the actual observed behavior and limitation if unsupported.
- No unintended movement at startup; restart nodes cleanly.
- Run standard build/tests (`colcon build`, `colcon test`, `colcon test-result`) and repository linting if configured.

## 10. Definition of done

- [ ] Code builds in the project's ROS 2 Jazzy environment and passes relevant unit tests.
- [ ] Existing Gazebo rover/URDF/working drivetrain preserved except justified minimal changes.
- [ ] Two ROS 2 nodes implemented and launchable: source and gateway.
- [ ] Exactly one selectable source mode (keyboard or scripted) active at a time.
- [ ] Source publishes `TwistStamped` on `/rover/cmd_vel` at nominal 20 Hz.
- [ ] Gateway integrates with the **actual inspected** drivetrain interface; no assumed controller.
- [ ] Configurable signed linear/angular velocity and acceleration limits applied at the gateway.
- [ ] Controlled acceleration, reversal, and normal deceleration verified.
- [ ] Source timeout (0.25 s) initiates controlled ramp down and does not preserve indefinite stale motion.
- [ ] Downstream 0.50 s timeout independently tested if supported; unsupported behavior is clearly reported, not concealed.
- [ ] Keyboard diagonal combinations and reliable key-release behavior demonstrated.
- [ ] Scripted maneuver completes and requests a final stop.
- [ ] README describes architecture, config, dependency installation, launch commands, keyboard instructions, script format, test procedure, and known limitations.
- [ ] Final Codex summary lists files modified, inspections/findings, tests actually run and outcomes, and remaining blockers.

## 11. Required Codex execution order

1. **Inspect & report** the actual existing drivetrain and repository structure. Identify integration risks.
2. **Implement** pure motion types/limiting logic and unit tests first.
3. **Implement** source node and keyboard/script strategies. Ensure robust key handling and source freshness.
4. **Implement** gateway node with signed limits, timers and timeout behavior; isolate any needed drivetrain adapter.
5. **Integrate** minimally with existing Gazebo launch/config, preserving the rover model.
6. **Verify** by unit tests and, if runtime is available, end-to-end driving and failure tests.
7. **Document** exact usage, controller discovery, observed behavior and gaps.

Codex may choose idiomatic filenames and exact packaging to match the existing repo, but **must preserve the architecture and behaviors above**. If existing constraints make an agreed behavior impossible, stop short of a misleading workaround: explain the technical conflict and propose the smallest alternative.

## 12. Copy/paste task instruction to Codex

> Implement the **Rover Command & Control MVP** in this repository using this handoff as the authoritative specification. First inspect the existing Gazebo drivetrain and ROS workspace; do not assume `diff_drive_controller` and do not rewrite the working URDF. Build one ROS 2 command-source node (selectable keyboard/script inputs) publishing `TwistStamped` to `/rover/cmd_vel`, plus one gateway node that validates and acceleration-limits commands and adapts to the actual drivetrain interface. Use the signed velocity/acceleration limits, 20 Hz rates, 0.25 s source timeout, controlled stop behavior, YAML parameters, and tests in this document. Inspect and verify the actual downstream controller timeout rather than assuming one exists. Keep core limiter logic independent of ROS. Build, test, document use, and give me a concise report of what you changed and what you could and could not verify.
