# Rover Software Development Roadmap

> **UMass Rocketry — Rover Software | Architecture & Development Plan**  
> **Working draft: v0.3 | October 27, 2026**  
> **Purpose:** Present an understandable, defensible baseline architecture to the software team and define the smallest useful development milestone. This is a discussion document, not a finalized specification.

## 1. Executive Summary

The intended rover is a **four-wheel skid-steer robot** designed to **autonomously explore a largely flat, open desert environment**, recognizing terrain it has not previously explored. The long-term target mission lasts approximately **5–15 minutes**. A **Raspberry Pi 5** is the proposed onboard computer; it performs autonomy, localization, and mapping. A separate **microcontroller** handles low-level motor actuation (exact responsibilities TBD). The rover will eventually send telemetry to a ground station, but ground processing must **not** be required for autonomous movement.

**Immediate priority: motion-only MVP in Gazebo.** Before implementing SLAM, terrain perception, Nav2, or telemetry, demonstrate a simulated four-wheel rover responding to keyboard and scripted velocity commands. Design interfaces so later subsystems can be added without rewriting earlier ones.

### Status conventions

- **Decided:** Agreed baseline for the initial prototype.
- **Provisional:** A practical current choice, subject to prototype results.
- **Team discussion:** Not yet selected or requires team review.
- **Later:** Deliberately out of scope for the motion MVP.

## 2. System Requirements and Constraints

| Area | Current assumption | Status |
| --- | --- | --- |
| Mission | Autonomous exploration of previously unvisited terrain | Decided goal; detailed success criteria TBD |
| Environment | Mostly flat, open, potentially feature-poor desert | Provisional |
| Drivetrain | Four-wheel differential/skid steering | Decided |
| Duration | Approximately 5–15 minutes | Provisional |
| Main compute | Raspberry Pi 5, onboard SLAM and movement decisions | Provisional; benchmark required |
| Low-level actuation | Dedicated MCU between Pi and motors | Decided architectural direction; protocol TBD |
| Primary ranging | Unitree L1 LiDAR | Candidate, not confirmed |
| Other sensors | IMU, GPS, potentially wheel encoders | TBD |
| Ground station | Receive status/telemetry; optional operator commands | Later; no autonomy dependence |
| Team | Approximately 3–4 software developers | Planning assumption |
| Development OS | Ubuntu 24.04 / ROS2 Jazzy in UTM VM on Apple Silicon | Current team development setup |

## 3. Software Architecture: Mental Model

Treat the rover as **independent ROS2 subsystems communicating through defined interfaces**, rather than one monolithic event loop. The flow below is conceptual; in practice, sensing, control, localization, and communications execute concurrently.

```text
                         [ Mission Manager ]                LATER
                 unexplored regions / goals / mission state
                                  |
               [ Navigation / Nav2 ]                        LATER
                  planned rover-velocity commands
                                  |
[ Keyboard or Scripted Source ] ---+                        MVP INPUT
                                  v
                    [ Command Publisher ]                   MVP
                           TwistStamped
                                  |
                   /diff_drive_controller/cmd_vel
                                  v
              [ Drivetrain Controller ]                     TEAM DISCUSSION
                 rover velocity -> wheel targets
                                  |
                     ros2_control interfaces
                           /              \
                          v                v
                 [ Gazebo Interface ]  [ MCU Adapter ]
                   MVP / simulation     LATER / physical
                          |                 |
                 [ Gazebo Physics ]    [ MCU -> motor drivers ]
                          |                 |
                   simulated wheels      real wheels

Later, in parallel:
  [ LiDAR / IMU / GPS / encoders ] -> [ Localization & Mapping ]
                                  -> [ Terrain Perception ]
  [ Diagnostics / odometry / status ] -> [ Telemetry + rosbag2 ]
```

**Design principles:** clear module responsibilities, ROS2 standard interfaces before custom types, simulation/hardware interchangeability, one authoritative publisher per TF transform, modular testability, and custom software only where needed.

## 4. MVP 1 — Move a Rover in Gazebo

### Objective

Launch a simple four-wheel rover in a flat Gazebo world and move it forward, backward, left, and right using both **keyboard input** and **repeatable scripted input**. Stop on key release or when a scripted motion step completes. No autonomous navigation is required.

### Explicitly out of scope

- LiDAR integration, IMU/GPS integration, SLAM, loop closure
- Obstacle detection, terrain traversability, Nav2, frontier exploration
- Ground station, wireless telemetry, rosbag2 mission recording
- Physical MCU protocol and motor-driver implementation
- Sophisticated emergency-stop architecture or shutdown orchestration

### MVP components

| Component | Responsibility | Proposed implementation |
| --- | --- | --- |
| Command input | Generate requested motion based on keys or timed script | Two small Python input components |
| Command publisher | Publish standardized rover velocity messages | ROS2 Python node |
| Drivetrain controller | Convert rover velocities into wheel-joint velocity targets | **`diff_drive_controller` selected provisionally; configuration and fit to be discussed with team** |
| Simulation hardware interface | Make wheel command/state interfaces available to ROS2 | `gz_ros2_control` (candidate) |
| Robot model | Define chassis, wheel joints, physical geometry and inertia | URDF/Xacro plus Gazebo settings |
| Simulator/bringup | Spawn the rover, load control configuration, run physics | Gazebo Sim, launch file |

### Definition of done

- [ ] Gazebo launches a four-wheel rover on flat terrain.
- [ ] The required controller and four wheel interfaces activate.
- [ ] Keyboard commands produce forward, reverse, and left/right motion.
- [ ] Scripted commands generate repeatable maneuvers.
- [ ] Releasing movement keys issues a zero-velocity command.
- [ ] At script completion, zero velocity is commanded.
- [ ] An inactive/faulted publisher does not result in indefinitely fresh motion commands (controller timeout verified).
- [ ] Wheel-joint velocities and visible rover behavior are consistent with command direction.

## 5. MVP Interface Contracts

### 5.1 Command publisher output — agreed

| Property | Choice |
| --- | --- |
| Topic | `/diff_drive_controller/cmd_vel` (controller name assumed `diff_drive_controller`) |
| Message | `geometry_msgs/msg/TwistStamped` |
| `header.stamp` | ROS2 timestamp set at publication |
| `header.frame_id` | `base_link` (body-frame command convention) |
| `twist.linear.x` | Forward velocity, **m/s**; negative = reverse |
| `twist.angular.z` | Yaw rate, **rad/s**; positive = left/CCW |
| `twist.linear.y`, `.z`, `twist.angular.x`, `.y` | Zero for this rover |
| Proposed publication rate | 10 Hz (tune as needed) |
| Initial command | Zero velocity |

`TwistStamped` is a **standard ROS2 message**, not a custom schema. Its fields are predetermined; our publisher chooses field values. Topic names can be chosen, but we're using the controller's existing topic to avoid remapping for MVP. The controller's effective full topic depends on its configured name/namespace; verify at runtime.

**Message structure (illustrative values):**

```yaml
header:
  stamp:
    sec: 123      # placeholder, replace with ROS clock
    nanosec: 456  # placeholder
  frame_id: base_link
twist:
  linear: {x: 0.3, y: 0.0, z: 0.0}
  angular: {x: 0.0, y: 0.0, z: 0.5}
```

**Schema types:** `stamp.sec: int32`; `stamp.nanosec: uint32`; `frame_id: string`; all six `twist` scalar fields: `float64`.

### 5.2 Command publisher input — minimal, extensible

```python
from dataclasses import dataclass

@dataclass
class MotionCommand:
    linear_velocity: float   # m/s
    angular_velocity: float  # rad/s

@dataclass
class TimedCommand:
    motion: MotionCommand
    duration_sec: float
```

`MotionCommand` is an **internal conceptual Python type**, not a custom ROS2 message. `TimedCommand` belongs to the scripted source: duration is not part of the controller's velocity contract.

- **Keyboard source:** W/S = forward/reverse; A/D = left/right; no active movement key = `(0,0)`; only one source active at a time for MVP. Key-release behavior requires reliable pressed-key tracking, not just terminal key-repeat events.
- **Script source:** A list of `TimedCommand`s; publish the active velocity through its duration, then advance; end at `(0,0)`.
- **Publisher:** Validate finite values, enforce agreed limits, stamp and publish `TwistStamped` on a fixed timer. Proposed starting values: `0.3 m/s` translation, `0.5 rad/s` turning, `10 Hz` publish.
- **Controller:** Holds the latest velocity setpoint until replaced or considered stale. A **proposed 0.5 s timeout** provides a fallback; sending zero on key release stops normally without waiting for timeout. We do not need elaborate custom shutdown machinery in the simulation MVP.
- **Source selection:** Keyboard mode **or** script mode chosen at startup; no multiplexer required for MVP.

### 5.3 Drivetrain controller — TEAM DISCUSSION

`diff_drive_controller` is a ROS2 controller in `ros2_controllers`, integrated with `ros2_control`. It accepts rover linear/angular velocities and computes left/right wheel velocity targets. For a simple differential-drive model:

```text
left_rad_per_sec  = (linear_mps - yaw_radps * effective_track_m / 2) / wheel_radius_m
right_rad_per_sec = (linear_mps + yaw_radps * effective_track_m / 2) / wheel_radius_m
```

Both front and rear wheels on the same side receive their side's velocity target. **Skid-steer slipping** can make the effective turning separation differ from physical track width.

Team needs to review: suitability for four skid-steer wheels, controller parameters, effective track width, joint naming, velocity/acceleration limits, feedback assumptions, and eventually how wheel setpoints map to MCU commands. The selected candidate should not be confused with a finalized low-level motor-control design.

### 5.4 Hardware interface — command vs. state

| Interface | Direction | Typical quantity |
| --- | --- | --- |
| Joint velocity **command** | Controller -> hardware | Wheel target velocity, **rad/s** |
| Joint position **state** | Hardware -> controller | Wheel angle, **rad** |
| Joint velocity **state** | Hardware -> controller | Actual/measured wheel speed, **rad/s** |

In simulation, `gz_ros2_control` connects `ros2_control` command/state interfaces to Gazebo wheel joints. Later, a **separate physical hardware interface** will send corresponding targets to an MCU and retrieve feedback. Hardware protocol (serial, CAN, etc.) and whether kinematics live on Pi or MCU remain a **team discussion**, though a Pi-side differential-drive controller is the current working assumption.

## 6. Gazebo Modeling & Bringup

### Robot model (minimum useful fidelity)

Create a simple rigid rectangular chassis and four wheels. Define:

- `base_link`, chassis link, four wheel links and four continuous wheel joints.
- Wheel joint axes/orientation, chassis/wheel dimensions, mass and moments of inertia.
- Collision/visual geometry, wheel-ground contact and friction.
- ROS2 control joint interfaces for **all four driven wheel joints**.
- Placeholder dimensions until mechanical CAD/measurements are supplied.

Gazebo simulates physics, gravity, wheel-ground forces, contact, and resulting rover pose. Initial physics won't perfectly reproduce desert terrain, skid-steer slip, or real motor response. That's acceptable for MVP 1; simulation fidelity can increase later.

### Controller configuration (illustrative fragment)

```yaml
diff_drive_controller:
  ros__parameters:
    left_wheel_names:
      - left_front_wheel_joint
      - left_rear_wheel_joint
    right_wheel_names:
      - right_front_wheel_joint
      - right_rear_wheel_joint
    wheel_separation: 0.30  # placeholder meters
    wheel_radius: 0.05      # placeholder meters
```

This is **not a complete controller configuration**. The `controller_manager` setup, plugin types, controller parameters, URDF `<ros2_control>` section, and Gazebo plugin configuration must also be provided. Joint names must match exactly.

### Basic world and launch sequence

1. Start Gazebo Sim with a flat world and gravity.
2. Spawn the rover URDF/Xacro model.
3. Start/load the `gz_ros2_control` integration and controller manager.
4. Activate drivetrain controller and verify four wheel command/state interfaces.
5. Run the keyboard **or** scripted publisher.
6. Check the rover's wheel direction, movement, stopping, and available joint state output.

On the team's Apple Silicon / ARM64 Ubuntu VM, first verify Jazzy-compatible `gz_ros2_control` installation and Gazebo integration rather than assuming availability.

Useful inspection commands:

```bash
ros2 interface show geometry_msgs/msg/TwistStamped
ros2 topic list
ros2 topic info /diff_drive_controller/cmd_vel
ros2 topic echo /diff_drive_controller/cmd_vel
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /joint_states
```

### Initial source/package organization

```text
rover_ws/src/
├── rover_control/
│   ├── rover_control/
│   │   ├── command_publisher.py
│   │   ├── keyboard_input.py
│   │   ├── scripted_input.py
│   │   └── motion_command.py
│   ├── config/controllers.yaml
│   └── setup.py
├── rover_description/
│   └── urdf/rover.urdf.xacro
└── rover_sim/
    ├── worlds/flat_world.sdf
    └── launch/simulation_launch.py
```

Add required ROS package manifests, installs and resource files when implementing. Prefer configuration and established ROS2 packages over writing replacement infrastructure.

## 7. Broader Architecture — After MVP 1

These are **responsibility boundaries, not seven standalone executables**. Prioritize them only after motion control is working.

| Module | Long-term responsibility | Candidate software | MVP 1 scope |
| --- | --- | --- | --- |
| Hardware integration | Sensor/drivetrain interfaces and encoder feedback | Unitree driver, ROS2 hardware adapter | Sim wheel interface only |
| Localization & mapping | Pose from LiDAR+IMU; maintain local geometry | Point-LIO / FAST-LIO2; possibly global SLAM backend | Deferred |
| Terrain perception | Segment ground, detect rocks/obstacles, represent traversability | PCL, Nav2 costmaps; possible `grid_map` | Deferred |
| Navigation | Plan and control motion to reachable goals | Nav2 | Deferred |
| Mission manager | Identify unexplored space and choose new exploration goals | Custom ROS2 node, frontier/coverage logic | Deferred |
| Mobility & safety | Motion command arbitration, wheel control, watchdogs | `ros2_control`, MCU firmware | Basic simulated movement/timeouts only |
| Telemetry & diagnostics | Publish/send health and pose to ground; record data | ROS2 topics, `rosbag2` | Deferred |

### Later sensing and localization data flow

```text
LiDAR + IMU (+ GPS / wheel encoder data where useful)
      -> ROS2 sensor drivers and timestamps
      -> LiDAR-inertial odometry (Point-LIO candidate)
      -> local pose + local geometry
      -> optional fusion / global SLAM correction
      -> terrain perception / obstacle map
      -> Nav2 goals, local planning, velocity requests
      -> command selection / safety
      -> same drivetrain controller -> hardware interface
```

**Point-LIO is a candidate, not yet validated.** It estimates LiDAR-inertial movement and maintains local geometry; it does not automatically provide a complete globally optimized map with loop closure. A separate backend would be needed for global correction. FAST-LIO2 is an alternative worth benchmarking. `robot_localization` can fuse compatible pose/odometry, wheel, IMU and GPS estimates but must not duplicate the LiDAR-inertial estimator's sensor fusion unintentionally.

### TF reference frames and single ownership

```text
map  --[global correction; later]--> odom
odom --[local odometry]-----------> base_link
base_link -----------------------> lidar / imu / wheel frames
```

- `base_link`: body-fixed rover frame.
- `odom`: locally continuous frame; allows accumulated drift.
- `map`: globally corrected frame; corrections may jump relative to `odom`.
- `odom -> base_link` should have **one authoritative publisher** (e.g., appropriately adapted Point-LIO or a fusion node).
- `map -> odom` should have **one authoritative publisher** if/when global localization is added; identity may be used temporarily in a prototype if needed and no other node owns it.
- Sensor-to-body transforms are fixed based on mounting/calibration. Avoid conflicting TF broadcasters.

Example: if local odometry places the rover at 102 m but globally corrected position is 100 m, a conceptual `map -> odom` shift of -2 m permits smooth local motion while correcting global position. Real transforms compose rotations/translations rather than simply adding scalars.

### Later exploration behavior

The mission manager answers **where to explore next** (e.g., unknown/unvisited frontiers); Nav2 answers **how to travel safely to the chosen goal**; mobility executes motion. For a short 5–15 minute mission, eventual discussions include start/termination criteria, coverage definition, drift tolerance, distance/energy limits, and behavior on communications loss.

## 8. Compute and System Feasibility

Compute feasibility on Raspberry Pi 5 remains unproven for the full stack. Investigate sensor rate, timestamping, point-cloud processing, SLAM CPU/RAM footprint, navigation and mapping costs, telemetry bandwidth, recording overhead, and thermals. The LiDAR candidate's compatibility with the ROS2 Jazzy/ARM64 environment also needs a real integration test.

Possible lightweight baseline: local LiDAR-inertial odometry and **bounded local map** onboard; defer global pose-graph optimization and sophisticated exploration until baseline measurements show headroom. Fully onboard operation means the rover must not depend on the ground station for movement decisions.

## 9. Development Milestones (Incremental)

| Phase | Demo | Prerequisites |
| --- | --- | --- |
| **MVP 1 — Motion** | Drive four-wheel Gazebo rover using keyboard and scripted velocity commands | ROS2, simple model, controller, simulation interface |
| **MVP 2 — Sensor + odometry** | Publish simulated LiDAR/IMU data and valid odometry; inspect frames | Reliable simulation model, sensor config, localization integration |
| **MVP 3 — Perception + navigation** | Detect simple obstacles and navigate to a goal | Local pose, traversable obstacle representation, Nav2 |
| **MVP 4 — Exploration** | Choose unvisited areas and navigate through multiple goals | Mapping coverage + navigation |
| **Hardware + telemetry integration** | Drive real rover via Pi-to-MCU adapter; send/record health and mission data | Hardware interfaces, comms, safety requirements |

Phases are **logical**, not strict staffing assignments or promises about schedule. Hardware/telemetry work may run in parallel, but is not necessary for initial simulated movement.

The [terrain perception design](terrain_perception.md) covers obstacle
classification and the local costmap. The [navigation plan](navigation_plan.md)
describes route execution, authority and detours. The
[localization design](localization_design_notes.md) describes the pose source
shared by both subsystems.

### Suggested first work allocation (3–4 developers)

- **Command interface**: keyboard + script, TwistStamped publisher, validation/tests.
- **Robot description / Gazebo**: wheel/chassis URDF, flat world, contacts, launch.
- **Controller integration**: team-review configuration, `ros2_control` joint interfaces, controller activation and end-to-end test.
- **Optional fourth**: reproducible ROS2/Jazzy setup, smoke tests, CI, interface documentation.

Avoid assigning developers to Nav2 or mission planning before the foundational simulated motion pipeline is operational.

## 10. Engineering Practices for the Team

- Treat subsystem boundaries as **contracts**: named topics, message types, units, frame conventions, command rates, ownership, and error cases.
- Favor ROS2 standard messages, packages and controller plugins over custom alternatives.
- Keep **input source**, **command publisher**, **drivetrain controller**, and **hardware adapter** separate.
- Choose the active command source explicitly for MVP; later arbitration can account for manual/autonomous priority.
- Use small testable components. Do not add abstract base classes or class hierarchies without a second concrete need.
- Agree on Git workflow: review/MRs/PRs, linting, unit tests, simulation smoke test, and documentation requirements.
- Plan reproducible environment configuration (VM image, scripts or containers). Validate compatibility on Apple Silicon ARM64.
- Record key architecture decisions in short ADRs as the team settles them.

## 11. Open Decisions for Team Discussion

| Question | Why it matters | Urgency |
| --- | --- | --- |
| Does `diff_drive_controller` fit the four-wheel skid-steer design and planned MCU architecture? | Determines controller/hardware boundary | **Before implementing controller config** |
| What are provisional wheel radius, track width, joint directions and mass? | Needed for model and movement | **Before URDF/controller integration** |
| Which input method reliably detects key release in the VM terminal? | Ensures keyboard release triggers zero command | MVP 1 |
| Controller velocity/acceleration limits and timeout? | Motion and stop semantics | MVP 1 |
| Which MCU, and which functions belong to Pi vs MCU? | Defines eventual real actuator adapter | Later, discuss early |
| UART, USB serial, CAN, or other Pi–MCU transport? | Hardware comms implementation | Later |
| What are the final LiDAR, IMU, GPS and wheel-encoder selections? | Drivers, timing and SLAM support | Later |
| Can Unitree L1 + Point-LIO meet Pi 5 CPU, memory, timing and accuracy needs? | Viability of onboard localization | Later, benchmark early |
| Which terrain features and survey completion criteria matter? | Exploration design | Later |
| What code review, testing, and container/VM policy should we use? | Reproducibility for 3–4 developers | Discuss as team |

---

## Appendix A — Original Uploaded Roadmap (Preserved Verbatim)

The following is the full initial Markdown roadmap content, retained for traceability.

## Mental Model
- Collection of independent ROS2 subsystems that communicate through well-defined interfaces

Concern to confirm: CPU/RAM utilization for the lidar


Open questions:
- How to do software review? MRs? How much testing is enough
- How do we want to containerize this system to eliminate host-host compatibility issues
- Besides unitree L1 lidar, are other sensors confirmed

---

## Appendix B — Earlier Technical Notes (Preserved Verbatim)

These original research notes remain unchanged below, including preliminary alternatives and questions that may not reflect the current MVP scope.

### SLAM

Simultaneous Localization and Mapping

### 2 questions:
- Where am I?
- What does the world around me look like?
2 problems depend on each other

- combine rover movements with sensor readings to get a sense of location within terrain

### SLAM Loop
- Sense --> est motion --> update position --> update map --> repeat
- ==Loop closure==: The biggest problem SLAM solves is **drift**
- SLAM corrects drift using the environment by adjusting its estimated trajectory and map
- SLAM depends on features

### ==Pose==
- x, y, z, roll, pitch, yaw
- Gives direction and and position

### Estimation Correction
1. Get pose estimation from IMU + wheel odometry
2. Measure surrounding env with lidar, and get relative positions of objects to the rover
3. Coordinate transformation to build world coordinate reference frame of rover and surrounding objects. Initially everything is experienced from rover's local reference frame, to build a map, you need global reference frame
	1. points are as accurate as pose estimation
4. Scan matching: Change position, take another scan. Align new scan with previous scan
5. update map using corrected pose

## Open Questions
- how feature rich is the environment
- what will our trajectory look like? Lawn mower pattern, circles, squares, drive straight, return to starting position?
- If we offload mapping, we lose map correction through SLAM. You can still use recent lidar observation but you lose global optimality
	- can keep small local real-time map, but offload full map
- How far do we want the rover to go? Distance or time

---

### Rover software mental model

### Architecture Diagram
![[Pasted image 20261015190945.png]]

### Event Loop
1. **Sensor Data Acquisition**
	1. lidar detects surfaces, IMU measures acceleration and rotation, GPS provides position, wheel encoders measure wheel rotation
	2. ROS2 drivers publish info to respective topics
2. **Position Estimation** (Point-LIO)
	1. Point-LIO combines LIDAR and IMU to estimate movement and update the local map
	2. The SLAM backend additionally corrects drift
	3. Correct pose
	4. Can use robot_localization for additional sensor fusion with GPS and wheel odometry
3. **Update map**
	1. SLAM backend receives pose estimates and selects lidar scans (keyframes)
	2. Maintain global map of terrain, search for loop closures (places rover has visited before)
	3. On new measurements, do pose graph optimization to adjust past position estimates to reduce drift (do this async)
4. **Obstacle Avoidance** (PCL/Nav2)
	1. Distinguish terrain from obstacles
	2. Detect objects and update local maps
	3. TF2 ensures measurements and obstacles are expressed in the correct coordinate frames
5. **Path Planning**
	1. Nav2 receives estimated pose, available map, local obstacles, and mission destination
	2. Plan a safe path around rocks, generate velocity commands, and turning commands
	3. global SLAM correction should update the rover map-relative position, and odometry should support smooth motor control. 
6. **Command execution**
	1. Safety supervisor validates nav command
	2. ros2_control can interface with the rover's motor controllers to translate movement into motor and servo actuation
	3. Monitor encoder feedback and top motors if commands stop coming
7. **Sending Telemetry**
	1. Telemetry nodes collect rover position, nav status, battery health, SLAM status
	2. Transmit info to ground station
	3. rosbag2 collects all sensor data, pose estimation, map updates, and commands for post-mission analysis

---

### Odometry packages

### robot_localization
- Fuse IMU, wheel odometry, GPS, and other pose/velocity estimates
- EKF - extended kalman filter - predict robot motion and incorporate sensor measurement for dynamical state correction
- Estimates position, orientation, and velocity
- Requires proper calibration, covariance configuration, and time synchronization
- Does not process raw LiDAR point clouds or perform SLAM

### ros2_control
- Interface with motors, encoders, and drivetrain controllers
- standardize how ros comms with actuators
- allow high level nav sw to control rover without motor-controller specifics
- Integration with simulation using `gz_ros2_control`
- Real-time behavior is not guaranteed. Determine whether the rover requires it.

### Point lio
- Estimate motion using 3D LiDAR + IMU
- real-time 3D LiDAR-inertial odometry
- Uses an iterated Kalman filter and incremental local mapping.
- computationally efficient
- Requires compatible 3D LiDAR, well-timestamped IMU data, and accurate extrinsic calibration
- feature sparse environments still lead to excess drift

### LIO-SAM
- LiDAR-inertial SLAM with graph optimization

### Nav2
- Path planning, obstacle avoidance, autonomous navigation
- Nav2 costmap: Convert sensor observations into representations that navigation algorithms can use to avoid obstacles
- Behavior trees for organizing navigation behaviors.
- Recovery behaviors and goal handling.
- Requires reliable localization, accurate robot geometry, and carefully tuned controllers

#### PCL (Maybe?)
- Use for custom perception if needed, like classifying objects for object detection using point LIDAR cloud analysis

## tf2
- Manage coordinate transformations between sensors and robot frames
- relationships between coordinate frames
- Automatically computes transformations across frame chains.

### rosbag2
- Record sensor data for offline processing
- Record raw LiDAR, IMU, wheel encoder data, odometry, and necessary transforms, then replay them.
- Allows you to record actual rover sensor data and replay it later
- records ros topics
- Enables reproducible debugging and comparative algorithm testing.
- Timestamp synchronization and correct QoS settings are critical


### RViz2
- Visualize point clouds, sensor measurements, poses, and maps

### Gazebo
- simulation env
- Physics simulation for rover movement and collisions.
- Simulated LiDAR, IMU, etc.
- Ground-truth position data
- Integration with `ros2_control`

## Proposed Stack
- ros2_control for servo actuation
- tf2 for coordinate transforms
- robot_localization for sensor fusion
- point lio for lidar odometry
- object detection - PCL/Nav2
- nav - nav2
- Gazebo for sim
- rosbag2 for data logging
- RViz2 - Optional but great for viewing sensor data, LiDAR point clouds, rover trajectories, coordinate frames, and costmaps

## Notes
- FAST-LIO2 already performs sensor fusion. Its LiDAR-inertial estimator integrates IMU measurements, so `robot_localization` isn't automatically necessary alongside it.
- You could use `robot_localization` for wheel/IMU odometry as a baseline, then evaluate whether additional fusion improves accuracy.
- Navigation needs an appropriate local terrain representation. Nav2 is useful for path planning, but its standard costmaps may not fully characterize slopes, depressions, or loose soil.
- Consider adding `grid_map` for elevation and traversability analysis if you have a 3D LiDAR.
- Offline mapping still requires real-time localization. Deferring global map optimization reduces onboard work, but FAST-LIO2 still maintains local geometry for scan matching.
- This is desirable: the rover retains real-time positioning without needing to build a globally optimized map during flight.

## ==Open Items==
- what runs on vs off board?

---

### LiDAR and obstacle detection

The same LiDAR measurements can support both localization and obstacle detection.
- kalman filtering and outlier detection

- What lidar unit are we using?
- How to detect and separate ground readings from protruding obstacles?
- How to determine if landscape is traversable? Any potholes, uneven surface, drops, slope etc.


---

### Gazebo

### The software
1. ROS2 - robot sw infrastructure
2. Gazebo Sim - the simulated physical world
	1. 3d env, physics, gravity, terrain, virtual sensors, etc. 
3. ros_gz_bridge - the comms package that allows ROS2 to talk to gazebo.
4. ROS2 --> ros_gz_bridge --> gazebo

### terms
- urdf/sdf - file describing robot geo, joint, sensors, sims properties
- launch file - start several programs together
- workspace - directory containing your ROS development projects

Using Ubuntu 24.04 LTS through UTM on my mac

---

### Computational requirements

## Computational Load Parameters
1. Sensor acquisition
2. Data processing
3. SLAM calculation
4. Navigation
5. Telemetry offloading
6. Command and control

## Sensor Acquisition

#### Sensors
1. Lidar
2. Inertial Measurement Unit (IMU)
3. GPS
4. Wheel Odometry (Probably not due to wheel slip)

---

## Appendix C — Handwritten Notes: Consolidated Content

The handwritten pages are organized here by topic. Ambiguous handwriting is normalized into prose rather than represented as an exact verbatim transcription.

### Overall module map

- Mission manager: survey pattern, waypoint goals, mission state.
- Autonomy/environment understanding: localization and mapping (Point-LIO, local map, poses), terrain perception (ground segmentation, obstacles, traversability), navigation (Nav2 costmap, planner, controller).
- Safety and mobility: command/control, watchdogs, `ros2_control`.
- Hardware interfacing: LiDAR, GPS, IMU, motors, wheel encoders; potential CAN bus.
- Telemetry/diagnostics: ROS2/tf2/rosbag2 to ground station.
- These are **logical responsibilities with interfaces**, not necessarily seven executables.

### Initial motion architecture and component responsibilities

- Command publisher: ROS2 CLI/Python node publishing requested forward and turning velocities, with keyboard and scripted input, input limits, errors/logging, one active command source, and stop behavior.
- Drivetrain controller: receives commanded rover velocity and converts it into four-wheel actuation targets; details TBD with team.
- Simulated hardware interface: `gz_ros2_control` exposes wheel joints to `ros2_control`; actual Pi-to-MCU adapter is for later.
- Simulation model: initial rough dimensions, wheel geometry, rover mass, controller config, flat world, launch config.
- State interface: joint position/velocity flowing back to the controller; command interface: desired wheel target flowing toward hardware.
- The first milestone is to **create a Gazebo rover and drive it around with velocity commands**. This creates a foundation for later perception, avoidance, planning and traversability testing.

### Coordinate frames

- Body (`base_link`), local odometry (`odom`), and globally corrected map (`map`).
- Give one component authority over a given transform to prevent TF conflicts.

### Growth order

1. Simulation + drivetrain — drive rover in Gazebo with velocity commands.
2. LiDAR + localization — publish simulated sensor data and produce valid odometry.
3. Perception + Nav2 — detect obstacles and navigate terrain.
4. Mission planning — define exploration behavior only once upstream capabilities and mission requirements are clearer.

### Questions captured in the handwritten notes

- What should Gazebo physics control, and what belongs in ROS2 control?
- How closely should the sim and physical robot implementations match?
- Exactly what does the drivetrain's command interface request, and what measured state is fed back?
- How should velocity limits, clamping, key termination, and logging operate?
- What wheel geometry, rover size, and mass estimates should seed the simulation?
