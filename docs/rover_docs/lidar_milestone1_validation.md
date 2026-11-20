# LiDAR Milestone 1 — staged implementation and validation

## Component 4A: preflight and existing baseline — November 17, 2026

This is the first review checkpoint. LiDAR implementation and backend selection
have not started. No rover source, launch, world, controller, or container
configuration was changed in this component.

### Repository and runtime

- Clean `main` at `7fd1a34fd7abb7300ee9a033db8c63dfa0cc009a` before work;
  matches the handoff archive commit. No applicable `AGENTS.md` was found.
- Host: Ubuntu 24.04.5, `aarch64`, QEMU VM. This verifies ARM64 virtualization;
  it does not independently identify the underlying Apple hardware or UTM app.
- Running development container: `b56bc1712169` (`focused_bell`), ARM64,
  ROS Jazzy, Gazebo Harmonic / Sim **8.15.0**.
- Gazebo Sensors **8.2.2**, Rendering **8.2.3**, `ros_gz_bridge` **1.0.24**,
  and `gz_ros2_control` **1.2.20** installed.
- X11 `DISPLAY=:0`; mounted Xauthority is readable and `xdpyinfo` succeeds.
  Mesa **25.2.8**, llvmpipe LLVM **20.1.2**, OpenGL **4.5**, **Accelerated: no**.
  Existing container setting `LIBGL_ALWAYS_SOFTWARE=1` was preserved.
- View launch defaults to `ogre`; both Ogre and Ogre2 rendering libraries exist.
  The Sensors system, lidar library, and gpu_lidar library are installed.
  Library presence is not proof that a CPU ray sensor executes successfully.

The current paths match the handoff: model
`Rover/models/test_diff_drive_xacro.urdf`, simulation launch
`Rover/launch/simulation/view_rover_launch.py`, and C&C entry point
`Rover/launch/cnc_sim_launch.py`. Configuration and tests are shared workspace
directories; only C&C is an installed ROS package. The simulation launch reads
the model from the checkout, so no new package is needed solely for sensor
configuration. The world currently contains Physics, UserCommands and
SceneBroadcaster systems, but no Sensors system.

### Commands and evidence

Commands ran inside the existing devcontainer after
`source /etc/rover/ros-env.sh`. Runtime inspection used `uname -m`,
`gz sim --versions`, `glxinfo -B`, `xdpyinfo`, `dpkg-query`, and installed library
and header inspection. The unchanged model passed:

```bash
xacro Rover/models/test_diff_drive_xacro.urdf > /tmp/lidar-m1-baseline.urdf
gz sdf -p /tmp/lidar-m1-baseline.urdf > /tmp/lidar-m1-baseline.sdf
gz sdf -k /tmp/lidar-m1-baseline.sdf
# Valid.
```

Session-local instrumentation is in ignored
`Rover/artifacts/lidar-m1-preflight/baseline_probe.py`. It launches the original
entry points, observes messages without publishing commands, records controller
state and Gazebo pose, then shuts down its launch. It uses isolated
`ROS_DOMAIN_ID=184` and `GZ_PARTITION=lidar_m1_preflight_184` to avoid other
sessions. GUI processes are included; no headless launch substitution was used.

```bash
export ROS_DOMAIN_ID=184 GZ_PARTITION=lidar_m1_preflight_184
export ROS_LOG_DIR=/tmp/lidar-m1-preflight-ros-logs
python3 Rover/artifacts/lidar-m1-preflight/baseline_probe.py view
python3 Rover/artifacts/lidar-m1-preflight/baseline_probe.py cnc
```

Equivalent user entry points, from the repository root inside the container:

```bash
bash Rover/scripts/start_rover.sh
# Stop the first launch before starting the second:
ros2 launch Rover/launch/cnc_sim_launch.py input_mode:=scripted
```

Logs, summaries, topic/type lists, controller lists, and final poses are retained
in the same ignored artifact directory. These are local evidence, not committed
test fixtures. `runtime.txt` records the runtime and graphics checks.

### Observed baseline

- **PASS — model conversion:** Xacro expansion and SDF validation succeeded.
- **PASS — view-only startup:** rover spawned at `(0, 0, 0.0275)` m, `/clock`
  advanced, static TF was present, and no motion controllers were loaded.
  The corrected probe also confirmed clean exits for every managed process.
- **PASS — scripted C&C motion and stop:** both controllers activated;
  requests and gateway outputs reached ±0.30 m/s and ±0.75 rad/s. Wheel
  velocities reached 10.9091 rad/s; final measured wheel velocities were below
  `6e-16` rad/s. The final 20 observed request and output messages were all zero.
  Gazebo's final rover pose was `(0.240181, 0.176118, 0.027500)` m with yaw
  `0.861805` rad, independently confirming model displacement.
- **PASS — existing TF/messages:** C&C exposed `/clock`, `/joint_states`, both
  command topics, odometry, `/tf` and `/tf_static`. Observed TF edges were
  `base_link -> chassis`, chassis to both tracks and four rollers, and
  `odom -> base_link`. No LiDAR frame or topic exists yet.
- **PASS — C&C shutdown:** launch and all managed processes exited cleanly
  when SIGINT was sent once to the launch process.
- **NOT RUN — human GUI/keyboard acceptance:** X11 and GUI process startup
  worked, but rendered appearance, camera interaction, and human keyboard
  press/release/focus behavior were not visually verified.
- **NOT RUN — full package regression suite:** no package source was changed;
  this checkpoint exercises the existing simulation baseline.

C&C observation received 26,763 clock messages, 2,683 joint-state messages,
620 requests, 645 gateway outputs, and 1,315 odometry samples. Simulation time
advanced 27.182 seconds during 33.428 wall seconds, giving observed **RTF 0.813**.
This includes startup transients and observer overhead, and is not a controlled
LiDAR overhead benchmark. CPU/RSS measurements remain for the backend trials.
The repeated view-only run observed 10.687 simulation seconds over 13.441 wall
seconds (**RTF 0.795**). No simulation/C&C processes remained after the checks.

One initial C&C request was rejected for an invalid/stale/future timestamp during
startup synchronization; subsequent requests produced the complete maneuver and
final stop. Controller initialization/clock warnings also occurred. These are
pre-LiDAR observations, not newly introduced regressions.

The first probe sent SIGINT to the whole process group, producing a clock-bridge
exit `-11` and a Gazebo Ruby `Errno::ESRCH` during shutdown. Its evidence is kept
under `initial-group-signal-view-*`. The probe was corrected to signal only launch,
which manages its children. Do not count the first run as clean-shutdown evidence.

### Backend gate remains open

Gazebo's [Harmonic migration guide](https://gazebosim.org/docs/harmonic/migrating_gazebo_classic_ros2_packages/)
states that the physics-engine `ray` sensor is unsupported and describes
`gpu_lidar`. The [sensor tutorial](https://gazebosim.org/docs/harmonic/sensors/)
uses the Sensors system with Ogre2. The
[bridge mapping](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge)
lists `gz.msgs.PointCloudPacked` to `sensor_msgs/msg/PointCloud2`.
These documented capabilities still require tests in this runtime.

| Mandatory backend report item | Status at component 4A |
| --- | --- |
| Architecture / Gazebo | ARM64 devcontainer in Ubuntu VM / Sim 8.15.0 |
| Native CPU lidar execution | NOT RUN |
| gpu_lidar execution / renderer | NOT RUN; software OpenGL available |
| Gazebo point-cloud topic/type | NOT OBSERVED |
| ROS cloud fields/frame/rate | NOT TESTED |
| CPU, memory, LiDAR RTF | NOT MEASURED |
| Recommended/selected backend | None yet; runtime trials required |
| Workarounds | None implemented |

Next checkpoint: isolated CPU/gpu_lidar compatibility trials and the mandatory
backend report before choosing a sensor backend. Mount/configuration defaults,
including provisional range and vertical angular placement, must be presented
for user agreement before implementation. PM/RM hardware variant is unknown.

## Backend compatibility checkpoint — November 17, 2026

**Selected approach: opt-in `gpu_lidar` using Ogre2 with existing Mesa software
rendering. User approved proceeding on November 17, 2026 after reviewing the
backend results and the explanation of Ogre2.**
The native CPU preference cannot be met by the tested Gazebo sensor types.

### Actual trials and performance

All trials used the ARM64 devcontainer and installed versions identified above.
The test created a separate world based on `rover_flat.sdf`, a stationary sensor
at `(0, 0, 1)` m, and a box whose front face is 2 m forward. The original rover
model and world were not edited. Gazebo ran server-only (`-s`) with X11 available
for sensor rendering; no GUI or RViz was included in these measurements.
`LIBGL_ALWAYS_SOFTWARE=1` was retained, with no package or graphics-stack changes.

Trial settings were 180 horizontal by 11 vertical samples, horizontal ±π,
vertical ±π/4, range 0.05–20 m, 11 Hz requested update rate, and no added noise.
These are compatibility-test inputs, not confirmed L1 specifications or approved
rover defaults. The ±π endpoints repeat the scan seam, so point slots are not
all distinct ray directions.

Each trial measured 20 wall seconds after five seconds of clock-based warmup.
Readiness was determined by actual messages; waiting alone never counted as
success. CPU is process-tree CPU time divided by wall time: **100% means one
logical CPU**. Memory is summed RSS, which may double-count shared pages.
Observer/CLI and desktop resource use are excluded. Resource samples were taken
every approximately 0.5 seconds; these are short initial measurements, not
performance acceptance thresholds.

| Trial | Native / ROS cloud result | Gazebo CPU mean | Bridge CPU mean | Gazebo / bridge RSS mean | RTF | Shutdown |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| No sensor, same test world | None expected | 21.1% | 11.0% | 121.0 / 49.7 MiB | 0.983 | Clean |
| CPU `lidar`, Ogre2 system | No scan or cloud | 25.3% | 13.2% | 123.9 / 49.7 MiB | 0.950 | Clean |
| CPU `ray` alias, Ogre2 system | No scan or cloud | 22.4% | 11.7% | 123.9 / 49.7 MiB | 0.971 | Clean |
| `gpu_lidar`, Ogre | Valid cloud | 109.5% | 10.3% | 434.6 / 50.2 MiB | 0.850 | Gazebo exit -11 |
| `gpu_lidar`, Ogre2, first run | Valid cloud | 31.8% | 11.6% | 378.7 / 50.2 MiB | 0.972 | Clean |
| `gpu_lidar`, Ogre2, confirmation | Valid cloud | 25.6% | 9.1% | 375.4 / 50.2 MiB | 0.994 | Gazebo clean; bridge exit -6 |
| `gpu_lidar`, Ogre2, server stopped first | Valid cloud | 25.5% | 9.2% | 373.8 / 50.2 MiB | 0.998 | Clean |

Both CPU tags logged `Sensor type LIDAR not supported yet. Try using a GPU
LIDAR instead.` No native scan/cloud arrived despite advancing simulation time.
`gz topic -i` confirmed no native cloud publisher. The bridge can advertise a
ROS endpoint without receiving data, so endpoint presence was not counted as
acquisition success. Likewise, subscribed topic names in `gz topic -l` do not
prove a publisher exists.

The Ogre trial produced data throughout the observation, but Gazebo exited with
SIGSEGV (`-11`) during the shutdown procedure. No root cause is established.
Ogre2 had lower observed CPU/memory use; its first run exited cleanly. Its
confirmation run kept acquiring valid data and Gazebo exited cleanly, but the
bridge aborted during shutdown with `malloc_consolidate(): unaligned fastbin
chunk detected` (exit `-6`). Reliable pipeline shutdown is therefore **not yet
validated**. Both runs stopped the bridge before Gazebo. Compared with the
sensor-free world, the first Ogre2 run added approximately 11.3 percentage points
of one CPU across Gazebo and bridge, and 258 MiB summed RSS. RTF changed from
0.983 to 0.972; short-run variation prevents a precise slowdown claim.

A targeted third Ogre2 trial stopped Gazebo before stopping the bridge. Both
exited cleanly; all 222 measured native/ROS clouds matched. This is evidence for
testing ordered shutdown during integration, **not proof that the intermittent
abort is fixed**. The production launch has not been modified. The renderer
recommendation is for functional acquisition, with lifecycle reliability still
an open integration item.

### Native and ROS acquisition contract

- **PASS:** native `/trial/lidar/points` publisher is
  `gz.msgs.PointCloudPacked`; `gz topic -i` and a one-message `gz topic -e`
  capture confirm it. Native `/trial/lidar` also emits `gz.msgs.LaserScan`.
- **PASS:** official one-way bridge publishes ROS `/lidar/points` as
  `sensor_msgs/msg/PointCloud2`, without any conversion/processing node of ours.
  The Python probe only observes data for validation.
- **PASS:** `frame_id=lidar_link`, width 180, height 11, point step 32 bytes,
  row step 5,760 bytes, payload 63,360 bytes; little-endian, `is_dense=false`.
  XYZ and intensity are FLOAT32; ring is UINT16. There are **no per-point time
  fields**. Intensity was legitimately emitted but zero throughout the first
  cloud; this is not validated reflectivity.
- **PASS:** in the first Ogre2 measurement window, native and both ROS
  subscribers each received 216 clouds. All 216 native/ROS timestamp matches
  had identical payload hashes. Fields, nonfinite returns, and acquisition stamps
  were preserved. No unexpected filtering or fabricated timing fields were added.
- **PASS:** the two subscriptions belong to separate ROS nodes in the same
  observer process. This verifies independent subscriptions, not isolation
  between subscriber processes or RViz rendering.
- **PASS, with fidelity limits:** the target face appeared at x=1.99456–2.00722 m
  in the first Ogre2 cloud. Its 978 finite XYZ returns spanned three dimensions;
  1,002 nonfinite returns remained in the published cloud. This is a basic
  geometry/frame check, not an accuracy calibration. The fixture has no rover TF;
  `base_link -> lidar_link` still needs verification after mounting.
- **PASS for observed QoS:** runtime endpoint inspection reports BEST_EFFORT
  and VOLATILE. The bridge uses `SENSOR_DATA` and publisher queue 5, which selects
  KEEP_LAST/depth 5. DDS graph introspection reports history/depth **UNKNOWN**;
  do not claim those two values were independently measured from the graph.

The first Ogre2 run measured **11.111 Hz simulation time**, **10.798 Hz wall
time**, **22,000 point slots/s simulation time**, and **21,381 point slots/s wall
time**. The observed timestamp interval was 0.090 s despite requesting 11 Hz;
reporting the configured rate as the measured rate would be incorrect. The
simulation-time throughput is 1.85% above the provisional 21,600 target. Based
on the first static cloud, finite returns were approximately 10,867/s simulation
time; empty-space rays explain why this differs from the point-slot count.
No stamp interval exceeded 1.5 requested periods in the measured window, and
both subscribers matched native delivery counts. This is not a guarantee of
zero packet loss under other loads.

The Ogre2 confirmation run received 221 native clouds and 221 clouds at each
ROS subscriber during its measurement window, again with all matched payloads
identical. It measured 11.040 Hz wall time and 11.111 Hz simulation time.
Its CLI report confirms one PointCloud2 publisher, BEST_EFFORT/VOLATILE QoS,
and two subscriptions; history/depth remains UNKNOWN. This resolves the initial
CLI discovery miss, but does not resolve the separate shutdown abort.

The bridge preserves the native update stamp. Gazebo's
[GPU LiDAR update implementation](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8/src/GpuLidarSensor.cc)
assigns the simulation update time to the cloud, rather than providing individual
point acquisition times. Both observer nodes used simulation time; the first
Ogre2 run's ROS clock minus cloud stamp was 1/4/28 ms minimum/median/maximum
over received samples. This includes scheduling and topic-delivery effects, not
just sensor latency. Full point-time/LIO validation remains deferred.

### Reproduction, limitations, and decision

Local ignored evidence: `Rover/artifacts/lidar-m1-backend/`. Each trial directory
contains its SDF, bridge YAML, process logs, CLI output, resource samples, and
JSON summary; successful sensors also have native message captures.

From the repository root inside the devcontainer:

```bash
source /etc/rover/ros-env.sh
python3 Rover/artifacts/lidar-m1-backend/backend_probe.py lidar ogre2
python3 Rover/artifacts/lidar-m1-backend/backend_probe.py ray ogre2
python3 Rover/artifacts/lidar-m1-backend/backend_probe.py gpu_lidar ogre2
python3 Rover/artifacts/lidar-m1-backend/backend_probe.py gpu_lidar ogre
python3 Rover/artifacts/lidar-m1-backend/backend_probe.py none ogre2
# Confirmation and alternative shutdown-order evidence:
python3 Rover/artifacts/lidar-m1-backend/backend_probe.py gpu_lidar ogre2 confirm
python3 Rover/artifacts/lidar-m1-backend/backend_probe.py gpu_lidar ogre2 server-first server-first
```

The probe isolates ROS domain 185 and a per-trial Gazebo partition, and stops
its processes. Run trials sequentially. It is session-local instrumentation,
not the eventual supported startup command. Initial `ros2 topic info` calls
missed discovery; in-process endpoint/data checks succeeded. The probe now uses
`--no-daemon --spin-time 3` for explicit CLI discovery.

The existing launch's `--render-engine ogre` applies to **both server and GUI**, as
confirmed by installed `gz sim --help`. Merely putting Ogre2 in a sensor plugin
is therefore insufficient to guarantee the desired launch configuration.
Proposed opt-in integration will set `--render-engine-server ogre2` and preserve
the current GUI renderer with `--render-engine-gui`; the combined GUI/server path
still requires validation. No existing launch flags were changed in this step.

**USER DECISION RECORDED (§5):** the user approved the software-rendered
`gpu_lidar`/Ogre2 approach for opt-in integration on November 17, 2026. This uses
existing installed capabilities. Retaining a native CPU-only requirement would
block the tested standard acquisition path and require a separate investigation.
A custom CPU raycaster or changing simulator/version would be substantial,
unvalidated work and has not been implemented. Hardware integration remains
outside Milestone 1.

**Still NOT RUN:** mounted sensor, moving rover plus cloud, mount TF, RViz,
GUI/server renderer coexistence, and full-rover LiDAR overhead. These isolated
trials do not complete Milestone 1. The backend is approved but not integrated; no C&C or
drivetrain files changed, and no new production ROS node was introduced.
All trial simulation/bridge processes were stopped after validation.

## Component 4B: mount implementation — dimensions approved November 17, 2026

The existing chassis was rechecked: 200 × 70 × 35 mm, with `base_link` at its
center and the upper surface at z=17.5 mm. The user approved the following
dimensions for this toy simulation only; they do not describe the physical L1.

| Property | Approved provisional value |
| --- | --- |
| Stand base relative to `base_link` | x=75 mm, y=0, z=17.5 mm |
| Vertical cylindrical stand | diameter 8 mm, height 30 mm, mass 10 g |
| Cylindrical sensor housing | diameter 30 mm, height 20 mm, mass 30 g |
| Sensor center / `lidar_link` | x=75 mm, y=0, z=57.5 mm |
| Sensor roll/pitch/yaw | 0 / 0 / 0 radians |

At the approved pose, the housing reaches x=90 mm, within the chassis front
edge at x=100 mm; its y extent is ±15 mm, within the chassis sides at ±35 mm.
The stand bottom meets the chassis top and its top meets the housing bottom.
These analytical checks establish clearance at the approved pose only. Changes
to dimensions, offsets, or housing rotation require checking clearance again.

The mount uses fixed joints, matching visual/collision geometry, and
solid-cylinder inertias derived from configurable mass and dimensions. The
normal simulation keeps LiDAR disabled by default. Scan bounds, range,
density, and noise defaults are separate configuration decisions; the earlier
backend test settings do not automatically become production defaults.

### Changes and verification commands

- `Rover/config/sensors/lidar.yaml`: single source for approved mount values,
  masses, orientations, and `enabled: false`.
- `Rover/models/sensors/lidar_mount.xacro`: cylindrical stand and housing with
  valid inertias; fixed chain `base_link -> lidar_stand -> lidar_link`.
- `Rover/models/test_diff_drive_xacro.urdf`: includes the optional mount. Existing
  links, drivetrain interfaces, and controller configuration are unchanged.
- `Rover/launch/simulation/view_rover_launch.py`: validates YAML, passes scalar
  values into Xacro, and supports `lidar_enabled` and `lidar_config` arguments.
  No tuning values are duplicated in Xacro. Robot state publisher owns the
  fixed transforms; no separate static transform node was added.
- `Rover/tests/sensors/test_lidar_mount.py`: 15 configuration/model checks.

From the repository root **inside the devcontainer**, stop other simulations
and run one launch at a time:

```bash
source /etc/rover/ros-env.sh
# Mount preview only; component 4B does not publish /lidar/points yet.
ros2 launch Rover/launch/simulation/view_rover_launch.py lidar_enabled:=true
# Or preview the mount during the existing scripted C&C demonstration:
ros2 launch Rover/launch/cnc_sim_launch.py input_mode:=scripted lidar_enabled:=true
# While either enabled launch is running, inspect the composed transform:
ros2 run tf2_ros tf2_echo base_link lidar_link
# Run static configuration/model checks:
python3 -m pytest Rover/tests/sensors -q
```

`lidar_enabled:=true` overrides YAML for that launch; `false` disables it;
omitting the argument uses YAML. `lidar_config:=/absolute/path/lidar.yaml` selects
another configuration. Restart to apply edits. The argument-free
`bash Rover/scripts/start_rover.sh` keeps its existing behavior with the shipped
disabled configuration. No generated robot/world file is written into the
source directories. Enabling Xacro directly requires the validated launch
mappings; mount dimensions have no hidden numeric defaults.

### Component 4B results

- **PASS:** 15 pytest checks, including invalid/nonfinite input rejection,
  positive dimensions/masses, fixed-frame geometry, enabled/disabled behavior,
  and preserved existing robot elements.
- **PASS:** temporary YAML edit of mount x from 0.075 to 0.060 m changed the
  generated joint origin. Doubling housing mass doubled its computed inertia.
  Shipped configuration remained unchanged during these tests.
- **PASS:** disabled model matches the original HEAD description exactly after
  XML normalization. Enabling only adds the two mount links and two fixed joints.
- **PASS:** mounted Xacro expands and `gz sdf -p` / `gz sdf -k` reports `Valid.`.
  Converted SDF retains both mount collisions at their intended poses; total
  model mass is 0.740 kg, including the approved 40 g mount/housing addition.
- **PASS:** mounted view-only launch exposes static transforms with translation
  `(0.075, 0, 0.0325)` m from base to stand and `(0, 0, 0.025)` m from stand to
  LiDAR, both identity rotation. Their composition is the approved origin.
- **PASS:** mounted scripted C&C activates both controllers, reaches requests
  and outputs of ±0.30 m/s and ±0.75 rad/s, and ends with 20 consecutive zero
  request/output messages. Final wheel speeds were below `3e-15` rad/s.
  Gazebo's final pose was `(0.297295, 0.118500, 0.027500)` m, roll/pitch zero,
  yaw 0.775832 rad. The rover moved and ended upright; this is a short stability
  smoke test, not a comprehensive dynamics certification.
- **PASS:** mounted view and C&C launches and all their child processes exited
  cleanly. Measured RTF was 0.818 view-only and 0.832 C&C, with GUI processes
  included but no LiDAR acquisition.
- **PASS on retry / intermittent startup unresolved:** the default-disabled
  launch spawned the original rover, exposed no LiDAR TF, advanced `/clock`,
  kept controllers unloaded, and exited cleanly on retry with a fresh Gazebo
  partition. Its first attempt never exposed the world-creation service or
  clock and needed launch's SIGTERM escalation. No code changed between attempts;
  the cause is unestablished. Failed evidence is retained under
  `artifacts/lidar-m1-mount/default/initial-failure-*`; do not count that attempt
  as passing. The existing spawn callback also logged success after an interrupted
  create process returned zero; actual pose/clock evidence determined the result.
- **OBSERVED:** C&C logged two stale/invalid/future-stamp rejections during the
  scripted run; the baseline also exhibited this category of warning. Motion
  and final stopping succeeded; exact timing/performance equivalence is not
  claimed, especially with the additional 40 g mass.
- **NOT RUN:** human visual confirmation of stand appearance, live keyboard
  interaction, and mounted LiDAR acquisition. No sensor plugin, point bridge,
  or preprocessing node was added in this component. Backend shutdown findings
  remain open for the later acquisition/lifecycle integration.

Local evidence and session instrumentation: `Rover/artifacts/lidar-m1-mount/`.
The user review checkpoint is the mount preview above. Sensor settings and
acquisition integration are the next component, after this review.

## Acquisition preparation — November 18, 2026 (historical checkpoint)

Work resumed on `feature/lidar-integration` from mount commit `f67921d`.
At that checkpoint, the following pieces were implemented but not yet wired
into the launch. The next section records their subsequent integration:

- `models/sensors/lidar_sensor.xacro`: parameterized `gpu_lidar` attached to
  `lidar_link`, with scan values supplied by its caller and optional Gaussian
  noise. There are no numeric scan defaults in this macro.
- `config/sensors/lidar_bridge.yaml`: one-way native `/lidar/scan/points`
  PointCloudPacked to ROS `/lidar/points` PointCloud2, sensor-data QoS and queue
  depth 5; no frame rewriting or processing.
- `launch/simulation/lidar_world.py`: writes a caller-owned temporary world with
  exactly one Ogre2 Sensors system, preserving the original flat-world file.
- `tests/sensors/test_lidar_acquisition.py`: bridge-contract, world-preservation,
  and parameter/noise propagation checks. Together with mount tests,
  `python3 -m pytest Rover/tests/sensors -q` reports **19 passed**.

At that checkpoint, production scan defaults awaited user confirmation: proposed horizontal
360°, vertical −45° to +45°, 180 × 11 samples, 11 Hz requested rate, 0.05–20 m
range, and disabled noise. These values have not been added to `lidar.yaml`.
The sensor/bridge are not started by the existing launch, and no new live
point-cloud acceptance result is claimed. Launch integration and runtime checks
will form the next commit checkpoint after the scan settings are agreed.


## Component 4C — mounted acquisition, November 18, 2026

The user approved the proposed scan defaults. `config/sensors/lidar.yaml` now
supplies 180 × 11 samples, horizontal ±π, vertical ±π/4, 0.05–20 m range,
11 Hz requested rate, and no noise. This is a conventional grid simulation,
not a reproduction of the Unitree L1 scan pattern. The range remains provisional
until the physical PM/RM variant is identified.

Enabling LiDAR now adds the sensor to the mounted model, generates a temporary
world with the Ogre2 Sensors system, and starts the official one-way bridge.
The GUI keeps the existing renderer; only the enabled sensor server selects
Ogre2. The checked-in world remains unchanged, and launch removes its temporary
world when Gazebo exits. Default `enabled: false` retains the sensor-free model.

The one-shot `scripts/checks/check_lidar.py` subscriber waits for a cloud with
finite XYZ, valid layout, `lidar_link`, and a timestamp consistent with the
simulation clock. It then exits; it never processes or republishes data. Failure
to become ready within 60 wall seconds stops launch. This deadline is a startup
check, not a performance target. Unexpected bridge exit also stops launch.

### Review commands

Run in the devcontainer, from the repository root:

```bash
source /etc/rover/ros-env.sh
ros2 launch Rover/launch/simulation/view_rover_launch.py lidar_enabled:=true
```

Wait for `LiDAR ready: /lidar/points`. In another sourced terminal:

```bash
ros2 topic info /lidar/points --verbose --no-daemon --spin-time 3
ros2 run tf2_ros tf2_echo base_link lidar_link
```

Stop the view launch with Ctrl+C before testing scripted driving:

```bash
ros2 launch Rover/launch/cnc_sim_launch.py input_mode:=scripted lidar_enabled:=true
```

Expected behavior: forward/reverse motion and turns, then zero commands and
stopped wheels, with clouds continuing throughout. Ctrl+C stops the simulation.
For a manual RViz check, run `rviz2 --ros-args -p use_sim_time:=true`, set Fixed
Frame to `base_link`, and add RobotModel, TF, and PointCloud2 `/lidar/points`.
Set the cloud display Reliability to Best Effort and Durability to Volatile.
Use `/robot_description` for RobotModel, with Transient Local durability.
Human visual confirmation is still pending.

### Results at this commit checkpoint

- **PASS:** 29 sensor pytest checks, including YAML scan propagation, invalid
  scan rejection, enabled/disabled model preservation, world preservation,
  bridge configuration, and malformed/all-invalid cloud readiness rejection.
- **PASS:** integrated Xacro expands; `gz sdf -p` followed by `gz sdf -k` reports
  `Valid.`. The converter warns about the custom `gz_frame_id` extension but
  preserves it; the actual ROS frame is confirmed below.
- **PASS:** mounted scripted C&C produced 371 observed clouds, each 180 × 11,
  63,360 bytes, point stride 32 and row stride 5,760. Frame was `lidar_link`;
  fields were x/y/z/intensity FLOAT32 and ring UINT16. Finite returns ranged
  from 900 to 970 per cloud; invalid returns remain present.
- **PASS:** approved static transforms were present. Both controllers were
  active, requests and outputs reached ±0.30 m/s and ±0.75 rad/s, and the last
  20 observed requests/outputs were zero. Final wheel speeds were below
  `1.2e-17` rad/s. Launch and all child processes exited cleanly.
- **MEASURED:** C&C cloud rate was 9.374 Hz wall time / 11.111 Hz simulation
  time; observed clock RTF was 0.835. These include GUI and observer overhead
  and are a smoke measurement, not the final controlled performance comparison.
- **INITIAL PROBE FAILED:** the first daemon-backed QoS CLI call returned unknown
  topic despite successful cloud reception and a daemon-free topic list showing
  `/lidar/points`. Its failure is preserved in `cnc-qos.txt`.

- **PASS on daemon-free retry:** view-only launch exposed exactly one
  `/lidar/points` publisher with Best Effort / Volatile QoS. CLI history/depth
  remained UNKNOWN; depth 5 is configuration evidence, not graph confirmation.
  The observer received 233 clouds, with 900 finite returns each, at 9.234 Hz
  wall time / 11.112 Hz simulation time, observed RTF 0.821.
- **FAIL, shutdown remains unresolved:** view-only acquisition ran successfully,
  but its LiDAR bridge exited with code -6 during Ctrl+C shutdown. The other
  processes exited cleanly. The launch parent returned zero despite this child
  failure; parent exit status alone is insufficient acceptance evidence. This
  reproduces the prior bridge-abort category; its cause is not established.

Evidence: `Rover/artifacts/lidar-m1-acquisition/` (ignored local artifacts).
Shutdown reliability is the next component before full milestone acceptance.

Still pending for full Milestone 1 acceptance: mounted native/ROS byte-and-stamp
comparison with two consumers, controlled CPU/RSS/RTF comparison, live changed-YAML
propagation, repeated lifecycle/failure checks, default-launch runtime regression,
and human RViz/keyboard review. This component is a commit checkpoint, not a claim
that all milestone acceptance criteria are complete.

## Lifecycle investigation — November 18, 2026

Acquisition commit `e818070` is now the baseline. The installed bridge is
`1.0.24-1noble.20260921.043401`. Refreshing package metadata and running an APT
simulation found `1.0.25-1noble.20261105.201232`; upgrading it would change only
`ros-jazzy-ros-gz-bridge`, with no additions or removals. No package upgrade has
been applied at this checkpoint; the shared-dependency change awaits the user's
answer.

The official [Jazzy changelog](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/CHANGELOG.rst)
records an ownership-cycle fix in 1.0.25. The related
[upstream issue](https://github.com/gazebosim/ros_gz/issues/951) describes bridge
objects surviving into middleware teardown and intermittent shutdown crashes.
This is a candidate explanation, not an established diagnosis of our allocator
and mutex failures. A separate explicit-shutdown fix was subsequently
[backported to Jazzy](https://github.com/gazebosim/ros_gz/pull/991); do not assume
all later fixes are included in the 1.0.25 package.

`tests/sensors/test_lidar_lifecycle.py` adds six opt-in real launch checks:
three enabled view launches, scripted C&C startup/shutdown, bridge SIGTERM causing
whole-launch shutdown, and default-disabled startup/shutdown. Each requires
clean child exits, absence of escalation, no surviving recorded child PIDs,
and removal of the enabled launch's temporary world directory. Tests are serial;
they use ROS domain 186 and separate Gazebo partitions. They require a working
display and built `rover_control` package.

```bash
source /etc/rover/ros-env.sh
ROVER_LIDAR_RUNTIME_TESTS=1 python3 -m pytest Rover/tests/sensors/test_lidar_lifecycle.py -v
```

Normal `python3 -m pytest Rover/tests/sensors -q` skips these expensive runtime
tests. Initial verification reported 29 passed / 6 skipped.

Three initial quick shutdown trials passed on unmodified 1.0.24. These do not
invalidate the earlier longer-run crash. An expanded trial had a test-instrumentation
error: `/proc` arguments did not retain the temporary-world path after Gazebo
rewrote its process title. The corrected harness gives each launch a private
`TMPDIR` and checks that directory directly. Those instrumentation failures are
not counted as rover failures or acceptance passes.

The expanded trial also exposed a distinct early-interruption issue: stopping
the default launch immediately after spawn can stop the robot description
publisher while `gz_ros2_control` is still initializing. Gazebo then remained in
its initialization wait and required SIGKILL escalation. The ready-state test
now waits for controller-manager initialization; early-interruption robustness
remains an explicit unresolved case, not a passing result.

Local evidence: `Rover/artifacts/lidar-m1-lifecycle/`, including the failed
instrumentation/early-interruption run under `before-full/`.

The corrected suite passed **6/6** on the unchanged 1.0.24 package in 31.42 s
(`before-corrected/`). These are ready-state smoke checks, not a resolution of
the intermittent crash or the early-interruption failure. C&C coverage here ends
after its scripted source starts; the earlier acquisition test supplies the
full motion-and-stop evidence. Package-update validation remains pending.


## Approved bridge update — November 18, 2026

The user approved the update. APT upgraded only `ros-jazzy-ros-gz-bridge` from
`1.0.24-1noble.20260921.043401` to `1.0.25-1noble.20261105.201232` in the existing
ARM64 devcontainer; no packages were added or removed. The initial execution
request timed out in automatic approval review before execution; its authorized
retry completed successfully.

`.devcontainer/Dockerfile` now checks that the installed bridge is at least
1.0.25 before completing the image build. The check permits newer official
versions and works across architectures; it does not pin the ARM64 build suffix.
A full image rebuild has not been performed in this validation session.

Team members who run the simulation should pull this change and rebuild their
devcontainers, or update just the bridge in their existing container. Merely
pulling Git changes or reopening a container does not upgrade installed packages.
Instructions are in [the devcontainer quickstart](devcontainer_quickstart.md#lidar-bridge-update-november-2026).
People only editing/reviewing code do not need a container update for that work.

The lifecycle suite now adds a seventh case: leave the view simulation running
for 30 seconds after cloud readiness, then check shutdown and temporary-world
cleanup. This complements the three quick view trials and prior motion evidence.

**PASS:** all 36 sensor tests (29 configuration/readiness checks plus seven live
lifecycle cases) passed in 67.05 seconds on bridge 1.0.25. Every recorded launch
child exited cleanly, and temporary sensor-world directories were removed.
The Dockerfile's version comparison accepts the installed package and rejects
1.0.24. Evidence is under `Rover/artifacts/lidar-m1-lifecycle/after-update/`.

The shutdown abort did not reproduce in these trials. Because the old package
also passed quick trials, this result does not prove the intermittent failure
is eliminated. The separate early-startup interruption case remains unresolved.
Full milestone data-equivalence, performance, and human visual acceptance remain
pending as listed above.

## Early-startup shutdown — November 18, 2026

The original default-launch failure was reproduced: interrupting immediately
after spawn stopped the description publisher before controller initialization
completed, leaving the server waiting until SIGKILL. Keeping that publisher alive
removed this dependency failure but exposed a second problem in the combined
Gazebo command's GUI/server shutdown. Increasing its deadline alone was not
sufficient: the wrapper still force-killed its GUI. Failed trials remain under
`Rover/artifacts/lidar-m1-lifecycle/early-*`; their successful parent exit statuses
are not counted as clean child shutdown.

The launch now supervises the Gazebo GUI and server separately and shuts them
down in dependency order: **GUI, then server, then robot description publisher**.
The GUI may miss a termination request while loading its event loop, so launch
retries graceful SIGTERM every 0.25 seconds until it exits. Existing bounded
SIGTERM/SIGKILL fallback remains enabled. The server waits at most 18 seconds for
the GUI, and the publisher waits at most 35 seconds for the server before its own
normal shutdown begins. These are failure bounds, not startup delays.

A small exec helper puts those three processes outside the terminal's Ctrl+C
process group while preserving each PID. Launch then delivers their signals in
order. The callbacks use Jazzy's protected `ExecuteLocal._shutdown_process`
hook; keep the real lifecycle tests when upgrading ROS launch.

Readiness starts alongside the bridge, so it is not starting a Python interpreter
at the model-spawn interruption point. It handles cancellation during imports
and ROS startup without claiming a valid cloud. C&C's controller-activation
callback now checks whether launch is shutting down before starting command
sources. Neither the gateway nor its command contracts change.

The test harness now checks escalation case-insensitively (including Gazebo's
own `Escalating to SIGKILL`), uses separate ROS domains 180–190, and includes
four early cases: default-disabled, LiDAR-enabled, C&C, and a pseudoterminal
Ctrl+C that exercises interactive signal delivery. All four passed in 10.06 s
under `early-full-order/` before the full regression run.

During investigation, a stale display cookie caused a separate GUI authentication
failure. The existing host display-preparation script restored it. A server left
by that failed combined-wrapper trial was identified by its test-specific Gazebo
partition and stopped; it had contaminated a later controller-service probe.
Those trials are excluded from acceptance evidence.

**Full-regression result: 39 passed, 1 failed in 87.31 s.** The early C&C case
still intermittently strands the GUI during startup; the 15-second escalation
path ended it with SIGKILL. Server and description publisher then exited normally.
Thus the initial four early-case passes do **not** establish reliable clean early
shutdown. Evidence: `final-ordered-shutdown/`. The strict failure is retained;
it is not marked xfail or weakened into a pass.

On 2026-11-19, the user accepted documenting this remaining GUI limitation and
continuing LiDAR validation. The shutdown-order changes remain available for
review and commit; reliable clean shutdown during GUI startup is still unmet.
No further package changes have been made for this investigation.

The independent full scripted-driving regression passed with the candidate:
376 clouds in `lidar_link` (180 × 11; 63,360 bytes), both controllers active,
requests/outputs reaching ±0.30 m/s and ±0.75 rad/s, and the final 20 commands
zero. Final wheel speeds were below `3.3e-15` rad/s. The observed cloud rates
were 9.360 Hz wall / 11.111 Hz simulation time; observed RTF was 0.833. All child
processes exited cleanly, and a process scan found no remaining simulator or
rover processes. Evidence: `Rover/artifacts/lidar-m1-shutdown/`.

That run logged one initial stale/invalid/future-stamp rejection, a controller
command timeout, and a zero-timestamp warning. Motion and final stopping passed;
this does not establish startup command-timing equivalence or resolve the
separate early GUI interruption failure.

### Mounted native/ROS equivalence — 2026-11-19

Added `Rover/scripts/checks/check_lidar_equivalence.py`, a subscriber-only check
that starts one Gazebo observer and two independent ROS subscriber processes.
It compares acquisition timestamps, frame, field names/types/offsets/counts,
dimensions, strides, endianness, density flag, byte length, and SHA-256 of the
entire payload. Thus invalid returns, padding, intensity, and ring bytes are
included without filtering. Gazebo and ROS datatype enum numbers differ; the
check compares their type names. An initial checker run incorrectly compared
numeric enum values; its evidence is retained in `initial-enum-check/`.

Run with a LiDAR-enabled production launch already running, from another sourced
devcontainer terminal with the same ROS domain and Gazebo partition:

```bash
python3 Rover/scripts/checks/check_lidar_equivalence.py /tmp/lidar-equivalence
```

The default capture lasts 30 wall seconds per observer. Discovery and exit edges
are excluded by comparing only the intersection of their timestamp ranges.
Inside that window, missing or extra ROS stamps fail the check, as do differing
clouds. At least 100 common clouds spanning 10 simulation seconds are required.
Best-effort QoS can legitimately lose samples under load; this strict check
reports such loss rather than hiding it.

**Mounted production view-launch result: PASS.** Three distinct observer PIDs
captured 287 native / 275 ROS-1 / 287 ROS-2 clouds overall. All three captured
exactly **271 clouds in the common 24.3 simulation-second window**, with zero
missing/extra stamps or metadata/payload mismatches. Clouds were 180 × 11,
63,360 bytes, `lidar_link`, little-endian, non-dense; fields were XYZ and intensity
FLOAT32 plus ring UINT16. Evidence is in the ignored local directory
`Rover/artifacts/lidar-m1-equivalence/` (`summary.json`, three captures, launch log).
All launched children exited cleanly; a process check found no remaining
simulator, bridge, description publisher, or observer processes.

The existing mount/acquisition checks also passed: **29 tests in 0.43 s**.
A direct check using real Gazebo/ROS message classes confirmed datatype
normalization and detection of an altered payload. This validates delivery and
preservation for this run, not guaranteed lossless best-effort transport.
Controlled mounted performance comparison, live configuration propagation,
and RViz/human visual acceptance remain separate pending items. The earlier
startup GUI shutdown limitation remains open.

### User verification after container rebuild — 2026-11-19

The user reported successful acquisition readiness in the rebuilt container:
finite XYZ, `lidar_link`, valid layout, and simulation clock. They then confirmed
that RViz's PointCloud2 status was good and points were visible, and that the
RobotModel appeared. Ground alignment/orientation was not explicitly confirmed.
During the scripted C&C run, they confirmed both rover motion/final stopping in
Gazebo and continued PointCloud2 display with good status in RViz.

The user also ran the equivalence checker and supplied its passing summary.
Three independent observer PIDs captured 275 native / 263 ROS-1 / 276 ROS-2
clouds overall. In the common **23.636 simulation-second window**, all three
captured **261 matching clouds**, with no metadata/payload mismatches or
missing/extra ROS stamps. The example cloud was `lidar_link`, 180 × 11,
63,360 bytes, with XYZ/intensity FLOAT32 and ring UINT16, little-endian and
non-dense. Different overall totals include discovery/capture edges outside
the comparison window and are not used as evidence of dropped clouds within it.
These are user-reported observations and supplied output, not an additional
agent-operated run.

For configuration propagation, the user made a temporary YAML copy with
`scan.horizontal_samples: 90`, launched with `lidar_config:=/tmp/lidar-test.yaml`,
and reported `/lidar/points` width **90**. This confirms that horizontal sample
configuration propagates through YAML, launch/Xacro, Gazebo, and the bridge.
Other settings were not individually varied in this manual check. The
repository's configuration remains at 180 horizontal samples. Controlled mounted
performance comparison remains pending; startup GUI shutdown remains a known
limitation.

The user then relaunched without the temporary configuration and confirmed that
the cloud width returned to **180**. Default restoration is verified.

### Reproducible mounted performance measurement

`Rover/scripts/checks/check_lidar_performance.py` attaches to exactly one running
view-only rover launch. It publishes nothing, starts/stops no simulator, and uses
Linux `/proc` with the existing ROS Python packages (no added dependency).
It waits five wall seconds for discovery/warmup and measures for 30 wall seconds.
It checks that the expected simulator processes and LiDAR mode are present and
that the process tree remains stable during capture.

For a comparison, close RViz and keep the rover stationary, the Gazebo camera
view the same, and other workload comparable in both runs. With the default
LiDAR-enabled view launch running:

```bash
python3 Rover/scripts/checks/check_lidar_performance.py enabled /tmp/lidar-enabled-performance.json
```

Stop that simulator, relaunch the same view launch with `lidar_enabled:=false`,
and repeat:

```bash
python3 Rover/scripts/checks/check_lidar_performance.py disabled /tmp/lidar-disabled-performance.json
```

Each JSON file retains the summary, process commands/PIDs, CPU/RSS samples,
clock samples, and cloud arrival/acquisition samples. CPU is measured from
process user/system time: 100% means one logical CPU, so totals may exceed 100%.
RSS is summed resident memory and can count shared pages more than once.
Server, GUI, description publisher, clock bridge, LiDAR bridge, and other launch
children are reported separately. The observer and RViz are outside the process
totals, though running them can still affect machine load. RTF is advancing
`/clock` time divided by monotonic wall time. Cloud rates and point throughput
include all organized cloud entries, including invalid returns; they do not
measure only finite hits. Maximum acquisition-stamp gap is reported without
asserting a dropped-publication count. There are no invented performance
pass/fail thresholds.

A three-second enabled-mode smoke check with two-second warmup succeeded in the
rebuilt container while the user's simulator/RViz were running. This verified
the instrument, not a controlled performance comparison.

### User-supplied paired performance results — 2026-11-19

The user ran the same checker for 30 wall seconds with LiDAR enabled and then
disabled after restoring the default 180-column configuration. The procedure
specified closed RViz, a stationary view-only rover, and the same camera view.
These are single sequential runs, not repeated trials or an isolated causal
benchmark. The results below come from the summaries supplied by the user.

| Measurement | LiDAR disabled | LiDAR enabled |
| --- | ---: | ---: |
| Capture duration, wall seconds | 30.001 | 30.000 |
| Simulation real-time factor | 0.8895 | 0.8746 |
| Summed mean RSS, MiB | 694.79 | 1,002.69 |
| Summed mean CPU, percent of one logical CPU | 292.32 | 287.27 |
| Gazebo server mean CPU, same units | 25.33 | 31.97 |
| Gazebo GUI mean CPU, same units | 260.05 | 244.00 |
| LiDAR bridge mean CPU, same units | absent | 3.73 |
| Gazebo server mean RSS, MiB | 181.38 | 433.25 |
| LiDAR bridge mean RSS, MiB | absent | 51.32 |
| Received clouds | 0 | 289 |
| Cloud rate per wall second | not applicable | 9.619 |
| Cloud rate per simulation second | not applicable | 11.000 |
| Entries per cloud, including invalid returns | not applicable | 1,980 |
| Entries per wall second | not applicable | 19,045 |
| Entries per simulation second | not applicable | 21,781 |

Observed summed RSS increased **307.90 MiB**. RTF decreased by 0.0149,
equivalent to 1.49 percentage points of real-time speed (about 1.67% relative).
Gazebo server CPU increased by 6.63 percentage points of one core; the LiDAR
bridge used another 3.73. GUI CPU varied by roughly 16.05 points in the opposite
direction, making overall CPU slightly lower in the enabled run. This is not
evidence that enabling LiDAR saves CPU. Summed RSS includes shared-page double
counting and the observed memory difference includes both the sensor/rendering
setup and bridge.

The enabled cloud frame was `lidar_link`; maximum observed acquisition-stamp gap
was 0.091 simulation seconds. This does not independently prove a zero loss or
latency guarantee. No clouds were observed in disabled mode, as expected. The
user's capture files were `/tmp/lidar-enabled-performance.json` and
`/tmp/lidar-disabled-performance.json` inside their container; those temporary
files are not committed evidence. The supplied summaries are recorded here.

Initial mounted performance reporting is complete. No performance acceptance
threshold has been set, so these figures are reported rather than labelled a
performance pass/fail. The startup GUI shutdown limitation remains open, and
ground alignment/orientation still needs explicit visual confirmation before
claiming that part of the visual acceptance checklist.

### Inspecting decoded points

`PointCloud2.data` is a packed byte buffer rather than a YAML list of XYZ
objects. The field definitions specify how to interpret each point's bytes.
The ROS CLI's `--no-arr` option deliberately hides the payload array. To inspect
actual point coordinates from a running LiDAR-enabled simulation:

```bash
python3 Rover/scripts/checks/inspect_lidar_points.py
# Print every finite XYZ hit from one cloud:
python3 Rover/scripts/checks/inspect_lidar_points.py --limit 0
```

This subscriber uses the installed `sensor_msgs_py.point_cloud2.read_points_list`
decoder. It prints frame, acquisition time, entry/finite/invalid counts, and
XYZ coordinates in metres. It waits at most 15 seconds for one message and then
exits. Invalid entries are omitted only from this terminal display; the topic's
data is not changed or republished. Consumers can decode other fields or retain
invalid entries according to their own needs. An initial live decoding check
received 1,980 entries, including 900 finite hits, and printed actual XYZ values.
