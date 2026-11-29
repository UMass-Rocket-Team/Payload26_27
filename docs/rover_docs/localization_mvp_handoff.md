# Codex Implementation Handoff — Rover Localization & Odometry MVP

**Project:** UMass Rocketry IREC Payload Rover  
**Environment:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim, C++17; existing Dev Container; ARM64 deployment target (Raspberry Pi 5).  
**Status:** Architecture design complete enough to begin staged implementation; runtime validation outstanding.  
**Objective:** Integrate Point-LIO with the existing rover, provide trustworthy local body odometry and preserve independent wheel odometry, with minimal changes when moving from simulation to physical hardware.

## 0. Instructions to Codex — mandatory execution protocol

You are the implementation and testing agent. Work interactively with the rover software lead. **Start with the IMU audit below, not Point-LIO installation. Do not implement the entire handoff in one pass.** Implement and test one component at a time in order A–G. The first task is read-only inspection and runtime verification of the teammate's IMU integration on the current checkout. The uploaded design-time repository predates that integration; the live checkout is authoritative.

### Stop gates

1. Before editing, inspect `AGENTS.md` (if present), README, current branch, git status, existing code, docs, build/test workflow, and ownership boundaries. Preserve unrelated user changes. Report blockers; never reset, overwrite teammate work, switch branches with dirty changes, or commit to main.
2. At **every** explicit VERIFY item or meaningful experimental result, stop and report evidence to the user before choosing an implementation that depends on it. Batch closely related measurements into one report when appropriate, but never silently choose between materially different alternatives. This includes passing results, not only failures.
3. Before each component's edits, report intended changes and unresolved decisions. Ask for approval of consequential choices (fork selection, schema changes, new nodes, parameter defaults, TF ownership implementation, test tolerances, dependency patches, scope changes). Do not ask again about decisions already approved unless evidence contradicts them.
4. After each component, run its tests and relevant regressions, present a checkpoint report, and **end the turn**. Wait for explicit approval to start the next component. Do not treat a successful build as proof of runtime behavior. Do not mark a component passed if required tests were blocked.
5. If required IMU work is absent or broken, report the exact missing capability, evidence, and recommended owner/action. Do not invent simulated IMU data to fake integration success, silently replace the teammate's implementation, or proceed to LIO validation. Offer narrowly scoped fixes for approval. If the user elects to defer a gate, record the exception and what remains unverified.
6. Keep a durable progress log (suggested `docs/rover_docs/localization_validation.md` or existing equivalent) with decisions, commands, configurations, results, and next gate. Resume from it after a new session; don't repeat passed work without reason.

Use this checkpoint format:

```text
Component / verification gate:
Status: PASS | FAIL | BLOCKED | PARTIAL (with reason)
Observed repository/runtime evidence:
Implementation changes (files and reasons):
Commands executed and actual results (including exit codes):
Measurements / artifacts and reproducibility context:
Regressions and skipped tests:
Discrepancies, limitations, and remaining risks:
Decision required (options, recommendation, tradeoff):
Next proposed step:
STOP — wait for user response.
```

Use existing build tools and tests; don't hide failures, weaken assertions to pass, or report tests not executed. Keep changes small, reviewable, and scoped. Follow repo Git rules (task branch, small PRs, owning-workstream review, `colcon build` and `colcon test` before PR); do not push or create PRs without user authorization. Use plain testable C++ logic and thin ROS wrappers where custom production code is necessary. Python for launch/testing/analysis. Prefer native package configuration, then remapping, then narrowly scoped custom code. No redundant abstraction layers.

## 1. Architecture and scope

### Agreed design

```text
 Simulation                                  Physical rover (later)
 Gazebo LiDAR + bridge                       Unitree L1 driver
 Gazebo external IMU + bridge                Dedicated IMU driver
 Gazebo joints + gz_ros2_control              MCU/encoder ros2_control plugin
       |                                              |
       +--------- stable ROS interfaces -------------+
                      |
 /lidar/points --> [sim-only compatibility conversion IF needed] --+
 /imu/data ---------------------------------------------------------+--> Point-LIO
                                                                         | tightly coupled
                                                                         | Kalman estimation
                                                                         | bounded local geometry
                                                                         v
                                                         [body output conversion IF needed]
                                                                         |
                                                          /odom + odom -> base_link
                                                                         |
                                                          Future navigation / mission manager

 ros2_control joint feedback --> diff_drive_controller --> /diff_drive_controller/odom
                                                               (independent comparison)

 Future only: LIO odom + wheel odom --> optional robot_localization
              GPS/global correction --> separate global localization / map -> odom
```

- Use Point-LIO, not FAST-LIO2. Do not revisit the algorithm choice without a verified blocker; prior FAST-LIO2 incompatibility rationale was not independently verified in this design discussion.
- Use the separate rover IMU, never the Unitree L1 internal IMU. No IMU-free LIO development path.
- Multi-stage fusion architecture: tightly coupled LiDAR/IMU now, optional loosely coupled wheel/LIO fusion later. Point-LIO performs its own filtering, matching, bias/state estimation and local mapping. No custom Kalman filter or `robot_localization` in this MVP. Future fusion must account for correlation and not double-count the same IMU measurements.
- Preserve existing C&C and raw LiDAR interfaces; localization is opt-in and does not change standalone defaults. No custom wheel-odometry adapter. MCU is expected to handle actuation and encoder feedback, not complete rover odometry.
- One authoritative TF publisher per transform, one parent per child. Keep estimator-specific frames truthful and avoid publishing duplicate estimates on canonical topics.
- Design for future mission manager ownership of startup and health. Healthy sensor streams must remain independently available on failure; loss of one sensor must not crash the whole rover. Automatic fallback, degraded operation, estimator switching and safety policy are separate future design work.
- Out of scope: physical driver implementation/calibration/clock synchronization, physical motor interface, GPS, global SLAM/loop closure, exploration coverage map, Nav2, autonomous mission manager, complete runtime health/recovery system, recreation of Unitree scanning pattern. The existing README specifies offline terrain mapping; Point-LIO's local geometry is required for estimation and is not that offline mission map.

### Design-time baseline (verify against current branch)

The supplied repository snapshot included `Rover/config/drivetrain/tracked_rover_controllers.yaml`, `Rover/config/sensors/lidar.yaml`, `lidar_bridge.yaml`, sensor Xacros under `Rover/models/sensors/`, `Rover/launch/cnc_sim_launch.py`, `Rover/launch/simulation/view_rover_launch.py`, `Rover/rover.repos`, and `.devcontainer/`. It used tracked left/right joints, not the older four-wheel model assumed by the October roadmap. Do not rewrite the rover model to fit older notes. Existing docs include C&C and LiDAR validation and a prior C&C Codex handoff. Inspect current IMU work rather than assuming it matches this snapshot.

## 2. Component A — Sensor interfaces (FIRST TASK)

### A0 — VERIFY teammate IMU integration before any implementation

Inspect current commits, configuration, launch flags, URDF/Xacro sensor link and mounting, Gazebo sensor and bridge settings, ROS topic/type, QoS, clock semantics, raw measurement conversion, rate, noise and covariance, tests and docs. Trace the complete path from the simulated sensor to ROS subscriber. Determine if the physical IMU driver exists, but do not require it or change it now. Review design quality: ownership, modularity, configurable frequency, compatibility with both sim/hardware, unnecessary wrappers, frame axes and actual data semantics. Check for accidental use of the Unitree integrated IMU or gravity-compensated acceleration.

Build/source workspace as required by current setup. Run existing IMU and LiDAR tests and bounded headless runtime checks with both sensors enabled. Observe actual messages, not just topic registration. Use existing C&C to turn and move the rover where necessary. Report actual rates in simulation time, timestamp gaps and wall throughput separately if simulation is slower than real time. Check stationary gravity and turn sign. Verify TF and timestamp common domain. Inspect the existing integration before suggesting changes. **STOP after A0 report for approval**, even if the IMU works. If missing or failing, identify exact fixes and whether teammate review is required.

### A1 — Interface contracts

| Interface | Contract |
|---|---|
| LiDAR | `/lidar/points`, `sensor_msgs/msg/PointCloud2`, `lidar_link` |
| IMU | `/imu/data`, `sensor_msgs/msg/Imu`, `imu_link` |
| IMU gyro | raw three-axis angular velocity, rad/s |
| IMU accelerometer | specific force in m/s², gravity retained. The flat simulation world yields +9.8 m/s² on Z when upright and stationary. |
| IMU orientation | Gazebo publishes a quaternion. A physical driver may omit orientation by setting the first orientation covariance entry to -1. |
| IMU frequency | 100 Hz simulation default, configurable in `Rover/config/sensors/imu.yaml` |
| IMU mount | Simulation defaults to the `base_link` origin with zero relative rotation. Mounting stays configurable. Derive estimator extrinsics from the robot model. |
| Simulated noise | Zero injected IMU gyro, IMU acceleration, and LiDAR range noise at this stage |
| IMU covariance | Current simulation publishes all zeros, which ROS interprets as unknown. Verify Point-LIO noise settings separately. |
| Time | Preserve acquisition timestamps. Simulated sensors use the shared Gazebo ROS `/clock`. |
| Axes | right-handed ROS conventions, data expressed in actual named frame |
| QoS | retain LiDAR SENSOR_DATA, initial IMU SENSOR_DATA; verify actual offered/requested reliability and queue depth |

Existing LiDAR baseline: `gpu_lidar`, 11 Hz nominal and configurable, 180 horizontal × 11 vertical samples (1980 nominal points/cloud), provisional 20 m range, raw XYZ/intensity/ring fields, Gazebo `/lidar/scan/points` bridged to `/lidar/points`, opt-in launch. Recheck runtime fields and settings. Preserve raw cloud for other consumers. Do not create a generic sensor wrapper or duplicate teammate acquisition tests. One source per sensor topic per run. Point-LIO handles asynchronous rates; exact timestamp equality between LiDAR and IMU is unnecessary.

Verify subscriber QoS: a reliable-only subscriber cannot connect to a best-effort publisher. Prefer appropriate native subscription settings; measure drops and gaps; don't assume QoS depth or loss is harmless. Enable sensors explicitly in localization simulation bringup while preserving existing C&C and LiDAR modes. Any necessary deviation from the agreed topic contract must be reported for approval.

### A acceptance tests

Both sensors publish simultaneously; actual schema, frames, finite measurements, gravity/rotation signs, acquisition stamp ordering/coverage, configurable rates, QoS compatibility and TF are verified. Validate reasonable rate tolerance accounting for simulation time. Run existing C&C and LiDAR regression checks. Example probes (adapt to repo): `ros2 topic info /imu/data -v`, `ros2 topic hz /imu/data`, `ros2 topic echo /imu/data --once`, corresponding LiDAR probes, `ros2 run tf2_ros tf2_echo base_link imu_link`. Use a bounded programmatic subscriber for repeatable tests. STOP with results.

## 3. Component B — Point-LIO selection and LiDAR input compatibility

### B1 — VERIFY both candidate implementations

Evaluate both, at explicit commits, in isolated temporary workspaces/builds so packages with identical names do not collide:

- https://github.com/dfloreaa/point_lio_ros2 (Humble documented, explicit Unitree support)
- https://github.com/porterclev/point_lio_unilidar_ros2 (Jazzy port, work-in-progress claims)

Official ROS1 reference: https://github.com/unitreerobotics/point_lio_unilidar (not a candidate to deploy directly).

Inspect maintenance/license, build dependencies, Jazzy build and runtime, C++/PCL/Eigen compatibility, ARM64 support (test on actual available architecture; distinguish cross-build from execution), external IMU subscription/mode and units, native Unitree schema, QoS, time conversion, simultaneous point handling, initialization, map bounds, output pose/twist/covariance semantics and TF controls. Both candidate Unitree handlers were reported to read per-point `time`; confirm actual code at pinned commits. Check whether L1 time field units/reference and point schema match actual driver source; physical runtime is deferred. Do not copy built-in IMU defaults. Use a small runtime smoke test with real simulated IMU and representative cloud data, not just a build. Present a comparison matrix, evidence, required patches and recommended fork/commit. **STOP for selection approval before permanent dependency changes.** If no candidate works, report why; do not silently switch algorithms.

### B2 — VERIFY snapshot timing and schema

Gazebo's current conventional grid is believed to produce simultaneous snapshots with a cloud timestamp and no per-point timing. Confirm this via sensor/bridge implementation and runtime output. Real L1 points are acquired sequentially with individual acquisition offsets. Verify exact expected field names, datatypes, offsets, counts, endianness, time units and header reference, ring semantics, validity flags and estimator buffering assumptions. Confirm zero offsets are semantically correct *and* can be processed through actual Point-LIO without stalls or invalid state. Test cloud ingestion in stationary and moving runs. Report evidence and STOP before deciding on conversion.

### B3 — Conditional C++ simulation adapter

Prefer native snapshot support, then configuration/remapping. Only if needed and approved, implement a minimal simulation-only C++ ROS node:

- Input `/lidar/points`; output `/localization/lidar/points`; both PointCloud2; one output per valid input cloud, original acquisition stamp/frame and XYZ geometry preserved.
- Add/convert only required fields to exact selected fork schema, including zero relative time for verified simultaneous snapshots. Respect point/row strides, organized clouds, offsets, padding and endianness; validate sizes and datatypes, handle NaNs/empty/malformed clouds safely; preserve original raw topic. Avoid unnecessary copies where practical.
- No interpolation of fake sequential times, ring-based timing guesses, coordinate transforms, filtering, deskew or fusion. Do not recreate L1 scanning pattern. Do not modify estimator math to force acceptance.
- Hardware should bypass the node through input-topic configuration if driver output is natively compatible. Hardware schema mismatch is future work, not a reason to install a generic adapter now.
- If equal timestamps fail, report the blocker and alternatives (supported instantaneous-input configuration or higher-fidelity time-resolved sensor simulation); no fabricated timing. Obtain approval before scope change.

Tests: unit tests for binary layout, exact field types/values, headers, XYZ, organized/padded inputs, invalid/empty input; integration throughput/QoS and actual estimator ingestion, hardware-bypass launch configuration, raw LiDAR regressions. Benchmark overhead. STOP with results before C.

## 4. Component C — Calibration and synchronization

Use mounting geometry in robot model/shared sensor config as single source of truth. Derive IMU-frame LiDAR transform `inverse(base_T_imu) * base_T_lidar` from actual expanded URDF/Xacro including intermediate LiDAR mount links, sensor axes and offsets; do not mistake stand bottom for sensor origin. Verify selected fork's `extrinsic_T`, `extrinsic_R` convention, matrix order, units and parameter names. Prefer derivation at bringup with existing helpers; if static parameter duplication is unavoidable, propose consistency check and obtain approval. Disable online extrinsic estimation initially (known sim geometry, planar motion may not constrain all degrees of freedom). Physical measured calibration deferred.

Simulation uses Gazebo `/clock`; propagate configurable `use_sim_time=true` to consumers. Hardware later uses false and drivers provide common acquisition time domain. Preserve acquisition stamps, no restamping on callback. Configurable IMU-LiDAR offset, zero in sim if verified; confirm sign/units. Use native Point-LIO buffering/state propagation, no exact-match requirement or custom sync node. Verify that IMU spans required cloud acquisition interval, delays/gaps do not silently corrupt estimates, pause/reset/backward jumps are handled (restart if required). **Physical clock/driver behavior and offset/drift/jitter investigation explicitly deferred until hardware arrives.** Do not implement speculative synchronization.

Use actual raw specific force, gyro units, axes and saturation limits. Configure noise/bias/range using selected estimator's parameters; VERIFY whether ROS covariance is consumed or ignored. Start nominal simulation, then configurable noise/bias experiments. No custom IMU filter/bias estimator/calibration node. Initialize stationary; no hardcoded sleep.

Tests: known transform including nonzero rotation and intermediate link, config/model consistency, gravity and turn signs, common clock and measurement coverage, missing/delayed IMU, clock reset, nominal stationary startup when estimator available. If some tests require D, explicitly carry them as pending checks to D; do not claim pass. Report actual calibration values and parameter mappings; STOP before D.

## 5. Component D — Integrate Point-LIO

### D1 — Dependency and configuration

After B approval, pin only the chosen verified commit in existing `Rover/rover.repos` (vcstool manifest). Example from `Rover/`:

```yaml
repositories:
  point_lio:
    type: git
    url: <approved_url>
    version: <approved_full_commit_sha>
```

```bash
mkdir -p src/external
vcs import src/external < rover.repos
colcon build --symlink-install
source install/setup.bash
```

Follow actual dependency setup, use rosdep/system packages as appropriate, update Dev Container reproducibly if needed. Manifest key is relative to import destination; avoid `src/external/external/`. Do not commit vendored checkout, build artifacts, or both forks. Report any upstream patch needed before applying; prefer configuration; make approved patches reproducible and documented. Follow repository package/resource installation conventions.

Rover-owned YAML/config outside upstream tree. Share baseline across sim/hardware, separate only genuine overrides. Explicit external IMU topic and correct mode; configure sensor schema, time offset, noise, fixed extrinsics, range and internal filtering. Use documented algorithm defaults adapted to actual sensors, not blind defaults from integrated IMU. No extra PCL filter or custom estimator. Document parameter semantics and changes.

### D2 — VERIFY output rate, map size and compute tradeoffs

Use native downsampling and bounded local map. Keep internal local map active; optional external registered clouds/map/path debug publishing configurable and disabled when unnecessary. Disable disk PCD/map saving by default. Local estimator map is not mission coverage history. Spatial bound alone does not guarantee bounded memory; measure RSS, retained point count and eviction behavior.

Provisional experiments only (not approved production defaults): 20 m detection range, 100 m map cube side, 0.2 m map voxel, 0.1 m scan voxel; compare map side 100/150/200 m and map voxels 0.1/0.2/0.3 m if supported. Verify actual map parameter semantics, detection range/shift threshold coupling and eviction implementation before selecting legal configurations. Use same trajectory or recorded inputs, rich/sparse environments, sufficient travel to force eviction, and 15-minute simulated mission duration. Compare drift, CPU/RSS, latency, backlog and point count. Use incremental sweeps rather than unnecessary exhaustive combinations. Report measured tradeoffs and recommended defaults; **STOP for user decision**. Formal metrics/reporting in G; provisional D checks may precede full harness, then finalize sweep in G with user approval.

Disable unrestricted high-rate publishing initially if supported (verify option `publish_odometry_without_downsample`). Provisional downstream target 20–50 Hz, not mandatory or guaranteed with 11 Hz snapshot clouds. Measure native *fresh* output rate before proposing throttle; do not fabricate intermediate estimates or restamp duplicates. Keep internal estimation independent of external publication rate. Report measured result and STOP before adding a rate limiter or changing estimator configuration materially.

### D3 — Launch, startup and future mission manager

Shared localization launch is independent of Gazebo and drivers. Configurable `use_sim_time`, input topics, config file, debug output; sim wrapper enables sensors and optional adapter, reuses existing C&C. Hardware wrapper later swaps sources and sets time/config. Don't introduce new ROS package unless necessary for custom node/resources. No mission manager, lifecycle wrapper or mandatory health daemon now.

Startup: start sensor/TF processes, verify actual fresh data and transforms, start/initialize Point-LIO while stationary, confirm initialization evidence and fresh valid odometry before test motion. Distinguish process liveness, sensor readiness, estimator readiness. Reusable checks and configurable timeouts using monotonic wall time so paused Gazebo cannot hang. Data freshness uses correct ROS time domain. **No fixed sleeps as readiness gates.** Use estimator's initialization indication if available; otherwise document/test a defensible readiness criterion, present for approval. Future manager may supervise processes or lifecycle adapter indirectly; do not assume Point-LIO is a lifecycle node. Keep orchestration separate from estimation.

Failure characterization only: missing sensors, stale output, malformed data, process failure, clock reset, overload. Independent sensor publishers and wheel odom must remain functional; don't publish stale pose as fresh. No automatic source switching/recovery or runtime mission policy yet. Never infer safe autonomous navigation merely because another sensor remains healthy.

The launch manager owns sensor bridge failure containment. A0 showed that an IMU bridge exit shuts down Gazebo, LiDAR, and `/clock` in the shared simulation launch. Resolve this coupling in the launch manager work. Verify that ROS simulation time and healthy sensor streams continue after either bridge exits, and that localization reports itself unavailable when a required stream is lost.

Tests: reproducible build, actual initialization and bounded timeouts, stationary/straight/turn motion, native output validity, configurable settings, replay with no Gazebo when available, resource/rate measurements, pending C checks; regression of existing C&C/LiDAR/IMU. Report unverified Pi performance distinctly. STOP before E.

## 6. Component E — Canonical odometry and TF management

### E1 — VERIFY native output semantics

Inspect and measure selected Point-LIO's actual topic (possibly `/aft_mapped_to_init`), frames (possibly `camera_init`/`body`), pose reference (possibly IMU), twist reference and availability, covariance, stamp, native TF controls. Report findings before deciding if conversion is required. Frame renaming is not a coordinate transformation. Confirm full 3D pose; don't flatten to 2D. Canonical contract:

| Field | Contract |
|---|---|
| Topic/type | `/odom`, `nav_msgs/msg/Odometry` |
| Parent/child | `odom` / `base_link` |
| Pose | position m and quaternion, expressed in `odom` |
| Twist | linear m/s and angular rad/s, expressed in `base_link` |
| Timestamp | actual estimate time, unchanged |
| Uncertainty | meaningful pose/twist covariance where available |

Prefer native configuration and remapping only if semantics actually match. Otherwise, after approval, implement minimal shared C++ output conversion. If native pose is IMU pose, compose `odom_T_imu * imu_T_base`; account for initial reference frame alignment as necessary. Transform twist with rotation and lever arm, covariance with correct Jacobian/convention. Use fixed robot model transforms; no hardcoded duplicate extrinsics. Keep native topic distinct when conversion exists. Verify unavailable velocity/covariance fields; don't invent zero motion, zero uncertainty, or fresh timestamps. Document limitations and prevent future fusion of untrusted fields; if canonical contract cannot be met, obtain user decision rather than silently claiming compliance.

### E2 — TF authority (mandatory)

```text
map [future only]
  └── odom [future global correction owns map->odom]
       └── base_link [LIO subsystem owns odom->base_link now]
            ├── lidar_link (via mounting links)
            ├── imu_link
            └── drivetrain links
```

- Standalone C&C: existing `diff_drive_controller` publishes `odom -> base_link`.
- Localization mode: disable controller `enable_odom_tf` without disabling its independent odometry messages. LIO subsystem alone owns canonical transform; disable native Point-LIO conflicting TF if converter owns it. Inspect actual `/tf` publishers and transforms, including accidental multiple parents for sensor links; one authoritative publisher per edge is required. Do not change standalone defaults.
- `robot_state_publisher` owns robot model fixed/joint TF. No `map -> odom` or artificial global correction now. Debug clouds must have truthful frame IDs and valid transforms as needed; internal map frame may differ from canonical odom.
- Proposed independent wheel pose reference `wheel_odom` in localization mode (approval required); do not broadcast `wheel_odom -> base_link` concurrently. Offline alignment for validation.
- Future fusion/arbitration must align origins and preserve continuity, freshness and sole TF authority; canonical interface stays unchanged. No selector or automatic fallback now.

Tests: native semantics and canonical message, finite state, normalized quaternion, nonzero mounting translation/rotation, in-place turning (correct body pose and twist lever arm), timestamp and TF equality, covariance/velocity verification, single TF authority across modes, no stale republishing, standalone C&C regressions. STOP before F.

## 7. Component F — Independent wheel odometry

Retain existing `diff_drive_controller`, `/diff_drive_controller/odom` (`nav_msgs/msg/Odometry`), feedback-based calculation. Snapshot controller settings: `left_wheel_joint`, `right_wheel_joint`, radius 0.0275 m, separation 0.094 m, update 100 Hz, odometry 50 Hz, `position_feedback: true`, `open_loop: false`, `enable_odom_tf: true` standalone. Verify current configuration; dimensions are sim-specific, not physical calibration. Keep 50 Hz configurable. Do not replace measured feedback with commanded motion. No custom wheel calculation or adapter. Disable TF only in localization mode per E; confirm proposed independent reference frame with user.

Future physical hardware plugin belongs to C&C/drivetrain: exposes continuous measured joint angle (rad) and velocity (rad/s) with correct sign/gearing, sends desired velocity to MCU. Same ros2_control interface, controller and odometry topic; physical radius/separation multipliers and covariance calibrated later. No speculative MCU protocol, slip estimator, encoder integration or wheel-LIO fusion now. Wheel/track slip on sand is unavoidable and must be characterized rather than assumed absent.

Tests: stationary, straight/reverse, rotate, combined/closed trajectory; measured feedback vs command, direction, rate/stamp, independence from LIO/LiDAR/IMU, no TF conflict, standalone C&C regression. Compare to Gazebo truth (not wheel odometry as truth). Report any issues with fresh output despite stale feedback; hardware error handling deferred. STOP before G.

## 8. Component G — Validation and diagnostics

Build the smallest repeatable headless test infrastructure compatible with existing `Rover/scripts/checks/`, `Rover/tests/` and C&C scripted motion. Reuse existing scripts/checks where appropriate. Python preferred for tests and offline analysis, C++/gtest for production logic. Do not unit-test third-party filter internals. Test harness must not be required in rover runtime. Build reusable readiness/health checks for future mission manager; no dedicated production daemon unless separately justified. If earlier components need basic probes, implement only those needed and reuse here.

### G1 — Ground truth and fair alignment

Proposed `/ground_truth/odom`, `nav_msgs/msg/Odometry`, Gazebo world reference, actual `base_link` pose, configurable nominal 50 Hz. Prefer built-in Gazebo system/bridge; verify origin and acquisition timestamp. Test-only topic; never feed truth into any estimator or publish competing TF. If a converter is needed, get approval and keep test-only. Match estimates to truth at corresponding timestamps using interpolation within bounded gaps (report unmatched samples/coverage, never hide dropout). Use only common initial pose alignment, not a full-trajectory fit that conceals drift; keep units and timestamps correct. Report initial alignment, sample counts and comparison interval.

### G2 — Configurable scenario suite

Use existing C&C gateway and scripted command source, readiness gate before movement. Verify actual motions using ground truth (not commanded distance). Include stationary, straight, reverse, in-place turn, square/closed path, combined translation/rotation, and long duration (15 simulated minutes with travel sufficient for map eviction). Repeat identical inputs and seeds where supported. Test feature-rich baseline, sparse desert with limited geometry, completely featureless flat world (characterize degeneracy), optionally uneven terrain for pitch/roll/elevation. Preserve default world. Headless; RViz optional. Start bounded smoke tests, then longer runs; timeouts must be monotonic wall time and configurable for slow sim. Do not mistake flat-world observability limits for implementation defects or a pass on rich terrain for hardware proof.

### G3 — Metrics and acceptance

| Category | Metrics |
|---|---|
| Accuracy | position RMSE/max/final, heading error (wrapped), orientation as appropriate, relative pose error at fixed interval, stationary drift, closed-path error, final error / traveled distance when nonzero |
| Output | valid sample fraction, fresh estimate rate, stamp ordering/gaps, latency/estimate age, missing data and coverage |
| Compute | CPU usage (define normalization), current/peak RSS, map point count/eviction, backlog, measurement loss, real-time factor |

Compare LIO and wheel odometry independently against truth. Use sim clock for estimate age and fresh sample rate; steady wall time for wall profiling/timeouts; distinguish transport/processing latency where instrumented from timestamp age. Measure estimator process separately from Gazebo where practical, record platform/architecture and sim real-time factor. Finalize D map/rate sweeps if pending, including eviction evidence and long-duration memory trend. Record logging overhead where relevant. Pi 5 feasibility requires later on-target measurement; VM metrics are not proof.

Hard functional gates: successful initialization within agreed timeout, finite/normalized valid poses, correct topics/frames/TF ownership, actual sensor ingestion and fresh output, correct regressions. Accuracy/resource thresholds are not yet agreed; initially characterize quantitatively and ask user to approve mission-relevant tolerances and provisional performance criteria. Do not declare arbitrary drift/RAM limits acceptable. For featureless tests, report degradation/coverage and observable limitations, not misleading unconditional pass. STOP and present measured tradeoffs before choosing final tuning.

### G4 — rosbag2 record/replay

Record selectively: raw `/lidar/points`, `/imu/data`, converted cloud if present, wheel odom, native LIO output if distinct, `/odom`, ground truth, `/tf`, `/tf_static`, `/clock`, actual command topics and available diagnostics. Record config, dependency commits, world/scenario parameters, platform and QoS alongside bags. Replay sensor inputs offline without Gazebo or live sensor sources; recreate necessary static transforms and use a single clock source; do not replay recorded estimator output or dynamic TF into same namespace as active estimator. Use truth only for offline scoring. Verify replay produces valid comparable results (tolerance, not bitwise identity). Keep large bags/results under ignored artifact paths or agreed external storage, not Git.

### G5 — Failure characterization (not fallback implementation)

In controlled simulation/test-only runs, individually interrupt LiDAR/IMU, delay or drop messages, test malformed input, reset clock, stop estimator, and characterize overload. Verify healthy raw streams and wheel odometry continue when independent; observe native estimator behavior, stale/invalid output, startup timeout, and whether process remains alive. Never label stale estimates as current. Reusable checks should distinguish process liveness, sensor health, estimator readiness, and ongoing estimate validity. Do not implement automatic recovery, switching, synthetic IMU, or raw sensor data masquerading as odometry. User wants maximum safe degraded operation eventually; that is a separate design decision. Losing LiDAR also affects perception, so wheel odometry alone does not authorize continued normal autonomous motion.

### G6 — Reporting and final acceptance

Generate machine-readable JSON/CSV metrics, human-readable summary, trajectory plots, optional bags and reproducibility metadata. Provide exact build/run/test/replay commands, config and environment versions, and artifact paths. Use existing ignored `artifacts/` conventions and avoid unnecessary storage. Run all relevant regression suites and `colcon build`, `colcon test`, `colcon test-result --verbose` (adapt to existing workflow). Record actual test outcomes, not illustrative results. Document any unresolved/blocked criteria. STOP for final review.

## 9. Suggested organization (adapt to existing conventions)

```text
Rover/
  config/localization/       # rover-owned Point-LIO configs / genuine overrides
  launch/localization/       # shared localization launch; sim bringup integration
  src/external/point_lio/    # imported pinned dependency, not committed
  src/rover_localization/    # only if necessary for approved custom nodes/resources
  scripts/checks/            # readiness, benchmarks, analysis
  tests/localization/        # unit/integration tests
  worlds/                    # dedicated localization test worlds if needed
  rover.repos
 docs/rover_docs/localization_validation.md
```

Inspect resource installation paths and package ownership; do not add packages or scripts merely to mirror this diagram. Use existing `.devcontainer` and README conventions. Document launch arguments, hardware transition, interface contracts, TF ownership, approved tuning and test commands. Do not change unrelated roadmap or teammate-owned code without review.

## 10. Final deliverables and unresolved items

MVP deliverables: reproducible Point-LIO dependency and build, verified simulated sensor inputs, necessary conditional conversion(s), derived calibration and shared launch, valid canonical body odometry and TF, independent wheel odometry, readiness checks, regression tests, benchmark artifacts, offline replay and documentation. No mandatory production wrapper beyond justified adapters. Final sign-off needs user review of E/F/G details and all evidence-based decisions.

Future hardware tasks: actual physical driver schema/timestamp and rate verification, physical calibration, common acquisition clock, physical encoder plugin and slip/covariance characterization, Pi 5 performance/thermal benchmark, actual outdoor drift and mission accuracy tolerances. Future system tasks: `robot_localization` if evidence supports it, GPS/global correction, mission manager, degraded operation and safety policy, estimator arbitration with TF continuity, navigation/perception/coverage. Do not implement these in this milestone.

**Begin now with A0 only.** Inspect and run the teammate's existing IMU integration, verify it against the actual repository and contract, explain whether the architecture makes sense, present evidence and any proposed changes, then stop and wait for the rover software lead. Do not install Point-LIO or make unrelated changes before that checkpoint is approved.
