# Rover localization implementation and validation record

## 2026-11-29 — Component A0, existing IMU integration

### Status

**PARTIAL.** The nominal simulated IMU interface, sensor timing, configurable mounting and frequency, and C&C and LiDAR regressions passed. The simulated launch failed the sensor independence check when the IMU bridge exited. A0 is at the user approval gate.

### Observed repository and runtime evidence

- Audited `localization` at `ee42924eccabf5422e9cb2dec6fbef57a8d84eb7`, with IMU changes in `1ce84d0` and `ee42924`. Local `imu-sensor`, `localization`, and their remote-tracking refs pointed to the same HEAD. The existing handoff and design notes were untracked. No `AGENTS.md` was found in the workspace or its parent directories.
- The user-approved A0 contract is `/imu/data`, `sensor_msgs/msg/Imu`, `imu_link`, and 100 Hz by default. This supersedes the proposed topic and frequency in the handoff. The default simulated IMU has zero injected noise and is at the `base_link` origin with zero relative rotation. All-zero ROS IMU covariance means unknown. Keep the covariance distinct from estimator noise settings.
- Both view and C&C launch entry points expose `imu_enabled` and `imu_config`. The stock YAML disables the sensor by default. The [view launch](../../Rover/launch/simulation/view_rover_launch.py) validates finite SI-valued mount coordinates, positive frequency, and nonnegative noise settings from [IMU YAML](../../Rover/config/sensors/imu.yaml). Xacro generates the [fixed IMU joint](../../Rover/models/sensors/imu_mount.xacro) and [sensor tag](../../Rover/models/sensors/imu_sensor.xacro). The temporary world loads Gazebo's IMU system independently of the Ogre2 LiDAR system. Gazebo publishes `gz.msgs.IMU` at `/imu/data`, and the [one-way bridge](../../Rover/config/sensors/imu_bridge.yaml) publishes ROS IMU messages on the same topic. The native bridge preserved the measured values and acquisition stamps. A separate bridge exposes Gazebo time as ROS `/clock`, and `robot_state_publisher` owns the sensor mount TF.
- The only observed IMU publisher was `rover_imu_bridge`. C&C uses `gz_ros2_control` for the drivetrain. Its documented warning about skipping the IMU in `hardware_info` appeared while the independent IMU bridge continued publishing. No physical IMU driver or Unitree L1 driver was present in the checkout. The IMU path is dedicated and has no custom sensor converter, re-stamping node, or gravity compensation.
- Both sensors offered best-effort, volatile QoS, and the probe received both using best-effort, volatile `SENSOR_DATA`. Bridge YAML and the probe's local profile specify depth 5. Fast DDS endpoint discovery reported unknown history and depth 0, so the effective publisher depth was not independently verified from DDS. Future Point-LIO subscription compatibility must be checked with the chosen implementation.
- The built-in IMU and LiDAR readiness probes each validated one message and a matching simulation clock in both headless runs. The IMU check accepts a clock/stamp discrepancy up to five simulation seconds and exits after one valid sample. Sustained data health requires more than that startup check.

### Implementation changes

Added this validation record and local, Git-ignored evidence under `Rover/artifacts/localization/a0/`. The test-only headless wrapper passed `--headless-rendering` to the existing Gazebo server and substituted an idle process for the GUI to preserve launch teardown behavior. The test reused the production C&C launch, gateway, scripted source, controller, sensor systems and bridges. The alternate YAML was supplied through `imu_config`. Production code and configuration were untouched. No Point-LIO work, branch change, commit, push, or merge was performed.

### Commands executed and actual results

Commands are relative to the repository root except colcon commands, which ran from `Rover/`. The environment was Ubuntu 24.04.5 aarch64, ROS 2 Jazzy with Fast DDS, Gazebo Sim 8.15.0, ros_gz_bridge 1.0.25, and Ogre2 software rendering for the headless measurements. The shell sandbox could not create its namespace on this host, so the execution shell fallback was used.

| Command | Exit | Actual result |
| --- | ---: | --- |
| `colcon --log-base artifacts/localization/a0/colcon-build-log build --build-base artifacts/localization/a0/build --install-base artifacts/localization/a0/install --symlink-install --event-handlers console_direct+` | 0 | Built and installed `rover_control` in the isolated artifact overlay. |
| `source /opt/ros/jazzy/setup.bash` then `source artifacts/localization/a0/install/local_setup.bash` | 0 | Selected the isolated overlay for colcon tests and C&C bringup. |
| `colcon --log-base artifacts/localization/a0/colcon-test-log test --build-base artifacts/localization/a0/build --install-base artifacts/localization/a0/install --event-handlers console_direct+ --return-code-on-test-failure` | 0 | 5 C++ tests, 12 Python input tests, and 17 ROS C&C tests passed. |
| `colcon test-result --test-result-base artifacts/localization/a0/build --verbose` | 0 | 37 reported tests including suite wrappers, 0 errors, 0 failures, 0 skipped. |
| `PYTHONDONTWRITEBYTECODE=1 python3 -m pytest Rover/tests/sensors -q -p no:cacheprovider -rs` | 0 | 43 passed. 11 opt-in runtime cases skipped here and run separately. |
| `ROVER_LIDAR_RUNTIME_TESTS=1 PYTHONDONTWRITEBYTECODE=1 timeout -s INT -k 25s 330s python3 -m pytest Rover/tests/sensors/test_lidar_lifecycle.py -v -p no:cacheprovider --basetemp=Rover/artifacts/localization/a0/lifecycle` | 0 | 11 Gazebo lifecycle cases passed on the existing X11 display, including default-disabled, C&C, shutdown, and LiDAR bridge-exit cases. |
| `ros2 launch Rover/launch/simulation/view_rover_launch.py --show-args` and `ros2 launch Rover/launch/cnc_sim_launch.py --show-args` | 0 each | Both expose IMU and LiDAR config and enable flags. |
| `bash Rover/artifacts/localization/a0/run_headless.sh default nominal` | 0 | Both built-in readiness checks passed. Independent measurement probe and launch each exited 0. |
| `bash Rover/artifacts/localization/a0/run_headless.sh alternate alternate-fault` | 0 | Alternate rates, TF, and gravity passed. The fault was observed, and the now-shut-down launch exited 0. The probe's nominal PASS and both exit codes apply to measurement collection, and sensor independence failed. |

The first headless attempt hit a test probe TF callback error, exit 1. Its background launcher did not handle the interrupt and was terminated, exit 143. A retry in the same ROS domain overlapped leftover children from that session and returned 1 without valid native sensor/pose coverage. The leftover processes were cleaned up, signal handling was corrected in the test wrapper, and the valid runs used clean isolated sessions. Failed attempts are retained in `default/` and `default-retry/`. Both accepted headless runs removed their temporary sensor worlds and left no live test sensor bridges or Gazebo server.

### Measurements, artifacts, and reproducibility

| Run and stream | ROS samples | Simulation Hz | Wall Hz | Sim stamp gaps min / median / max |
| --- | ---: | ---: | ---: | --- |
| Default IMU | 2,781 | 100.004 | 99.211 | 9 / 10 / 10 ms |
| Default LiDAR | 306 | 11.001 | 10.988 | 89 / 91 / 91 ms |
| Alternate IMU | 319 | 50.008 | 48.557 | 19 / 20 / 20 ms |
| Alternate LiDAR | 71 | 11.003 | 10.997 | 89 / 91 / 91 ms |

- Default sensor stamps were strictly increasing. All 2,781 ROS IMU messages matched native Gazebo records by stamp, with zero measured difference in gyro, acceleration or orientation. All 306 cloud stamps were bracketed by IMU stamps within 10 ms. The subscriber's latest observed ROS clock minus the sensor stamp was −2 to +2 ms for IMU and +2 to +9 ms for LiDAR. This comparison reflects callback observation order as well as time-domain alignment.
- In 807 settled stationary samples, median IMU acceleration was approximately `(0, 0, +9.800)` m/s² and peak absolute gyro was below `2.4e-11` rad/s. The world sets gravity to −9.8 m/s² on Z. All 27 covariance entries were zero in every observed IMU message, and the Gazebo orientation quaternion was finite and normalized. The stock Xacro emitted no Gaussian noise settings.
- In the scripted C&C run, Gazebo's model pose moved 0.923 m forward in the measured straight segment. Mean gyro Z was +0.602 and −0.601 rad/s in the two yaw segments, compared with +0.602 and −0.601 rad/s from native Gazebo world pose. C&C returned to zero and wheel odometry continued publishing in `odom` / `base_link`.
- The single static TF publisher exposed `base_link → imu_link` at zero translation with identity rotation, and `base_link → lidar_stand → lidar_link`. In the alternate run, `(0.010, −0.020, 0.030)` m and roll +30°, pitch −20°, yaw 0.200 rad appeared in TF. Stationary gravity rotated into the reported IMU frame as `(+3.352, +4.604, +7.975)` m/s², matching the configured transform. All 319 alternate ROS IMU records matched native values and stamps.
- The `lidar_link` PointCloud2 was 180 × 11 with 32-byte point stride, 5,760-byte row stride, and `x`, `y`, `z`, `intensity`, and `ring` fields. The default run observed 900 to 969 points with finite XYZ per cloud. The deployed consumer schema and point timing are later Component B checks.
- A SIGTERM sent only to the alternate run's `rover_imu_bridge` caused the launch to stop Gazebo, LiDAR, and the clock bridge. One LiDAR message arrived after signal delivery, then no LiDAR or clock messages in the final two seconds of a six-second observation. Both sensor publishers were absent by the end. The [launch exit handler](../../Rover/launch/simulation/view_rover_launch.py#L331) explicitly triggers whole-launch shutdown. This is a launch policy issue for localization. The existing LiDAR bridge-exit regression also expects whole-launch shutdown in standalone view mode.
- Local evidence includes `nominal/measurements.json`, `alternate-fault/measurements.json`, their corresponding `launch.log`, `status.txt`, and `probe.log`, as well as `sensor-pytest.log` and `lifecycle-pytest.log`. The reproduction script, monitor, scripted motion and alternate IMU YAML are in the same artifact directory. Use a new second argument when rerunning the headless wrapper to retain earlier logs.

### Regressions and skipped tests

All requested A0 sensor and C&C regressions ran. The baseline C&C startup logged an initial rejected timestamp and controller timeout while the clock and commands settled, consistent with the [earlier C&C record](cnc_validation.md). Controlled motion and final zero subsequently passed. Hardware driver behavior, physical noise and calibration, Point-LIO ingestion, extended overload, and clock reset are outside A0 and remain unverified. Zero-noise sampling, 100 Hz and a provisional identity mount apply to this simulation setup.

### Discrepancies, limitations, and remaining risks

The simulator's current launch lifecycle cannot keep healthy streams available after a sensor bridge exits. Keep the acquisition system, native bridges, topic and 100 Hz default. For localization bringup, make missing-sensor handling prevent localization from becoming ready while allowing independent raw streams to continue. No change to standalone fail-fast behavior is proposed. Coordinate any shared launch behavior changes with the IMU/simulation owners and include LiDAR and C&C workstream review if their launch behavior is affected.

### Confirmed mount decision

Use the existing simulation mount at the `base_link` origin with zero relative rotation. The alternate mount was used for validation. Keep mounting geometry configurable in the robot model and derive estimator extrinsics from that model. The physical IMU driver is deferred as planned.

### Decision required

Approve moving to Component A with the existing acquisition interface and record the fault-isolation fix for localization simulation bringup, or request that the launch ownership and failure policy be addressed as the next separately approved change. Proceeding with the first option lets sensor-contract work continue and leaves isolation explicitly open until verified. The second option resolves the observed cross-sensor shutdown first and requires a shared-launch behavior decision.

### Next proposed step

Upon approval, start Component A with the verified `/imu/data` contract. Point-LIO must match the dedicated IMU topic, use compatible QoS and use-sim-time settings, and derive extrinsics from the robot model. Derivation and estimator noise settings remain at their designated verification gates.

**STOP — awaiting the rover software lead's approval.**

## 2026-11-29 — Component A1, sensor interface contract

### Status

**PASS** for the A1 acquisition contract after the publisher-depth follow-up. The cross-sensor shutdown observed in A0 remains open under launch manager ownership.

### Observed repository and runtime evidence

- The user approved proceeding with A1 and confirmed zero injected IMU gyro, IMU acceleration and LiDAR range noise. Use the default IMU mount at the `base_link` origin with zero relative rotation. Keep the mounting and rate settings configurable. The approved nominal rates are 100 Hz for the IMU and 11 Hz for LiDAR.
- Audited `localization` at `1eb34c5`. All changes since the A0 checkpoint `ee42924` were documentation. A0 evidence therefore still covers simultaneous default-rate acquisition, message types and layout, finite reported values, gravity, yaw sign, native-to-ROS stamp and value preservation, actual TF, configurable IMU geometry and rate, and C&C and LiDAR regressions.
- The raw ROS inputs are `/imu/data` (`sensor_msgs/msg/Imu`, `imu_link`) and `/lidar/points` (`sensor_msgs/msg/PointCloud2`, `lidar_link`). Preserve acquisition stamps from Gazebo and use `/clock` for simulation consumers. The IMU reports rad/s and m/s² with gravity retained. The LiDAR publishes the raw 180 × 11 cloud with XYZ, intensity and ring. Simulated IMU covariance arrays are zero, which means unknown uncertainty.

### Implementation changes

Aligned the [implementation handoff](localization_mvp_handoff.md) with the approved topics, simulation defaults, clock source and mount. Added a local, Git-ignored A1 probe and temporary LiDAR rate configuration under `Rover/artifacts/localization/a1/`. Production enablement, sensor models, bridges and defaults use their existing entry points and files.

### Commands executed and actual results

| Command | Exit | Actual result |
| --- | ---: | --- |
| `git diff --quiet ee42924 HEAD -- Rover .devcontainer` | 0 | A0 source and environment definitions match A1 baseline. |
| `source /opt/ros/jazzy/setup.bash` then `PYTHONDONTWRITEBYTECODE=1 python3 Rover/artifacts/localization/a1/probe.py` | 1 initially, 0 on retry | Both built-in acquisition checks passed on both attempts. The first observer ended when a sample count was reached, so its startup/capture-boundary assertion failed. JSON serialization then failed on the DDS policy enum. The retry used a common window after both streams were observed, collected across the end of that window, and required every cloud in the window to be bracketed. It serialized the policy name and exited 0. The production launch exited 0 and removed its temporary sensor world. |
| `git diff --check` | 0 | Documentation whitespace check passed. |

To run nominal C&C simulation after sourcing the workspace, use `ros2 launch Rover/launch/cnc_sim_launch.py input_mode:=scripted imu_enabled:=true lidar_enabled:=true` from the repository root. The A1 probe used the view launch with the same sensor enable flags plus `lidar_config:=<artifact>/lidar_8_hz.yaml`. It reused the A0 test-only headless Gazebo shim on ARM64 Jazzy and Gazebo Sim 8.15.0.

### Measurements, artifacts, and reproducibility

| Stream | Samples in five simulated seconds | Simulation Hz | Wall Hz | Min / median / max stamp gap |
| --- | ---: | ---: | ---: | --- |
| IMU default | 500 | 100.000 | 99.934 | 10 / 10 / 10 ms |
| LiDAR 8 Hz test override | 40 | 8.000 | 7.995 | 125 / 125 / 125 ms |

- IMU and LiDAR stamps increased strictly. All 40 LiDAR stamps were bracketed by IMU stamps within 10 ms. The unmodified nominal LiDAR setting previously measured 11.001 Hz in A0.
- The live `/robot_description` had no noise elements under either active sensor and an identity IMU mounting joint. The temporary LiDAR configuration changed its rate only.
- Both topics had one bridge publisher offering best-effort, volatile QoS. Each best-effort `SENSOR_DATA` subscriber requested depth 5, matched one publisher and received samples. Each reliable-only control subscriber matched zero publishers, received zero messages, and reported a reliability incompatibility.
- Local evidence is `Rover/artifacts/localization/a1/measurements.json`, `launch.log`, `probe.log`, `first-launch.log`, and `first-probe.log`. The directory also holds the probe and generated 8 Hz override.

### Regressions and skipped tests

Reused the A0 clean build and its passing 43 sensor tests, 11 Gazebo LiDAR lifecycle tests, and 37 colcon-reported C&C results. The A1 run also reran both built-in readiness checks. Estimator ingestion, physical devices, sustained load, and clock resets remain assigned to later gates.

### Discrepancies, limitations, and remaining risks

The bridge YAML specifies queue depth 5 and the test subscriber requested depth 5. Fast DDS remote endpoint discovery reported history `UNKNOWN` and depth 0. The follow-up below verified the live publisher profile through each bridge node’s QoS parameters. The delivery probe covered nominal load. Verify selected-fork subscriber compatibility and delivery under estimator load.

The rover software lead assigned the A0 failure-isolation item to the launch manager for resolution and containment. The acceptance check is to stop either sensor bridge independently and observe continued healthy sensor messages and `/clock`, with localization readiness withheld or invalidated while a required stream is unavailable. This check is pending.

### Decision required and next proposed step

Proceed to B1 only with approval. Evaluate the two handoff candidates at pinned commits in isolated builds and test actual ingestion of the dedicated IMU and representative LiDAR data. Report the comparison before selecting a fork or changing dependencies. Use the approved sensor contract and derive transforms from the configurable model at the calibration gate.

**STOP — awaiting approval to start B1.**

### Publisher queue depth follow-up

The host uses `ros_gz_bridge` 1.0.25. Its parser retains `SENSOR_DATA` and the explicit YAML `publisher_queue`, and `PublisherQoS()` applies that positive queue length with `keep_last()`. The bridge factory exposes the policies as read-only ROS QoS parameters for the created publisher. [Bridge configuration source](https://github.com/gazebosim/ros_gz/blob/1.0.25/ros_gz_bridge/src/bridge_config.cpp#L255-L267) · [Publisher factory source](https://github.com/gazebosim/ros_gz/blob/1.0.25/ros_gz_bridge/src/factory.hpp#L57-L77) · [rclcpp parameter source](https://github.com/ros2/rclcpp/blob/28.1.22/rclcpp/include/rclcpp/detail/qos_parameters.hpp)

A headless default-rate simulation started both bridges and passed both readiness checks. `ros2 param get /rover_imu_bridge qos_overrides./imu/data.publisher.depth` and `ros2 param get /rover_lidar_bridge qos_overrides./lidar/points.publisher.depth` returned 5. The corresponding `.history`, `.reliability` and `.durability` parameters returned `keep_last`, `best_effort` and `volatile` on both. The parameter probe and launch exited 0. Evidence is under `Rover/artifacts/localization/a1/` in `publisher-qos-params.log`, `publisher-qos-status.log` and `queue-launch.log`. This closes the A1 publisher-depth check.

The rover software lead approved proceeding to B1. The B1 fork-selection gate still applies.

## 2026-11-29 — Component B1, Point-LIO candidate evaluation

### Status

**FAIL for an unmodified integration with the rover’s stock sensor topics.** Both pinned candidates built and ran on ARM64 Jazzy. Both failed native IMU QoS matching. Dfloreaa published finite odometry in an isolated diagnostic with reliable offers. Porterclev initialized its IMU in the corresponding diagnostic and published no odometry. No dependency selection is approved yet.

### Candidate comparison

| Item | dfloreaa/point_lio_ros2 | porterclev/point_lio_unilidar_ros2 |
| --- | --- | --- |
| Revision and upstream status | `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`, 2025-08-14 main HEAD at evaluation. README documents Ubuntu 22.04 and Humble. | `0bd7e78b9f074d09c1572c9f35552b1def4f3ae5`, 2025-11-11 main HEAD at evaluation. README describes a work-in-progress Jazzy port. Package metadata omits several CMake-required ROS dependencies. |
| License evidence | Repository LICENSE is GPL version 2. `package.xml` says BSD. Clarify the metadata discrepancy before distribution. | Repository LICENSE is GPL version 2. `package.xml` contains a license TODO. Clarify the metadata before distribution. |
| Native Jazzy build | C++17, ARM64, PCL 1.14 and Eigen 3.4 passed after adding `pcl_ros` 2.6.5 to a temporary overlay. | C++17, ARM64, PCL 1.14 and Eigen 3.4 passed with installed packages. Compiler and CMake warnings were retained in logs. |
| Inputs and QoS | Configurable LiDAR and IMU topics. LiDAR uses `SensorDataQoS()`. IMU requests reliable with depth 200000 and cannot match the rover bridge. | Configurable LiDAR and IMU topics. Both subscriptions request reliable with depth 200000 and cannot match the rover bridges. |
| ROS timestamps | Converts ROS stamps to fractional seconds and back to seconds/nanoseconds. The stationary diagnostic showed fresh, distinct output stamps. | Several cloud, IMU and propagation calculations read only `.stamp.sec`. Output construction passes a seconds value to the one-argument `rclcpp::Time` constructor, whose integer argument is nanoseconds. The defects warrant correction before further use. |
| Native odometry and TF | `/aft_mapped_to_init`, or `/odom_corrected` in the `odom_only` mode. Default frames `camera_init` / `aft_mapped` are configurable. Outputs estimator pose and linear state velocity plus angular velocity from its state or the IMU. The code does not rotate the linear state velocity for ROS child-frame semantics. Covariance fields are written only in `odom_only`, with some hardcoded entries. Native TF is broadcast on odometry publication. | `/pointlio/odom`, fixed frames `camera_init` / `aft_mapped` in code. Populates pose. Twist and covariance fields retain default values. Native TF is broadcast on odometry publication. |
| Processing | A 5 kHz outer loop services callbacks and buffered measurements. Reached IMU initialization and published in the stationary diagnostic. | A 500 ms timer services at most one synchronized scan per tick while the nominal scanner supplies 11 Hz. Reached IMU initialization and repeatedly entered map bootstrap without publishing odometry in the stationary diagnostic. |

Primary candidate sources are the [pinned Dfloreaa tree](https://github.com/dfloreaa/point_lio_ros2/tree/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7) and [pinned Porterclev tree](https://github.com/porterclev/point_lio_unilidar_ros2/tree/0bd7e78b9f074d09c1572c9f35552b1def4f3ae5).

### Observed repository and runtime evidence

- Both forks expose configurable IMU topics and use three-axis angular velocity and acceleration. The shipped L1 configs point to the integrated Unitree IMU. The diagnostic explicitly selected the rover’s external simulated IMU, enabled IMU input, used zero time offset, 0.01 s IMU period, 9.8 m/s² gravity magnitude and fixed extrinsics derived from live TF. The IMU-to-LiDAR translation was `(0.075, 0, 0.0575)` m with aligned axes. The examined processing paths use configured estimator noise terms and raw motion measurements. They do not read ROS IMU message covariance. The startup implementation accumulates an initial 100 IMU samples, then builds an initial map with configurable point count.
- Both forks’ Unitree mode registers `float32 x/y/z/intensity/time` and `uint16 ring`. It reads point `time` directly into its internal millisecond offset after scaling. The L1 example chooses `timestamp_unit: 0` for seconds. Cloud end time is the ROS acquisition header plus the maximum point offset. The sorted-point grouping code accepts equal offsets as one group. That code observation and the diagnostic with a missing field do not establish end-to-end support for an explicit simultaneous snapshot.
- The official L1 ROS2 driver at `1bd7d95d8ab7ce7a22058d2bb07e39fd62612aa6` copies SDK point time into the ROS cloud and sets the acquisition header from `cloud.stamp` as seconds plus nanoseconds. The SDK header defines point time relative to that cloud stamp. Its example shows increments around 23 µs when interpreted in seconds, consistent with both forks’ L1 config. Physical data timing was not measured. [Official SDK point schema](https://github.com/unitreerobotics/unilidar_sdk/blob/1bd7d95d8ab7ce7a22058d2bb07e39fd62612aa6/unitree_lidar_sdk/include/unitree_lidar_sdk_pcl.h#L49-L86) · [Official SDK reference](https://github.com/unitreerobotics/unilidar_sdk/blob/1bd7d95d8ab7ce7a22058d2bb07e39fd62612aa6/unitree_lidar_sdk/README.md#L90-L106)
- The native raw simulated cloud had XYZ, intensity and ring fields. With matching QoS, both Unitree parsers logged a missing-field warning for `time`. The smoke probe used those actual Gazebo sensor streams and did not create synthetic IMU data or add per-point fields.
- Each implementation grows an incremental k-d tree and shifts a configurable cube, deleting outgoing slabs when sensor-to-boundary distance crosses `1.5 × det_range`. This is a spatial eviction mechanism. Its real memory bound and accuracy consequences require further testing. Native TF isolation and body pose, twist and covariance semantics remain Component E checks.

### Implementation changes

Added ignored B1 clones, temporary build overlays, an observer and JSON/log artifacts under `Rover/artifacts/localization/b1/`. For the diagnostic only, a second native Gazebo-to-ROS bridge exposed the same native messages and acquisition stamps on separate reliable ROS topics. Exactly one ROS publisher served each test topic. The candidate source, rover dependencies and production sensor settings were left untouched. The diagnostic deliberately used the flat default world and kept the rover stationary to compare initialization and ingestion.

### Commands executed and actual results

| Command or check | Exit | Result |
| --- | ---: | --- |
| `git ls-remote --symref <candidate-url> HEAD`, then separate shallow clones and `git rev-parse HEAD` | 0 | Both candidate main HEADs matched the revisions above. The official L1 driver source was retrieved separately. |
| `CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon --log-base colcon-log build --executor sequential --event-handlers console_direct+ --cmake-args -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF` in each candidate workspace after sourcing Jazzy | Porterclev 0, Dfloreaa initially 1 | Porterclev built in 59.5 s. Dfloreaa configuration failed because the host lacked `pcl_rosConfig.cmake`. |
| Same isolated colcon workflow with `--packages-select pcl_ros` in `pcl-deps/` at perception_pcl tag `2.6.5`, commit `3128bdf505ab1616fd10581080ef46de972f964b` | 0 | Built the official dependency in 1 min 52 s. |
| Dfloreaa build repeated with the `pcl-deps/install/local_setup.bash` overlay sourced and `--log-base colcon-log-with-pcl` | 0 | Built in 55.1 s. |
| `readelf -h <candidate executable>` | 0 each | Both executables are ELF64 AArch64 and both ran on the ARM64 Ubuntu 24.04.5 host. |
| `python3 probe.py porterclev native` and `python3 probe.py dfloreaa native --domain 175` from B1 artifact root | 0 each | Observer collected data and both launches and candidates exited 0. Both estimators failed to produce odometry on stock topics. |
| `python3 probe.py porterclev reliable-diagnostic` | Observer 0 | Initial 9-second diagnostic completed with no odometry. The `ros2 run` bridge wrapper required SIGTERM, exit −15. The longer diagnostic used the bridge executable directly and verified clean shutdown. |
| `python3 probe.py porterclev reliable-diagnostic --seconds 18 --run-name reliable-diagnostic-extended` and `python3 probe.py dfloreaa reliable-diagnostic --domain 175 --seconds 18` | 0 each | Both observers, estimators, diagnostic bridges and Gazebo launches exited 0. These exit codes report clean execution and shutdown. Odometry results are below. |

For each runtime command, source `/opt/ros/jazzy/setup.bash` and the matching candidate `install/local_setup.bash` from its isolated directory. Also source `pcl-deps/install/local_setup.bash` before the Dfloreaa overlay.

### Measurements, artifacts and reproducibility

| Run | IMU samples / clouds observed during estimate attempt | Estimator result |
| --- | ---: | --- |
| Dfloreaa stock, 9 wall seconds | 896 / 98 | LiDAR QoS compatible. IMU QoS mismatch. 0 odometry messages. |
| Porterclev stock, 9 wall seconds | 852 / 93 | Both QoS requests incompatible. 0 odometry messages. |
| Dfloreaa reliable diagnostic, 18 wall seconds | 1,783 / 196 | IMU initialized. 125 finite poses at 125 distinct stamps on `/aft_mapped_to_init` with `camera_init` / `aft_mapped`. First and last stamps were 6.728 s and 18.000 s, with about 4 ms and 3 ms age relative to the clock observed by the subscriber. PCL warned about missing `time`. |
| Porterclev reliable diagnostic, 18 wall seconds | 1,798 / 197 | IMU reached 100% initialization. The log showed 34 synchronized groups and 23 map bootstrap attempts. 0 odometry messages. PCL warned about missing `time`. |

Sensor counts are the independent observer’s counts. Estimator log evidence distinguishes sensor ingestion and initialization from ROS message delivery to the observer. Local evidence includes per-run `measurements.json`, `estimator.log`, `gazebo-launch.log`, and isolated colcon logs under `Rover/artifacts/localization/b1/`.

### Regressions and skipped tests

Component A’s regressions still apply to the unchanged production acquisition path. The headless launches also ran the existing readiness checks. Candidate builds disabled lint/test targets for the runtime comparison. Real L1 and dedicated IMU hardware, Pi 5 sustained performance, moving accuracy, explicit snapshot offsets, clock resets and canonical ROS odometry behavior are unverified.

### Discrepancies, limitations and remaining risks

- Dfloreaa needs an IMU subscription that matches the rover’s best-effort interface. The observed source hardcodes the IMU request and offers no native parameter for that choice. The narrow candidate change to propose is compatible IMU subscription QoS, leaving the rover publishers as specified. The matching diagnostic demonstrated ingestion only under its temporary offers. Component B2 must verify snapshot timing and field handling before deciding on B3.
- Porterclev would require both subscription changes, subsecond timestamp fixes and evidence that its processing and initialization behavior can keep up and publish valid state. The reliable diagnostic did not resolve those issues.
- Both packages require a TF ownership decision at the later odometry gate. Code audit exposed gaps in native odometry semantics. Treat the finite diagnostic poses as smoke evidence without attributing motion accuracy or hardware readiness.

### Decision required and next proposed step

Recommend approving Dfloreaa at `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7` as the candidate for B2, with the production dependency pin deferred until compatible sensor ingestion is verified. It built on the target architecture class and was the only fork to publish fresh, finite estimates from the simulated sensor measurements once QoS matched. B2 should establish explicit snapshot timing and validity using the isolated candidate, then stop before any permanent adapter or dependency change. The proposed candidate QoS edit requires approval before applying it.

**STOP — awaiting approval of candidate and B2.**

## 2026-11-29 — Component B2, Gazebo snapshot timing and schema

### Status

**PARTIAL.** The snapshot timestamp contract, exact layout, explicit zero-offset parsing, and continuous estimator output passed. Both the raw and explicit-time inputs produced essentially zero forward translation on a moving rover, including in a scene with fixed landmarks. Forward odometry is unverified for deployment. The production adapter decision is at the approval gate.

### Observed source and runtime evidence

- The rover software lead approved the Dfloreaa candidate at `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7` for B2. The tested binary remained at that unmodified revision. The permanent dependency pin and IMU subscriber QoS change remain pending.
- Gazebo Sim 8.15.0 applies a simulation state and passes that update time to the render sensor manager. Ogre2 8.3.0 produces one rendered range grid for the applied scene. Gazebo Sensors 8.3.0 packs that buffer with a single acquisition stamp and no per-ray timestamp. The 1.0.25 bridge copies the header, point layout, density flag and data. Zero relative time is the correct representation for all points within this simulated snapshot. The 11 Hz inter-cloud period describes when subsequent snapshots are taken. [Sim render scheduling](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/sensors/Sensors.cc#L363-L458) · [Ogre2 grid generation](https://github.com/gazebosim/gz-rendering/blob/gz-rendering8_8.3.0/ogre2/src/Ogre2GpuRays.cc#L1197-L1237) · [GPU LiDAR publication](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8_8.3.0/src/GpuLidarSensor.cc#L245-L289) · [ROS bridge conversion](https://github.com/gazebosim/ros_gz/blob/1.0.25/ros_gz_bridge/src/convert/sensor_msgs.cpp#L631-L679)
- The raw ROS cloud was little-endian, organized as 180 × 11, with a 32-byte point step, 5,760-byte row step and 63,360-byte payload. The raw frame was `lidar_link`. Gazebo sets `ring` to the vertical row index, and the probe verified rings 0 through 10. The cloud density flag was false. Nonfinite XYZ values were present as invalid returns and there was no per-point validity field. The test retained them byte-for-byte. The paired ROS and native Gazebo observations matched stamp, frame, fields, dimensions, flags and payload for all 359 clouds in the comparison windows. [Gazebo ring and density implementation](https://github.com/gazebosim/gz-sensors/blob/gz-sensors8_8.3.0/src/GpuLidarSensor.cc#L332-L399)

| Field | Raw wire offset | B2 fixture wire offset | Host PCL Unitree serialized offset | Datatype | Count |
| --- | ---: | ---: | ---: | --- | ---: |
| `x` | 0 | 0 | 0 | FLOAT32 | 1 |
| `y` | 4 | 4 | 4 | FLOAT32 | 1 |
| `z` | 8 | 8 | 8 | FLOAT32 | 1 |
| `intensity` | 16 | 16 | 16 | FLOAT32 | 1 |
| `ring` | 24 | 24 | 20 | UINT16 | 1 |
| `time` | Absent | 28 | 24 | FLOAT32 | 1 |

- The selected Unitree parser uses PCL field mapping. The local PCL 1.14.0 layout probe verified that the declared incoming offset is mapped to the native field and that the tested missing-field path leaves time at zero in newly allocated points. It specifically used nonzero padding bytes in the missing-field test and decoded a known nonzero time in a standalone memory-only parser check. The stock raw path logged a missing-field warning on each input cloud examined. The explicit fixture had zero such warnings. The local native serialization offsets above apply to this PCL build. Physical driver wire offsets can depend on the serializer version. [Selected field registration](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/preprocess.h#L67-L87) · [Selected Unitree parser](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/preprocess.cpp#L259-L300)
- The `UNILIDAR` preset has no explicit instantaneous-input setting. It expects the L1 time field in seconds relative to the acquisition header with `preprocess.timestamp_unit=0`. Internally it converts offsets to milliseconds. A scan is ready after IMU time reaches the header plus the largest offset. The equally timed points form a single update group. Real L1 time offsets are sequential as recorded in B1. No synthetic sequential offsets were used in these runs.

### Implementation changes

Added local B2 artifacts only. The probe ran the two instances of the same pinned binary together, with isolated odometry and TF topics and the same live simulated IMU. A test-only native bridge supplied reliable IMU QoS as in B1. One instance received the original `/lidar/points`. The other received a Python fixture message with one `FLOAT32 time` field at offset 28 in unused trailing space. It preserved every existing field, header, payload length and validity flag. The fixture was limited to the exact observed schema. It is not a production adapter.

The landmark run added five fixed box surfaces only to the launch-owned temporary world. Both runs used the existing simulator, controllers, C&C gateway and scripted source. Motion began after both estimators had a sequence of valid poses. Neither the tracked world nor vendor source was changed.

### Commands executed and actual results

| Command or check | Exit | Result |
| --- | ---: | --- |
| `python3 Rover/artifacts/localization/b2/probe.py paired` after sourcing Jazzy, the A0 C&C install, B1 PCL and the selected estimator overlay | 0 | Flat-world run passed schema and output cadence assertions. Both estimators initialized and followed the turn. Both missed forward translation. All six managed processes exited 0. |
| Same probe with `paired-landmarks --landmarks --domain 177` | 0 | Landmark run reproduced the forward discrepancy. All six managed processes exited 0. Both launches removed their temporary worlds. |
| From B2 artifacts, `c++ -std=c++17 pcl_layout_probe.cpp $(pkg-config --cflags --libs pcl_common) -o pcl_layout_probe` then `./pcl_layout_probe` | 0 each | Confirmed mapping, local serialization offsets and the missing-time fallback described above. |
| `PYTHONDONTWRITEBYTECODE=1 python3 -m pytest Rover/tests/sensors -q -p no:cacheprovider -rs` | 0 | 43 passed. The 11 opt-in lifecycle cases were not rerun and previously passed in A0. |
| `git diff --check` | 0 | Documentation whitespace check passed. |

### Measurements, artifacts and reproducibility

| Scene and phase | Per-input valid poses | Actual Gazebo motion | Raw cloud estimate | Explicit zero-offset estimate |
| --- | ---: | --- | --- | --- |
| Flat, stationary | 33 | 0 m planar | <0.000001 m | <0.000001 m |
| Flat, forward | 35 | 0.917 m planar | <0.000001 m | <0.000001 m |
| Flat, left turn | 25 | +1.377 rad yaw | +1.334 rad | +1.334 rad |
| Landmarks, stationary | 33 | 0 m planar | <0.000001 m | <0.000001 m |
| Landmarks, forward | 34 | 0.900 m planar | <0.000001 m | <0.000001 m |
| Landmarks, left turn | 26 | +1.387 rad yaw | +1.378 rad | +1.378 rad |

- Each measured phase was about 11 pose updates per simulated second, with a maximum pose stamp spacing of 91.000001 ms. All measured pose stamps matched raw acquisition time within 1 ns. The largest observed clock age was 10 ms for the flat run and 17 ms for the landmark run. There were 93 matching pose timestamps per scene across the three measured phases. The landmark run gave identical paired position and yaw over those phases.
- The paired comparison covered 167 flat and 192 landmark clouds, including 900–968 and 1,411–1,500 finite XYZ points per cloud respectively. Every comparison cloud’s explicit-time fixture delivered the unchanged original fields and zero `time` values.
- JSON, probe scripts and logs are under `Rover/artifacts/localization/b2/`. The `paired/` and `paired-landmarks/` directories contain `measurements.json`, both estimator logs, Gazebo, IMU bridge, controller spawner and C&C logs. The parser test output is `pcl-layout.log`. Use a new run name for reproduction.

### Discrepancies, limitations and remaining risks

- The forward-motion failure persisted with more structure and both input layouts. The result does not isolate the root cause. It establishes that making the time field explicit did not resolve the motion deficiency. Fresh, finite odometry alone is insufficient for readiness.
- The pinned source also reserves two initially empty vectors and then writes through indexed access without resizing. That is undefined behavior. Its contribution to the observed forward failure was not established. The LiDAR backward-time check also stores only the previous whole seconds even though it compares fractional seconds. Carry this into the clock-reset audit. [Vector declarations](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/Estimator.cpp#L5-L16) · [Vector writes](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/laserMapping.cpp#L933-L957) · [Timestamp guard](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/laserMapping.cpp#L201-L219)
- The fixture confirms the observed little-endian organized layout. Production validation for other layouts, padding, endianness, malformed messages, and hardware bypass was not performed.

### Decision required and next proposed step

Recommend holding a production B3 adapter while investigating the pinned estimator’s forward-motion failure. A narrowly scoped approved diagnostic should inspect effective LiDAR matches and filter state against Gazebo truth and verify the point-buffer defect separately. Explicit zero offsets are semantically correct and clear the missing-field warning. Their addition by itself does not make the odometry usable. Keep the compatible IMU subscriber QoS change and dependency pin at their approval gates.

**STOP — awaiting the rover software lead’s decision after B2.**

## 2026-11-29 — B2 follow-up, forward-motion diagnosis

### Status

**PASS for the controlled diagnosis.** Incorrect point-cloud density metadata caused the observed loss of LiDAR matches. Correcting that metadata in a temporary build restored forward translation on the landmark course. The separate vector-bounds defect was reproduced. The production candidate still requires corrections and stock-topic verification.

### Observed repository and runtime evidence

- The pinned Unitree preprocessor receives the raw cloud with `is_dense=false`, then populates a separate PCL cloud by testing squared range. Infinite XYZ can pass the lower-bound test. The output cloud retained the default `is_dense=true` despite hundreds of nonfinite returns. The installed PCL 1.14.0 voxel grid skips nonfinite XYZ in its non-dense branch. The stock path handed it a falsely dense cloud and produced only two nonfinite voxel points per scan during the controlled comparison. [Pinned Unitree preprocessor](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/preprocess.cpp#L259-L300)
- The bounds-checked mode ran on a real cloud through map bootstrap and reached the first access with both vector sizes zero and both capacities two. Replacing the first unchecked access with `at(0)` threw `std::out_of_range` and the estimator exited with SIGABRT (Python process status −6). The checked failure confirms that the unsafe path is exercised. The resize-only control continued to reject every LiDAR update, isolating the translation failure from the vector defect.
- The controlled run used three instances of the same diagnostic binary, sharing one gazebo trajectory, one cloud topic and one IMU topic. All received the same valid headers and explicit zero point offsets. The modes preserved stock behavior, resized the vectors alone, or additionally set the voxel input's `is_dense` flag from the actual count of finite XYZ. The density check changed metadata at the estimator boundary and preserved the original messages and all points before the existing PCL filter.

### Measurements

The forward segment in the controlled run measured **0.912024 m** in Gazebo. Counts are from 34 scans in the same simulated time window.

| Estimator diagnostic mode | Finite voxel points per scan, median | Scans with accepted LiDAR updates | Effective matches per scan, median | Estimated planar travel |
| --- | ---: | ---: | ---: | ---: |
| Stock behavior | 0 | 0/34 | 0 | <0.000001 m |
| Vector sizing only | 0 | 0/34 | 0 | <0.000001 m |
| Vector sizing and correct density | 109 | 34/34 | 104 | 0.912607 m |

- Before voxel filtering, the three modes reported the same forward medians of 1,226 total points and 722 finite points. Correct density yielded 104–127 finite voxel points per scan, with substantial X-facing surface normals in the accepted matches. The median filter forward velocity was 0.319 m/s with correct density and approximately zero in both controls.
- In a separate run with both corrections enabled, the raw and explicit-time inputs each accepted **35/35** forward scans and estimated **0.933000 m** across the measured forward phase. Gazebo traveled **0.920048 m** in that phase. The 210 paired per-scan diagnostic state records matched at their recorded precision. The raw path logged 218 missing-time warnings and the explicit path logged zero. The tested PCL fallback delivers the same zero offsets and estimator behavior with a warning.
- The observed IMU X acceleration was near zero in both forward diagnostics, including the sampled command onset. This is a separate simulation fidelity observation. The density control isolated the loss of LiDAR constraints regardless of the IMU's forward acceleration.

### Implementation changes and test results

The approved follow-up copied build inputs from the pinned Git revision into the ignored `Rover/artifacts/localization/b2/translation-diagnostic/` workspace. The diagnostic build added per-scan counters, the optional bounds guard and the two controlled corrections. The existing pinned checkout, rover production code and dependencies remained untouched.

| Check | Exit | Actual result |
| --- | ---: | --- |
| `CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon --log-base colcon-log build --executor sequential --event-handlers console_direct+ --cmake-args -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF` from the isolated workspace with the B1 `pcl_ros` overlay | 0 | ARM64 Jazzy build finished in 52.1 s for the package. |
| `python3 probe.py bounds-check --bounds --domain 178` | Observer 0, estimator −6 | Expected bounds failure reproduced. Remaining processes exited 0. |
| `python3 probe.py cohort --domain 179` | 0 | All seven managed processes exited 0. Validated 200 comparison clouds byte-for-byte and obtained the match and motion results above. |
| `python3 probe.py corrected-pair --compare-inputs --domain 178` | 0 | All six managed processes exited 0. Validated 196 comparison clouds and matched the two corrected input paths. |
| `python3 summarize.py cohort` and `python3 summarize.py corrected-pair` | 0 each | Generated per-phase scan and filter summaries. |

Source Jazzy, the A0 C&C install, the B1 `pcl_ros` install and the diagnostic install before running the probe. Reproduction source, `diagnostic.patch`, `build.log`, per-run JSON and subscriber, simulator and estimator logs are in the ignored diagnostic workspace. All runs used the same scripted C&C and landmark fixture from B2 and a diagnostic reliable IMU bridge. Prior production sensor and C&C regressions remain applicable.

### Decision required and next proposed step

Recommend approving a narrow patch to the selected Point-LIO candidate that handles nonfinite returns correctly at preprocessing, resizes the two vectors, and requests compatible IMU subscriber QoS. Then validate against the existing `/imu/data` and `/lidar/points` in an isolated production-like run. Keep the raw bridge and sensor defaults. The B3 adapter is unnecessary to restore motion in the tested setup. Its remaining potential value is making the simultaneous timing contract explicit instead of depending on the current PCL fallback. Decide that separately after the fork corrections and native-topic test.

**STOP — awaiting approval of the candidate corrections and native-topic verification.**

## 2026-11-29 — B2 closeout, approved Point-LIO patch and native-topic verification

### Status

**PASS for patched native-topic acquisition and the landmark motion smoke test.** The flat-world run delivered valid, fresh output and tracked yaw, with negligible estimated forward travel. The conditional B3 adapter and the permanent dependency pin remain at their approval gates.

### Implementation changes

The rover software lead approved the three candidate corrections. Added [the reproducible vendor patch](../../Rover/patches/point_lio/0001-fix-rover-sensor-ingestion.patch) against Dfloreaa revision `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`.

- The Unitree preprocessor rejects nonfinite XYZ before voxel filtering even when the input density flag is incorrect. It retains valid returns and the established blind-range and point-time handling.
- Both point vectors are resized before the estimator indexes them.
- The dedicated IMU subscriber uses `rclcpp::SensorDataQoS()`, matching the stock best-effort, volatile publisher. The LiDAR subscriber already used that profile.

The patch is applied and tested in an ignored build overlay. The pinned checkout remains available as an unmodified negative control. The rover manifest does not yet import Point-LIO. Motion tests used the stock raw ROS topics directly, with the headless test launcher and test-only landmarks where specified.

### Commands executed and actual results

| Command or check | Exit | Actual result |
| --- | ---: | --- |
| `git -C <clean Point-LIO checkout> apply --check --whitespace=error <absolute patch path>` | 0 | Checked both hunks in the clean pinned Git checkout. |
| `git apply --check --whitespace=error --directory=Rover/artifacts/localization/b2/native-candidate/src/point_lio <patch>`, then the same command without `--check` | 0 each | Applied to the explicit archive path and verified all three changes in the source. Reverse application check passed. |
| `CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon --log-base colcon-log-applied build --executor sequential --event-handlers console_direct+ --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DBUILD_TESTING=OFF` | 0 | ARM64 Jazzy build completed in 32.9 s with the B1 `pcl_ros` overlay. C++ bounds assertions were enabled for the verification runs. |
| `python3 run_preprocessor_check.py` | 0 | The patched parser retained exactly the two valid returns in mixed fixtures with either density flag, retained a real nonzero timing sample, returned zero points from an all-invalid input, and handled the next valid cloud. The pinned control retained four mixed points and two all-invalid points, returning the expected 1. |
| `python3 verify_native.py landmarks-native --landmarks --domain 180` | 0 | Both stock inputs matched. Initialized, tracked motion with landmarks, and tore down cleanly. |
| `python3 verify_native.py flat-native --domain 181` | 0 | Both stock inputs matched. Initialized, tracked yaw, characterized the weak translation estimate, and tore down cleanly. |
| `PYTHONDONTWRITEBYTECODE=1 python3 -m pytest Rover/tests/sensors -q -p no:cacheprovider -rs` | 0 | 43 passed. The 11 opt-in lifecycle cases were exercised previously in A0 and skipped here. |

The first archive build used `git -C <archive> apply`, which discovered the parent rover Git repository and skipped both patch paths. The compiled parser check failed and the run timed out waiting for estimator readiness, with the known reliable-IMU incompatibility in the log. Those failures are preserved. The corrected commands above targeted the archive explicitly, verified the edits, and rebuilt before rerunning the checks.

### Observed runtime evidence

There was exactly one publisher on each sensor topic, the existing `rover_imu_bridge` or `rover_lidar_bridge`. Each patched estimator subscription and publisher reported best-effort, volatile QoS. No test bridge or point-cloud converter provided an estimator input. Both runs passed the built-in sensor readiness checks. Native and ROS cloud header/layout/payload comparisons matched all **348** sampled clouds across the two runs.

| Scene | Forward Gazebo / Point-LIO travel | Left-turn Gazebo / Point-LIO yaw |
| --- | --- | --- |
| Landmark scene | 0.910 m / 0.931 m | +1.326 rad / +1.324 rad |
| Default flat world | 0.907 m / 0.00053 m | +1.365 rad / +1.360 rad |

- Gazebo truth in the motion table is interpolated to the estimator's endpoint timestamps. Each measured stationary or moving phase had normalized, finite poses at about **11 Hz**, with no gap exceeding 91.000001 ms. Pose stamps matched cloud acquisition time within 1 ns. The largest age observed relative to the received clock was 14 ms. Both bounds-checked estimators and all other managed processes exited 0.
- The independent IMU observer saw 2,039 messages with a maximum 40 ms gap in the landmark run and 1,968 messages with a maximum 10 ms gap in the flat run. These are subscriber observations, so they do not establish which messages reached the estimator. Measure delivery under load at the later estimator gate.
- The default flat world still produces near-zero estimated translation despite valid cadence. This contrasts with the landmark run and limits use of flat-world output as a motion acceptance signal. Full accuracy and failure behavior remain later validation work.
- Native raw clouds retain the missing-`time` warning. The pinned PCL fallback and the prior raw-versus-explicit B2 comparison establish zero offsets for this tested stack. Native tests added no per-point offsets and preserved the raw cloud.

### Artifacts and reproduction

Evidence is in `Rover/artifacts/localization/b2/native-candidate/`, including the checked build, preprocessor check and logs, `landmarks-native/` and `flat-native/` JSON, output logs and the first failed attempt. The patched and negative-control binaries use the same parser test source. To reproduce the native runs, source Jazzy, the A0 C&C overlay, B1 PCL overlay and the candidate overlay. Use a new run name. The completed native runs removed their temporary worlds.

### Decision required and next proposed step

Recommend skipping the conditional B3 adapter for the verified pinned stack. Native acquisition already passed after the estimator fixes, and the adapter would make the time field explicit and remove the warning. If the project requires explicit timing independent of PCL's pinned fallback, approve B3 separately. Otherwise, proceed to Component C and keep the permanent dependency pin for D1.

**STOP — awaiting approval of the B3 decision and next component.**

## 2026-11-29 — B3 decision and Component C, calibration and synchronization

### Status

**B3 skipped by lead approval for the verified Point-LIO and PCL 1.14.0 stack.** Recheck the raw cloud's zero-offset fallback when either version changes.

**Component C PARTIAL.** Model-derived extrinsics, stationary startup, nominal sensor timing, offset sign and units, and pause/resume passed. The pinned estimator emitted a backward-stamped estimate for a same-second cloud regression, resumed output across a permanent IMU gap, and rejected measurements from an earlier clock epoch during replay.

### Implementation and parameter mapping

- The [calibration helper](../../Rover/launch/localization/calibration.py) composes the fixed `base_link` → sensor chains from the expanded description, including `lidar_stand`, and solves `base_T_imu * imu_T_lidar = base_T_lidar`. The [model tests](../../Rover/tests/sensors/test_localization_calibration.py) cover the stock stand and sensor center, a translated IMU with rotations on both mounts, and a missing fixed chain. The live probe passed the helper's values from `/robot_description` to the estimator and independently compared them with live TF. The production launch wiring belongs to D.
- Point-LIO uses `p_imu = mapping.extrinsic_R * p_lidar + mapping.extrinsic_T`. The Eigen initializer takes the nine rotation elements in row-major order. Translation is in meters. The helper sets `mapping.extrinsic_est_en=false`. The live TF comparisons agreed within `1e-12`. [Pinned point transform](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/laserMapping.cpp#L122-L129) · [Matrix element order](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/include/common_lib.h#L24-L27)
- Point-LIO subtracts `common.time_lag_imu_to_lidar` in seconds from each incoming IMU stamp. Both native runs used zero lag and `use_sim_time=true`. Native buffering waits for corrected IMU time to reach the scan end. For these simultaneous snapshots the scan end is the cloud header time. [Pinned synchronization path](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/laserMapping.cpp#L337-L416)
- With `use_imu_as_input=true`, the filter takes gyro directly in rad/s and scales specific force by `9.81 / mapping.acc_norm`. The probe used `mapping.acc_norm=9.81` for unity gain on m/s² input and `mapping.gravity=[0, 0, -9.8]` for the Gazebo world. B2 used 9.8 for normalization, equivalent to about 0.10% acceleration gain. The probe set `mapping.imu_time_inte` to 0.01 s and 0.02 s for the respective rates. Enabled-IMU propagation uses time steps from message stamps. Stationary initialization accumulates about 100 IMU samples before map bootstrap. The motion fixture waited for live sensor data and TF, controller activation, and fresh valid estimates.
- `mapping.gyr_cov_input`, `mapping.acc_cov_input`, `mapping.b_gyr_cov`, and `mapping.b_acc_cov` populate the process covariance `Q` diagonals directly. Covariance propagation adds `Q * dt²`. The alternate output-state path uses `mapping.vel_cov`, `mapping.gyr_cov_output`, and `mapping.acc_cov_output` as process terms. Its `mapping.imu_meas_omg_cov` and `mapping.imu_meas_acc_cov` populate the gyro and accelerometer measurement covariance diagonals. `mapping.lidar_meas_cov` sets LiDAR measurement noise. The pinned processing path ignores ROS IMU covariance. Simulated injection noise stayed at zero, and the probe retained B2 estimator noise values as diagnostic inputs. [Pinned noise model](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/Estimator.cpp#L33-L65)
- `check_satu` masks individual axes of the output-path IMU update at `0.99 * mapping.satu_acc` or `0.99 * mapping.satu_gyro` in the raw units. The tested IMU-input path bypasses that mask. The probe set 30.0 m/s² and 35.0 rad/s for parity with B2. Hardware limits, mode selection and estimator noise tuning remain integration decisions. [Pinned saturation implementation](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/Estimator.cpp#L355-L395)

### Measurements

| Live measurement | Stock IMU | Rotated and translated 50 Hz IMU fixture |
| --- | --- | --- |
| LiDAR origin in IMU frame, m | (0.075, 0, 0.0575) | (0.073002, 0.007139, −0.001010) |
| LiDAR rotation in IMU frame, row-major | Identity | [0.920961, 0.186688, 0.342020, −0.339654, 0.814788, 0.469846, −0.190959, −0.548879, 0.813798] |
| Stationary specific force in IMU frame, m/s² | (0, 0, +9.800) | (+3.352, +4.604, +7.975) |
| Left-turn body gyro Z / Gazebo truth, rad/s | +0.60330 / +0.60336 | +0.60157 / +0.60289 |
| Native-to-ROS matches | 500 of 500 IMU stamps and values, 54 of 54 cloud stamps | 100 of 100 IMU stamps and values, 21 of 21 cloud stamps |
| Largest observed IMU bracket distance from a cloud | 10 ms | 20 ms |
| Readiness and output | 4.187 sim s, ~11 Hz, pose stamps within 1 ns of cloud stamps | 4.461 sim s, ~11 Hz, pose stamps within 1 ns of cloud stamps |

- **Pause and resume.** After in-flight callbacks settled, a 1.0 wall-second pause left `/clock`, IMU, LiDAR and odometry unchanged. Eight new odometry updates arrived after unpause. The live runs used the stock bridges and one publisher per sensor topic. Motion used the C&C script and the test-only landmark scene.
- **Delayed or absent IMU.** An isolated replay published unmodified Gazebo-acquired messages and a controlled `/clock`. Neither instance produced estimates during 0.75 wall seconds of withholding IMU. For the 7.455 s cloud, zero lag first released the scan at a raw IMU stamp of 7.460 s. The +0.050 s setting first released it at 7.510 s. Both output stamps matched the cloud to within 1 ns.
- **Dropped IMU.** Omitting 35 samples left a 360 ms IMU gap. Both instances stalled until an IMU sample arrived beyond the pending scan, then published a finite normalized pose for it. The native gate checks the latest IMU time. Continuous coverage and motion accuracy across gaps remain unverified.
- **Subsecond regression.** The zero-offset estimator published 7.363999999 s after receiving the 7.364 s cloud following the 7.455 s cloud. The +50 ms instance also published the older stamp when another IMU sample released it. Neither reported LiDAR loopback. Both reported loopback for a regressing IMU message. The LiDAR guard stores the last whole second. [Pinned LiDAR guard](https://github.com/dfloreaa/point_lio_ros2/blob/a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7/src/laserMapping.cpp#L201-L219)
- **Clock reset.** A Gazebo time-only reset moved `/clock` from about 19.734 s to 0 s. In the two-wall-second window the observer saw five IMU samples, one cloud and one estimate from the old epoch. Fresh sensor stamps from the earlier epoch did not arrive in that window. The separate replay delivered 51 actual earlier IMU messages and five earlier clouds to the running instances. Both guards logged loopback and the instances published zero new estimates. The guards return before clearing their buffers. Integrated reset recovery remains pending.

### Commands, regressions and artifacts

Source `/opt/ros/jazzy/setup.bash` and the A0 C&C, B1 PCL and B2 native candidate `install/local_setup.bash` files in that order. From the repository root, use new run names and free ROS domains. The exact estimator invocations, captured samples, JSON and process logs are under ignored `Rover/artifacts/localization/c/`. The live runs used the existing ARM64 Jazzy Point-LIO binary with C++ bounds assertions and per-run Gazebo partitions. All managed processes in the accepted runs exited 0 and left no temporary SDF worlds. Replay exit 0 indicates evidence collection completed.

| Check | Exit | Actual result |
| --- | ---: | --- |
| `python3 Rover/artifacts/localization/c/probe.py nominal --domain 182` | 1 | The observer passed a four-element tuple to the five-element B2 pose reader after TF and stationary startup passed. Managed processes exited 0. |
| `python3 Rover/artifacts/localization/c/probe.py nominal-retry --domain 183` | 0 | Corrected the observer tuple, recorded 555 real messages and verified stock calibration, motion, pause/resume and the time-only reset. |
| `python3 Rover/artifacts/localization/c/probe.py rotated --rotated --domain 186` | 0 | Verified nonzero mount, gravity, timing and scripted turn. |
| `python3 Rover/artifacts/localization/c/probe.py timing-replay --domain 184 --replay nominal-retry` | 1 | The observer counted a prior queued scan as the target release. Both estimators exited 0. |
| `python3 Rover/artifacts/localization/c/probe.py timing-retry --domain 185 --replay nominal-retry` | 0 | Matched the target release by acquisition stamp, then captured the delay, loss and regression behavior. |
| `PYTHONDONTWRITEBYTECODE=1 python3 -m pytest Rover/tests/sensors -q -p no:cacheprovider -rs` | 0 | 46 passed, including 3 calibration tests. The 11 opt-in lifecycle cases passed in A0 and were skipped in C. |
| `colcon build` with Component C artifact paths from `Rover/` | 1 | Recursive discovery included duplicate Point-LIO packages from B1 and B2 forensic overlays. |
| `colcon build --base-paths src --build-base artifacts/localization/c/colcon-build --install-base artifacts/localization/c/colcon-install --symlink-install --event-handlers console_direct+` | 0 | Clean C&C build passed with discovery restricted to the source tree. |
| `colcon test --base-paths src --build-base artifacts/localization/c/colcon-build --install-base artifacts/localization/c/colcon-install --event-handlers console_direct+ --return-code-on-test-failure` and `colcon test-result --test-result-base artifacts/localization/c/colcon-build --verbose` | 0 each | 37 colcon-reported tests, 0 errors, 0 failures, 0 skipped. |
| `git diff --check` | 0 | Whitespace check passed. |

### Decision required and next proposed step

Recommend approving a narrow Point-LIO patch to store the full-precision LiDAR timestamp and verify rejection of older scans. Component D needs a readiness policy for IMU gaps and clock epochs before motion uses the estimate. Verify the integrated restart and reacquisition path and the launch manager's independent sensor failure containment there. Physical clock behavior, measured hardware extrinsics, and hardware IMU noise and saturation remain deferred.

**STOP — awaiting approval before timestamp hardening or Component D.**

## 2026-11-29 — Component C follow-up, LiDAR timestamp guard

### Status

**PASS for the approved subsecond LiDAR fix.** Both patched instances rejected the regressing scan and published a valid estimate for the next in-order scan. The Component C readiness and restart checks that depend on D remain pending.

### Implementation and evidence

The lead approved the narrow timestamp fix and replay verification. [Patch 0002](../../Rover/patches/point_lio/0002-reject-regressing-lidar-timestamps.patch) makes the LiDAR input guard compare and retain acquisition time with fractional seconds. It records the drop before the scan reaches the input buffer. The test build applied patches 0001 and 0002 to a separate checkout of `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`.

Both replay runs used the same original Gazebo sensor capture and settings. Each run started two estimators at 0 and +0.050 s IMU lag and used one replay publisher per sensor topic. The probe sent a 7.455 s cloud, the earlier 7.364 s cloud within the same second, and the next in-order 7.546 s cloud with IMU coverage.

| Verification | Patch 0001 only | Patches 0001 and 0002 |
| --- | --- | --- |
| 7.364 s regressing cloud | Both published odometry stamped 7.363999999 s after processing 7.455 s. The +50 ms instance published the regressing estimate when more IMU arrived. | Both logged a drop and neither published an estimate for the older cloud. |
| 7.546 s next in-order cloud | Both subsequently emitted an estimate for this scan. | Both emitted one finite, normalized pose stamped 7.546 s. |
| Estimate stamp ordering across the replay | Both regressed. | Both streams increased strictly. |

The patched replay also reproduced the pending system behavior. With 36 IMU samples omitted across a 370 ms interval, both estimators published a finite pose after the next IMU sample covered the pending scan. On a clock rewind, the replay sent 51 earlier IMU samples and five earlier clouds. Both estimator input guards rejected them and emitted zero new estimates. No integrated restart or readiness behavior was exercised by this replay.

### Commands and regression results

Run replay from the repository root after sourcing Jazzy, the B1 PCL overlay and the corresponding candidate's `install/local_setup.bash`. Use a fresh run name and an unused ROS domain. Both replay sessions used bounded wall deadlines, separate ROS domains and no live sensor publishers. All four estimator processes exited 0. Evidence and the replay script are under ignored `Rover/artifacts/localization/c/`, with observer outputs and process logs in `lidar-guard-control/` and `lidar-guard-fixed/`.

| Command or check | Exit | Actual result |
| --- | ---: | --- |
| `git -C <clean pinned checkout> apply --check --whitespace=error <0001> <0002>`, then apply both in an isolated pinned checkout and run `git diff --check` there | 0 each | Both patches applied and the resulting source passed the whitespace check. |
| `CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon --log-base colcon-log build --base-paths src --executor sequential --event-handlers console_direct+ --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS -DBUILD_TESTING=OFF` from `lidar-guard/` | 0 | ARM64 Jazzy build finished in 70 seconds using the B1 PCL overlay. `readelf -h` confirmed ELF64 AArch64. |
| `python3 Rover/artifacts/localization/c/probe.py lidar-guard-control --domain 187 --replay nominal-retry --require-lidar-guard` | 1, expected | The guard assertion caught the backward estimate in the patch 0001 control. |
| `python3 Rover/artifacts/localization/c/probe.py lidar-guard-fixed --domain 188 --replay nominal-retry --require-lidar-guard --candidate Rover/artifacts/localization/c/lidar-guard` | 0 | Both offsets passed the drop, in-order recovery and monotonic output assertions. |
| `PYTHONDONTWRITEBYTECODE=1 python3 -m pytest Rover/tests/sensors -q -p no:cacheprovider -rs` | 0 | 46 tests passed. The 11 opt-in lifecycle cases were exercised in A0. The previous Component C C&C regression results still apply. |
| `git diff --check` from the repository root | 0 | Whitespace check passed. |

### Decision required and next proposed step

Recommend approval to start D1 with the pinned commit and verified patch stack. Carry forward IMU gap readiness, clock-reset restart and reacquisition, and independent sensor failure containment as explicit D checks. The replay verifies in-order processing after a single late scan and reproduces the need for a separate response to clock-epoch changes.

**STOP — awaiting approval before Component D1.**

## 2026-12-01 — Component D1, dependency and configuration

### Status and authorization

**PASS for D1 dependency reproduction, configuration loading and bounded native
motion checks.** This is not acceptance of canonical odometry, integrated
readiness, map tuning or mission performance. The lead approved starting D1
after the VM storage recovery and explicitly approved retaining C's IMU-input
mode and provisional noise values for D1 validation.

The checkout started clean on `localization` at `65b79a0` (the complete handoff).
The host had 37 GB free and no Docker images or containers. The repository Dev
Container was rebuilt and started as `f3c1455b7984`, with the workspace mounted
at `/workspaces/Payload26_27`. No existing artifacts or Docker volumes were
deleted. Changes remain in the working tree; no commit, push or PR was made.

### Implementation changes

- `Rover/rover.repos` now pins dfloreaa Point-LIO at
  `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`, with key `point_lio` relative to
  `src/external`. The actual imported Git checkout was verified at that commit.
- `Rover/scripts/localization/apply_point_lio_patches.sh` applies approved patches
  0001 and 0002 together. It verifies the actual Git root, revision, staged state
  and complete patched result using a temporary index. It supports repeat runs
  and refuses partial or unrelated source changes without overwriting them.
  Three tracked upstream runtime log outputs are excluded from working-tree
  comparisons and left untouched. No new vendor correction was introduced.
- `.devcontainer/Dockerfile` adds system `pcl_ros`, `pcl_conversions`, Eigen,
  Python development headers and NumPy. The environment verifier now checks
  both PCL ROS packages. `rosdep install` and `rosdep check` confirmed all declared
  dependencies; no forensic overlay is sourced by the new build.
- `Rover/config/localization/point_lio.yaml` contains the shared dedicated-sensor
  baseline; `point_lio_sim.yaml` supplies simulation time, zero lag, 100 Hz IMU,
  11-ring LiDAR, Gazebo gravity and the retained C diagnostic map/filter values.
  Approved provisional gyro/acceleration/bias/LiDAR covariance settings are
  0.01/0.1/0.0001/0.01 respectively (both bias terms are 0.0001).
- Neither YAML duplicates mounting transforms. The test runner composes both
  files with `point_lio_extrinsic_parameters()` from the actual expanded robot
  description, compares its result to live TF, and checks all **41** effective
  parameters through the running node's parameter service. D3 must wire the
  same composition into production bringup; YAML alone is not a launch.
- The localization config README and development setup document the import,
  patch, system dependency, C++17 build and configuration composition workflow.
  Raw sensors, model, controller defaults, C&C and shared launch were unchanged.

### Build and reproduction evidence

Platform: Ubuntu 24.04 ARM64 VM, ROS Jazzy, Gazebo Sim **8.15.0**,
`pcl_ros` **2.6.5**, PCL **1.14.0**, Eigen **3.4.0**, `ros_gz_bridge` **1.0.25**,
`gz_ros2_control` **1.2.20**. PCL resolves from `/opt/ros/jazzy`, Eigen from
`/usr/share/eigen3/cmake`. The compiled estimator is ELF64 AArch64. The generated
workspace setup chains only Jazzy and this workspace, not prior overlays.
The full package manifest is retained at
`Rover/artifacts/localization/d1/dependencies.tsv`.

Inside the container, source `/opt/ros/jazzy/setup.bash` explicitly for
noninteractive commands. From `Rover/`, the successful build used:

```bash
mkdir -p src/external
vcs import src/external < rover.repos
bash scripts/localization/apply_point_lio_patches.sh
rosdep update --rosdistro jazzy
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --base-paths src \
  --executor sequential --symlink-install --event-handlers console_direct+ \
  --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/local_setup.bash
colcon test --base-paths src --return-code-on-test-failure --event-handlers console_direct+
colcon test-result --verbose
```

| Command/check | Exit | Actual result |
| --- | ---: | --- |
| Checked-in Dockerfile build, then Dev Containers CLI `up` using repository configuration | 0 each | Container restored; post-create environment verification had 0 failures, including real ROS talker/listener traffic. |
| `vcs import`, patch helper, `rosdep update`, `rosdep install` | 0 each | Exact revision and both patches present; system dependencies satisfied. |
| Initial build / sensor pytest through an unsourced noninteractive shell | 1 / 2 | Missing `ament_cmake` / Python `xacro` environment; corrected invocation, no dependency or test weakening. |
| Explicitly sourced build above | 0 | Both packages built in 66 seconds; C++17 and bounds assertions confirmed in CMake cache. Upstream CMake deprecation/GCC ABI notes remain. |
| `PYTHONDONTWRITEBYTECODE=1 python3 -m pytest Rover/tests/sensors -q -p no:cacheprovider -rs` | 0 | 46 passed; 11 opt-in cases skipped here and run separately below. |
| `colcon test` / `colcon test-result --verbose` | 0 each | 37 colcon-reported C&C tests, 0 errors, 0 failures, 0 skipped. Upstream Point-LIO defines no additional test suite. |
| `ROVER_LIDAR_RUNTIME_TESTS=1 PYTHONDONTWRITEBYTECODE=1 python3 -m pytest Rover/tests/sensors/test_lidar_lifecycle.py -v -p no:cacheprovider --basetemp=Rover/artifacts/localization/d1/lifecycle` from repo root | 0 | All 11 lifecycle cases passed in 78.67 seconds using the configured display, including C&C, bridge exit and early terminal shutdown. This is lifecycle evidence, not visual inspection of rendered geometry. |
| `python3 Rover/artifacts/localization/d1/check_patch_helper.py` | 0 | Eight cases passed: clean apply, repeat, generated-log preservation, rejection/preservation of source edits and staged edits, partial stack rejection, wrong revision rejection, enclosing-repository archive rejection. Rejections exited 1 as expected. |
| Post-runtime patch-helper verification / `rosdep check` | 0 each | Reviewed source stack unchanged after runtime; all system dependencies satisfied. |
| Initial version probe for unprefixed `libgz-*` packages | 1 | Those names are not the installed Jazzy vendor package names. Corrected vendor query and `gz sim --version` exited 0; full manifest retained. |
| `git diff --check`, shell syntax and YAML parsing | 0 | Passed. |

### Native runtime and replay measurements

The D1 runners adapt the previous B2/C forensic probes to the normal installed
binary and rover-owned YAML. They remain **test-only artifacts** under
`Rover/artifacts/localization/d1/`; their fixture helpers are under the prior
`a0/`, `b1/`, `b2/` and `c/` artifact directories. A fresh clone without artifacts
cannot run these diagnostic commands unchanged. Dependency/build reproduction
above does not depend on those artifacts. Reusable production bringup belongs
to D3 and durable scenario tooling to G.

Headless live tests reuse the existing view launch, dedicated stock bridges and
scripted C&C path. The wrapper suppresses GUI only for these live probes and
adds landmarks only for the positive control. Estimator TF is remapped to
`/d1/native/tf`, so standalone wheel TF retains ownership. The runner waits for
sensor messages, TF, controller activation and eight valid estimates before
motion; this test criterion is not an approved production readiness policy.
Deadlines use monotonic wall time. Motion scoring uses acquisition-matched
Gazebo truth with the existing B2 smoke assertions, not new mission tolerances.

From the repository root after sourcing Jazzy and `Rover/install/local_setup.bash`:

| Command (prefix `python3 Rover/artifacts/localization/d1/`) | Exit | Evidence |
| --- | ---: | --- |
| `verify_native.py landmarks --domain 191 --landmarks` | 0 | Ready at 4.651 sim s; all 41 parameters matched. Forward 0.831029 m estimated / 0.820841 m truth; turn 1.365793 rad / 1.366851 rad. Stationary displacement 0.001285 m over the 3-second window. 169/169 native/ROS cloud payloads matched; 2053 observed IMU samples, max gap 10 ms. |
| `verify_native.py flat --domain 192` | 0 | Characterization only: 0.000000186 m estimated / 0.818093 m truth forward, turn 1.327816 rad / 1.362433 rad. A 290 ms observer IMU gap was recorded; its location/source was not captured by the original observer. |
| `verify_native.py flat-gap-check --domain 195` | 0 | Added native IMU observations and gap-location recording. 1922 ROS IMU samples, max gap 10 ms; no native gaps over 10 ms. Degeneracy persists without a gap: 0.000000249 m estimated / 0.911600 m truth; turn 1.296352 rad / 1.321597 rad. The earlier 290 ms gap was not reproduced and is not explained by this retry. |
| `replay.py timestamp-replay --domain 193 --replay /workspaces/Payload26_27/Rover/artifacts/localization/c/nominal-retry --require-lidar-guard` | 0 | Both zero/+50 ms instances rejected the 7.364 s scan after 7.455 s, then emitted one valid estimate at 7.546 s. Output stamps increased strictly. +50 ms lag required exactly 50 ms more IMU coverage. |

Live stationary/forward/turn phases produced approximately **11 Hz** fresh
estimates, maximum scan-to-estimate stamp difference **1 ns** and phase sample
gaps about **91 ms**. In the landmark run, the largest observer-measured estimate
age across those phases was **14 ms** of simulation time. Both stock bridge
publishers and estimator subscriptions were best effort/volatile. All live and
replay managed processes exited 0 and removed their temporary SDF worlds.

Replay again withheld estimates while required IMU coverage was absent, then
produced a pose after a **370 ms gap** when the endpoint sample arrived. After
replaying 51 IMU messages and five clouds from an earlier clock epoch, both
instances rejected them and emitted no new estimates. This reproduces the C
limitations; it does not implement recovery or establish accurate motion across
gaps. The unexplained observed gap in the first flat run reinforces the need
for integrated coverage checks rather than relying on finite output.

### Remaining limits and next gate

- Flat-world forward translation remains unusable despite fresh finite output.
  A passing characterization runner is not a passing translation acceptance test.
- D2 must measure output/map/resource tradeoffs and select tuning. The retained
  200 m cube, 0.5 m voxels, 20 m range and 0.5 m blind distance are C diagnostic
  settings, not approved final performance parameters. Upstream opens/truncates
  three tracked debug files even with runtime logging disabled; evaluate writes
  and storage behavior in D2 before changing vendor code.
- D3 still owns production parameter/extrinsic composition, sensor/rate config
  coordination, IMU gap readiness, clock-reset restart/reacquisition and independent
  sensor failure containment. No production launch or health node was added.
- E still owns native pose/twist/covariance verification and canonical `/odom`
  plus sole `odom -> base_link` authority. F and G remain separate checkpoints.
- The PCL missing-`time` fallback remains tied to the verified 1.14.0 stack.
  Upstream root GPLv2 text versus BSD package metadata remains unresolved before
  distribution. Physical hardware, Pi 5 performance and mission thresholds are
  unverified.

**STOP — D1 complete within scope; awaiting approval to begin D2.**
