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


## 2026-12-01 — Component D2, output/map/resource verification checkpoint

The lead approved starting D2, then explicitly approved an isolated test-only
Point-LIO diagnostic build and a temporary long landmark course for a
15-minute simulated drive. D1 was committed by the user as `453ff77` before
this session. Production configuration, vendor patch stack, C&C and the default
world remain at that commit. D2 diagnostic sources and records are ignored
under `Rover/artifacts/localization/d2/`.

The source audit found a 30 m map-edge margin at the 20 m `mapping.det_range`:
100/150/200 m cubes first shift near 20/45/70 m of estimated travel from the
initial center. Shift steps are 18/40.5/63 m respectively. `det_range` controls
this map movement and is not an independent maximum-range filter in the
Unitree parser; the simulated LiDAR itself limits acquisitions to 20 m.
`cub_needrm` retains historical deletion boxes (`shrink_to_fit` does not clear
it). This is being measured without changing production algorithm behavior.
All snapshot point offsets are zero, so the native point-time grouping offers
no additional publication times simply by enabling the high-rate option.

The first replay invocation had an observer syntax error (exit 1), fixed before
any experiment ran. The corrected baseline and the five serial short
comparisons exited 0, each replaying the same original Gazebo acquisition
messages. The isolated diagnostic adds periodic tree size/valid-count/backlog
observations and eviction reports; later it also records callback input counts.
It does not change map decisions or estimation. Its initial short replay
matched the production baseline's stamps and pose values exactly.

Short landmark replay (about 19 s of output, common first-pose alignment only):

| Scan/map voxel m; cube m | Fresh Hz | CPU, percent of one core | Peak RSS MiB | Position RMSE m | Final error m |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0.5/0.5; 200, production baseline | 11.00 | 19.7 | 164.1 | 0.0094 | 0.0064 |
| 0.5/0.5; 200, high-rate option | 11.00 | 21.0 | 164.2 | 0.0094 | 0.0064 |
| 0.5/0.5; 200, diagnostic build | 11.00 | 21.0 | 164.2 | 0.0094 | 0.0064 |
| 0.1/0.2; 100, diagnostic build | 11.00 | 55.9 | 174.7 | 0.0488 | 0.0737 |
| 0.1/0.1; 100, diagnostic build | 11.00 | 46.5 | 175.5 | 0.6904 | 1.1321 |
| 0.1/0.3; 100, diagnostic build | 11.00 | 47.5 | 174.6 | 0.0750 | 0.1124 |

All short comparisons covered every scan after initialization and exited
cleanly. This is a small trajectory comparison, not mission acceptance or Pi
performance. No rate limiter or parameter adoption is justified by these data.

The first 30-second course pilot used isolated panels and 0.1/0.2 m filtering;
finite fresh poses failed to track longitudinal motion. It remains a failed
positive-control experiment despite its acquisition runner exiting 0. The
revised test fixture adds continuous side walls to the temporary world. With
baseline 0.5/0.5 m filtering and a 100 m cube, the revised pilot recorded 5.60 m
of actual forward/reverse travel, maximum excursion 2.976 m truth / 3.000 m
estimated, 0.0104 m RMSE and 0.0032 m final error. Its truth sampling had a
maximum 37 ms bracket gap. All managed pilot processes exited 0. Each course
run retains its own fixture generator and command script.

The completed measurements and D2 decision gate follow. No production tuning
was adopted from the short sweep.


### D2 status: PARTIAL — measured rate/resources; orientation and tuning unresolved

The authorized long-course run completed **903 mission simulation seconds**
(900-second command script plus the observer's final observation), in
**927.634 wall seconds**, real-time factor **0.9734**. It traveled **259.839 m**
according to Gazebo body-pose samples, reaching about 127 m from the start.
The return endpoint was about −5.84 m, so this was not assumed to be a perfectly
closed path from the command script. Scoring uses actual truth, acquisition
stamps and one common initial pose alignment, never a full-trajectory fit.

The fixture extends the temporary world's ground visual and adds side walls
and alternating panels along a corridor. It does not change the checked-in
world or use truth as an estimator input. Real IMU/LiDAR messages and stamps
were captured to a **647 MiB SQLite file**. Geometry is a synthetic positive
control, not a physical terrain or Unitree scanning-pattern claim.

| Long-course measurement | Observed result |
| --- | ---: |
| Native fresh output | Approximately 11.000 Hz; valid normalized poses and increasing stamps |
| Maximum output stamp interval in the scored interval | 91.000001 ms |
| Maximum cloud/estimate stamp difference | 1 ns |
| Maximum observed estimate age in the scored interval | 55 ms of simulation time |
| Estimator CPU | 37.86% of one CPU core; 351.2 CPU seconds during the mission window |
| Estimator RSS | 170.53 MiB peak, 168.57 MiB final |
| First/last mission-minute average RSS | 166.77 / 168.58 MiB |
| Sampled valid map points | 224 first, 5,143 peak, 632 final |
| Sampled allocated tree nodes | 5,472 peak, 639 final |
| Native map shifts / summed reported deleted-point counts | 12 / 15,639 |
| Sampled LiDAR buffer length after map update | 0 peak at the one-second sample instants; not a continuous backlog bound |
| Native/ROS steady cloud payload matches | 9,960 of 9,960 observed clouds |
| Logging | Three upstream debug files stayed empty; no PCD created |
| Planar position RMSE / maximum / final error | 1.776 / 3.568 / 0.738 m |
| Heading RMSE | 0.00965 rad (about 0.55 degrees) |

The first shift occurred at LiDAR stamp 81.273 s and native estimated X about
20.091 m, consistent with the audited 20 m initial margin. The first two shifts
deleted zero points because the removed strips held no acquired geometry yet;
the third and later shifts recorded real deletion. A bounded-looking RSS curve
on one route is not proof of a universal memory bound or Raspberry Pi 5
feasibility. The deletion-box vector grew from zero to 12 entries and never
cleared previous shifts. Reverse travel submitted historical boxes again,
including boxes overlapping the current cube. No correction was applied.

**Long-run orientation is wrong despite fresh output.** Native estimated Z
ranged from −0.180 to +12.611 m. Native pitch reached about **−10.674 degrees**.
The recorded Gazebo IMU quaternion stayed normalized and its pitch remained
within roughly 1e-7 degrees of zero. With the stock identity IMU/body mount and
one initial orientation alignment, the native orientation error reached
**10.684 degrees**, RMSE **6.250 degrees**. Nearest IMU/estimate acquisition
stamps differed by at most 5 ms. This simulation quaternion is diagnostic truth;
it is not fed to Point-LIO. Full body-Z truth was not retained by this recorder,
so the native Z excursion is reported as an estimate, not a measured vertical
position error. The orientation comparison independently confirms the problem.

The native Gazebo IMU observer saw no gaps over 10 ms. The ROS recorder missed
one sample, leaving a 20 ms interval at 207.94–207.96 s; the native sample was
present. Estimator and acquisition observers have different subscription and
shutdown intervals, so their aggregate live callback totals cannot be used
directly to infer estimator packet loss. An isolated replay below removes this
ambiguity for the early drift.

### Replay coverage checks and failures retained

The first accelerated pilot delivered every cloud but only 3,910 of 3,930 IMU
samples. A relative, non-bursting replay with slow initialization reduced this
to one missing initial cloud and two IMU samples. Waiting for an actual native
parameter-service round trip before playing the first acquisition sample
produced a clean pilot: **433/433 clouds and 3,930/3,930 IMU samples** received,
with complete post-initialization output coverage. This check confirms process
communication before replay; it is not production estimator readiness.

Three concurrent full-recording replays at requested 1.5x pacing attempted cube
sides 100/150/200 m in isolated ROS domains. Callback counters detected IMU
loss under their combined load. All three were deliberately interrupted and
are **invalid as identical-input tuning comparisons**. Their finalization also
exposed a diagnostic double-`rclpy.shutdown()` error after SIGINT; the runner
was corrected to `try_shutdown()`. Raw process logs remain, but those canceled
runs did not write completed measurement JSON. They are not passing sweeps.
No CPU ranking or map-size recommendation is inferred from them.

A slower **isolated 120-second prefix** of the long recording then received
**all 12,001 IMU messages and all 1,320 clouds**, confirmed by native callback
counters. It ran at requested 0.75x with slow initialization (effective 0.693
simulation seconds per wall second). All 1,314 output poses were finite and
normalized, stamps increased, every post-initialization scan had an output,
and fresh rate was about 11 Hz. During **32.119 m** of actual travel it still
had **0.339 m planar RMSE**, **0.618 m final planar error** and about
**2.977 degrees maximum orientation error**. Native pitch reached −2.974
degrees while the recorded simulator pitch stayed zero; estimated Z reached
0.956 m. The only map shift deleted **zero** points. Thus input loss and actual
map deletion are not necessary for this early drift. Clearing old deletion
boxes must not be represented as an established fix for it.

### Commands, artifacts and regressions

All commands below use the restored ARM64 Jazzy container, pinned Point-LIO,
PCL 1.14.0 and the existing D1 rover configuration. From the repository root,
source `/opt/ros/jazzy/setup.bash`; live C&C also sources
`Rover/install/local_setup.bash`. The test-only candidate is
`Rover/artifacts/localization/d2/instrumented/`, with its own Git checkout,
build/install outputs and saved source diff. Build it with source discovery
restricted to its `src` and C++17/bounds assertions, one compiler job, as in D1.
The production checkout was not instrumented.

| Command/check | Exit | Result |
| --- | ---: | --- |
| Initial diagnostic build / callback-count instrumentation rebuild | 0 each | Isolated ARM64 C++17 build with bounds assertions; upstream CMake/GCC notes retained. |
| `capture_short.py short-rich --domain 196 --landmarks` | 0 | Recorded the common short sensor/command/truth input. |
| Initial `replay_benchmark.py short-baseline ...` | 1 | Observer syntax error, no experiment; corrected retry exited 0. |
| `run_short.py` | 0 | Five serial comparisons above, all estimator processes exited 0. |
| `capture_course.py course-pilot --domain 203 --landmarks --duration 30` | 0 | Acquisition completed but motion positive control failed; retained as failed geometry/filter experiment. |
| `capture_course.py course-baseline-pilot --domain 204 --landmarks --duration 30 --params '{"cube_side_length":100.0,"filter_size_map":0.5,"filter_size_surf":0.5}'` | 0 | Revised course tracked 5.60 m truth travel with about 1 cm planar RMSE. |
| `capture_course.py long-course-100 --domain 206 --landmarks --duration 900 --params '{"cube_side_length":100.0,"filter_size_map":0.5,"filter_size_surf":0.5}'` | 0 | Full acquisition, motion, resource and eviction record; accuracy remains unresolved. Gazebo, controller spawner, C&C and estimator all exited 0; no temporary SDF worlds remained. |
| `replay_benchmark.py accelerated-pilot ... --speed 2` / `paced-pilot ... --speed 2` | 0 before count equality became a required assertion | Input-loss pilots, not acceptable comparisons. |
| `replay_benchmark.py ready-paced-pilot ... --speed 2` | 0 | Parameter round trip and full native callback coverage verified. |
| Full concurrent `long-replay-100/150/200` | 1 each after intentional SIGINT | Input loss detected; canceled, followed by double-shutdown diagnostic error. Logs retained; no completed comparison claimed. |
| `replay_benchmark.py isolated-prefix-100 --capture Rover/artifacts/localization/d2/long-course-100 --domain 213 --speed 0.75 --duration 120 --binary /workspaces/Payload26_27/Rover/artifacts/localization/d2/instrumented/install/point_lio/lib/point_lio/pointlio_mapping --params '{"cube_side_length":100.0}'` | 0 | Exact native input counts; pitch drift reproduced before point deletion. |
| `score_live.py`, `check_orientation.py`, `analyze_map.py`, `plot_long.py` on completed records | 0 | Acquisition-aligned metrics, native map counters and standalone figure generated. |
| Initial host execution of map-analysis script | 1 | Host has no NumPy; analysis rerun successfully inside the container. No host packages installed. |
| Container process-query approval review | rejected by timeout | The automatic review did not complete before its deadline. A bounded Docker health retry succeeded; this did not interrupt experiments or leave work blocked. |
| Sensor/calibration pytest suite | 0 | 46 passed; 11 opt-in lifecycle cases skipped here (all passed in D1). |
| `colcon test --base-paths src --return-code-on-test-failure` / `colcon test-result --verbose` | 0 each | 37 colcon-reported tests, 0 errors, 0 failures, 0 skipped. |

Diagnostic scripts above are under the ignored `Rover/artifacts/localization/d2/`
folder; each command uses its script in that folder. They still reuse the
previous A0/B1/B2 helper artifacts. The recorded raw SQLite input, per-run JSON,
odometry, process samples, estimator logs, source diff and fixture generators
are retained there. A fresh clone without artifacts cannot run these forensic
commands unchanged. Durable scenario/replay tooling remains a G deliverable.
The standalone result figure is `d2_long_results.png` / `.pdf`; it labels native
Z as an estimate because full vertical truth was not captured.

### Decision required and next proposed step

- Keep `publish_odometry_without_downsample=false`. No rate limiter or fabricated
  intermediate output is warranted by the measured approximately 11 Hz input
  and native output. The provisional 20–50 Hz downstream target was not met.
- Retain existing production YAML as a **validation baseline only**, pending
  diagnosis. None of the tested fine-voxel alternatives justified adoption on
  the short recording; final noise, filter, map and mission thresholds remain
  unapproved. The long 150/200 m replay comparisons remain incomplete, and a
  sustained sparse-terrain sweep is not claimed. D1 flat-world degeneracy still
  applies. Do not silently move these failed or missing checks into a PASS.
- Propose an independently reviewed map-list correction: replace
  `cub_needrm.shrink_to_fit()` with `cub_needrm.clear()` at the start of
  `lasermap_fov_segment()`. A **draft only** is saved as
  `Rover/artifacts/localization/d2/PROPOSED-clear-map-deletion-boxes.patch`.
  `git apply --check --whitespace=error` passed against the approved production
  patch stack; it has **not** been applied or runtime-tested. It addresses
  retained deletion metadata, not the demonstrated pre-deletion pitch error.
- Recommend a focused D2 follow-up on the fully delivered replay to inspect
  pitch/gravity/bias evolution and isolate geometry versus estimator-noise
  effects. Obtain approval before new algorithm patches or consequential
  noise/default changes. D3 readiness/fault isolation and E body odometry/TF
  remain at their later gates. Neither finite output nor a short successful
  landmark run establishes usable long-run body odometry.

**STOP — D2 PARTIAL; awaiting review of the measured tradeoffs and approval for
any vendor correction or consequential follow-up tuning.**

## 2026-12-03 — D2 follow-up, controlled replay and IMU dynamic response

**PARTIAL — investigation completed; localization remains unaccepted.** The
lead approved the proposed first three investigation steps with “go”: repeat
the same recording at controlled delivery speeds, trace prediction versus
LiDAR correction, and check the recorded IMU independently. These checks found
a missing translational acceleration response in native Gazebo IMU messages,
and located most accumulated false pitch in bias-corrected prediction. They do
not prove that the input discrepancy explains all estimator drift.

The checkout remains `localization` at `453ff77`. The existing container
`f3c1455b7984` was stopped and was restarted; no rebuild was needed. About
24 GiB remained free. All new executable diagnostics, isolated sources, logs
and figures are ignored under `Rover/artifacts/localization/d2-followup/`.
Production source, sensor configuration, estimator tuning, approved two-patch
stack and checked-in worlds are unchanged. The map-deletion cleanup draft was
neither applied nor tested in this follow-up.

### Controlled replay and initialization comparison

All accepted replays sent the same original 120-second prefix: **12,001 IMUs
and 1,320 clouds** with original payloads, acquisition stamps and order, using
the existing D2 configuration and 100 m cube. Runs were serial, each in its own
ROS domain. First-five-second pacing stayed at at most 0.5x; subsequent pacing
used relative acquisition intervals, with no catch-up bursts. Every run's sent
sequence SHA-256 was
`9da93e36d27beb844a9e8e25291d0730ec86965be5e9ce165150decd743babc7`.
Native final callback counts equaled sent counts, and all 1,314 output poses
were finite, normalized and strictly increasing, with complete scan coverage
after initialization and about 11 Hz output.

| Run | Requested pace | Actual sim/wall pace | Wall seconds | Maximum absolute pitch deg | Planar RMSE m |
| --- | ---: | ---: | ---: | ---: | ---: |
| Previous D2 binary, no new state trace | 0.75x | 0.6911 | 173.645 | 2.97411 | 0.339426 |
| State trace A | 0.75x | 0.6921 | 173.377 | 2.97411 | 0.339426 |
| State trace B, same-speed repeat | 0.75x | 0.6843 | 175.347 | 2.97411 | 0.339426 |
| State trace, slower delivery | 0.50x | 0.4810 | 249.488 | 2.97411 | 0.339426 |

All four runs had **exactly identical output acquisition stamps and pose
values**, including final planar error 0.617703 m and final pitch −2.954649°.
The fresh run without new tracing also exactly reproduced December 1's
`isolated-prefix-100` poses. Thus the accepted state tracing preserved these
observed estimates, and changing delivery pace did not improve accuracy in
this controlled comparison. This is evidence for this recording and these
conditions, not a general guarantee about scheduling or overload.

The previous 15-minute maximum near 10.7° and two-minute maximum near 3° have
different durations. On the **same** 2.273–119.909999999 s acquisition window,
both live and replay have 1,295 outputs: the live maximum absolute pitch was
**4.028984°**, versus **2.974110°** in replay. That difference remains material.
Their startup histories differ: the live estimator's first logged cloud was
1.819 s and its first estimate 2.273 s; replay starts with the recording's
0.002 s cloud and produces its first estimate at 0.546 s. Initialization's
specific contribution has not been isolated. The earlier live/replay gap must
not be attributed solely to playback speed.

### Where false pitch enters the estimate

An isolated clone applies the two reviewed patches and existing D2 map/input
counters, then logs state before prediction, before LiDAR update and after
that update. Logged fields include quaternion, position, velocity, gyro and
accelerometer biases, gravity, current IMU input and buffer/stamp diagnostics.
The LiDAR update still executes once, with the same return-value branch; no
estimation math, map decisions or tuning were changed. The exact diff and
column schema are saved beside the results.

Each accepted trace has 1,314 complete prediction/update groups and 1,314
successful LiDAR updates. Starting at zero pitch, cumulative changes were:

- **Prediction: −2.852011°**.
- **LiDAR corrections: −0.102638° net**, yielding final pitch −2.954649°.
- Estimated gyro Y bias reached **0.00228311 rad/s** (about 0.1308°/s), despite
  recorded raw gyro Y magnitude below 8.4e-9 rad/s in the settled window.
- Final estimated accelerometer X bias was **−0.406445 m/s²**. Estimated
  gravity also changed from its configured initial vector.

Both biases and gravity were unchanged across the observed prediction phases;
they changed during LiDAR updates. The inspected input propagation explicitly
uses `gyro - estimated_bias` in `get_f_input()`. The evidence therefore shows
LiDAR updates learning biases that influence later prediction; a small net
LiDAR pitch correction does not clear LiDAR/filter interactions as a cause.
The decomposition sums adjacent Euler-pitch changes for this nearly level
straight trajectory, not general additive 3D rotations.

All 1,314 published quaternions agree with the logged internal post-update
quaternion (rotation-composition difference below 7e-18 rad). This confirms
internal orientation drift rather than a discrepancy introduced when copying
orientation to the native output. No negative scan prediction intervals were
observed; this is not a complete per-IMU-step timestamp audit.

### Independent IMU checks and native-versus-ROS verification

Independent three-axis gyro integration over 2.28–119.91 s stayed level: its
maximum orientation difference from the recorded simulator quaternion was
**3.735e-7 degrees**. All 11,764 IMU samples in that window were 10 ms apart.
This excludes actual pitch rotation of several degrees in those recorded
gyro measurements; it does not establish accelerometer correctness.

The recorded rover starts from rest and reaches **0.299999984 m/s** between
10 and 20 s. Integrating world-frame, gravity-removed recorded IMU acceleration
over that event gives **−1.345e-9 m/s** on X, effectively zero. The actual speed
change and recorded acceleration response are inconsistent. Simulator
orientation is used only for independent frame conversion/evaluation, never
as an estimator input.

A fresh bounded landmark start/stop/turn capture then retained native Gazebo
IMU values as well as original bridged ROS messages, using unchanged sensor
settings and the existing C&C path:

- **1,874 native and 1,874 ROS samples**, all paired by acquisition stamp.
  Gyro, acceleration and quaternion values matched **exactly in every pair**.
- During the 7.511–9.011 s start event, truth speed changed from zero to
  **0.293239421 m/s**. Integrated native IMU acceleration indicated only
  **−1.599e-9 m/s** of X speed change. Native IMU intervals were at most 10 ms;
  truth intervals at most 19 ms.
- The native signal does have responses during other motion, including turns
  and initial vertical settling. The finding is specifically the missing
  translational response in the measured start event, not that every IMU
  measurement always equals gravity.
- The existing motion smoke checks passed: 0.911455 m estimated versus
  0.888445 m truth in the scored forward interval; turn 1.371222 rad estimated
  versus 1.373603 rad truth. Gazebo, spawner, C&C and estimator all exited 0;
  no temporary world files remained.

This places the observed missing dynamic response **upstream of the ROS
bridge**. The exact Gazebo physics/sensor cause, including sampling and
velocity/contact dynamics, is not established. It is not evidence of defective
physical IMU hardware. The earlier assessment that correct gyro and stationary
gravity readings cleared the simulated IMU path was too strong: those tests
did not verify acceleration against actual changing velocity.

For source context, the [Gazebo 8.15.0 IMU system](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/imu/Imu.cc)
reads the physics-produced local acceleration component. An
[upstream report](https://github.com/gazebosim/gz-sim/issues/2974) describes a
similar symptom. Neither source proves this rover's exact cause or justifies
switching physics engines without a controlled local check.

### Commands, failures, artifacts and regressions

Commands use the existing Jazzy container from `/workspaces/Payload26_27` with
`/opt/ros/jazzy/setup.bash` sourced; live C&C also sources
`Rover/install/local_setup.bash`. Diagnostic scripts below are in ignored
`Rover/artifacts/localization/d2-followup/`; its README retains full invocation
and build context. Reproduction still depends on prior ignored capture/helper
artifacts, so this is not clean-clone G tooling.

| Command/check | Exit | Observed result |
| --- | ---: | --- |
| `instrument_pitch.py` and initial isolated build | 0 / 2 | Clone/patch setup succeeded; trace printing failed to compile because MTK state submanifolds have different C++ types. No experiment ran with that failed build. |
| Generic-lambda corrected build | 0 | Single-job C++17 build with bounds assertions, 33.2 s. |
| Initial `run_traces.py`, `trace-075-loss` | 1 | All clouds, but 12,000 of 12,001 IMUs; rejected despite full output coverage. Estimator exited 0. Raw logs retained. |
| Separate trace-file rebuild | 0 | Buffered state output separated from console warnings; 28.3 s. |
| Fresh `baseline-075` and serial `run_traces.py` retry | 0 each | All four accepted replays had exact callback counts and identical poses. The serial runner then completed native capture and both analyses with exit 0. |
| `check_imu.py`, `analyze_native_imu.py`, `analyze_traces.py` | 0 each | Independent integration, native/ROS pairing, common-stamp comparison, state decomposition and figure. |
| Sensor/calibration pytest suite | 0 | **46 passed**, 11 opt-in Gazebo lifecycle cases skipped. Lifecycle suite and full colcon C&C suite were not rerun in this diagnostic-only follow-up; prior results remain historical. |
| Production patch helper / Python syntax / whitespace checks | 0 | Exactly the two approved patches retained; no new vendor fix or tuning adopted. |

Key results: `trace-summary.json`, `imu-independent.json`,
`native-dynamics/native-analysis.json`, `live-vs-replay-common-window.json`,
`baseline-repeat-check.json`, per-run inputs/outputs/logs and the inspected
standalone `pitch-investigation.png` / `.pdf` figure. Production config and
patch fingerprints are recorded in `baseline-file-sha256.json`.

### Next decision

Prioritize a focused Gazebo acceleration-path investigation: compare native
sensor acceleration and physics velocity/acceleration through start/stop
events, verify sampling and contact/velocity-control behavior, and identify a
minimal reproducible cause before proposing a sensor, physics or dependency
correction. Recheck LIO with independently validated dynamic IMU input before
adopting new noise values or blaming the Point-LIO algorithm. Scene geometry,
filter settings and initialization remain possible contributors; this run
does not isolate them or prove the acceleration issue explains all drift.

Keep D2 PARTIAL and hold D3. Review any proposed production correction at its
existing approval/ownership gate. The deletion-box patch remains a separate,
unapproved issue.

**STOP — first three investigation steps complete; awaiting review of the
dynamic IMU finding and approval for the next focused follow-up.**

## 2026-12-03 — D2 stationary LiDAR/IMU control requested by the lead

**Stationary recording completed; D2 remains PARTIAL.** The lead requested a
completely stationary rover recording to distinguish measured sensor motion
from false estimator tilt. Ran the existing long-course landmark fixture with
unchanged sensors, 100 m diagnostic cube, 0.5 m scan/map voxels and the normal
two-patch production estimator. No C&C input process or drive publisher was
started. Both `/rover/cmd_vel` and `/diff_drive_controller/cmd_vel` were observed
and had **zero messages**. Controllers were activated as in the moving tests.

The existing sensor/TF/controller/valid-estimate readiness checks ran first,
followed by the existing three-second stationary observation before selecting
the measurement window. The raw recording includes startup and physical
settling; the scored stationary window is **5.746–125.746 s**, exactly **120
simulation seconds**, taking **130.149 wall seconds**. Unlike the earlier long
capture, this probe retained independent simulator **full XYZ and quaternion**
truth. Stationarity is verified by that truth, not inferred from no commands.

| Measurement in the stationary window | Observed result |
| --- | ---: |
| Independent simulator poses | 7,487; position and orientation exactly unchanged across these samples |
| Raw ROS IMU | 12,000 samples, 100 Hz, maximum interval 10 ms |
| Native/ROS IMU comparison | All 12,000 pairs matched acquisition stamps and every gyro/acceleration/quaternion value exactly |
| Peak absolute raw gyro X / Y / Z | 2.395e-11 / 1.720e-11 / 1.683e-17 rad/s, effectively zero |
| Mean raw acceleration XYZ | Approximately `(0, 0, +9.800000000008)` m/s² |
| Simulator pitch / reported IMU pitch | Approximately 3e-8 degrees, effectively level |
| Raw LiDAR | 1,320 clouds, approximately 11 Hz, maximum interval 91 ms |
| LiDAR stability | All 1,320 payloads byte-identical; 1,306 finite XYZ points per cloud; identical validity masks |
| Point-LIO output recorded in window | 1,319 finite normalized poses, increasing stamps, approximately 11 Hz, maximum interval 91.000001 ms |
| Point-LIO pitch range | −0.000470288 to −0.000467596 degrees |
| Point-LIO orientation change relative to the initial aligned pose | Maximum 2.884e-6 degrees |
| Point-LIO position change from its first pose in the window | Maximum 6.836e-6 m, about 0.00684 mm |

The final cloud at 125.728 s had no corresponding estimate recorded before
teardown; the final recorded estimate was stamped 125.637 s. All 1,319 observed
estimates matched a captured cloud within 1 ns. This probe did not drain that
last pending output and does **not** claim complete end-boundary output
coverage or native estimator IMU callback counts. Sensor observer/native
pairing and regular output stamps are separate evidence.

**The large moving-run tilt did not reproduce while stationary.** Small static
orientation offset and micrometer-scale position change remain, as quantified
above. This control does not test accelerometer response during a speed change
and does not prove the previously observed missing dynamic acceleration is the
sole cause of moving-run drift. It also does not clear geometry, bias learning,
initialization or filter settings as contributing factors.

Clarification for interpreting the earlier results: raw gyro measures angular
rate; a stationary tilted sensor can still indicate its inclination through
the direction of gravity in the accelerometer. In this rover test, both raw
gyro and gravity direction are consistent with a level, motionless body.
Point-LIO's orientation is a separate estimate. In its input propagation the
angular rate is `measured gyro - estimated gyro bias`, so a falsely learned
bias can cause predicted rotation even when measured gyro is near zero.
Neither zero gyro alone nor missing translational acceleration means the IMU
itself reported the false several-degree tilt.

Commands ran in container `f3c1455b7984` with ROS Jazzy and the normal rover
install sourced. From the repository root:

```bash
python3 Rover/artifacts/localization/d2-stationary/capture_stationary.py \
  stationary-120 --domain 219 --landmarks --duration 120
python3 Rover/artifacts/localization/d2-stationary/analyze_stationary.py \
  Rover/artifacts/localization/d2-stationary/stationary-120
```

Capture exited **0**. Initial analysis exited **1** only while serializing a
NumPy integer to JSON; converting the count to a Python int fixed reporting,
and analysis of the same unchanged recording exited **0**. Estimator, controller
spawner and Gazebo all exited **0**; no temporary SDF world remained. Python
syntax and repository whitespace checks passed. No new production code or
configuration was changed, and the two-patch helper still verified the approved
stack. Full regression suites were not repeated for this observational probe;
the 46 sensor tests passed earlier in this same day's follow-up.

Ignored evidence is under `Rover/artifacts/localization/d2-stationary/`:
`stationary-120/capture.sqlite` (about 90 MiB, original serialized ROS sensor
messages including startup), native IMU values, full truth, clock, odometry,
`stationary-summary.json`, command/config metadata and raw process logs.
`capture-stationary.diff` records changes from the preceding native-motion
probe. The inspected standalone `stationary-results.png` / `.pdf` illustrates
raw gyro, estimated/true pitch and position change. Reproduction requires the
existing ignored D2 helpers; this remains forensic tooling, not G deliverables.

**STOP — requested stationary test complete. Next remains the focused dynamic
acceleration/physics investigation; no production correction or tuning adopted.**

## 2026-12-03 — D2 gradual ramps, confirmed IMU sampling aliasing

**Sampling fault identified; D2 remains PARTIAL.** The lead approved continuing
troubleshooting, including a gradual start/stop experiment and tracing native
physics/sensor data. The lead also requested a fresh-chat handoff before context
is exhausted. The continuation is
[`localization_acceleration_handoff.md`](localization_acceleration_handoff.md).

### Confirmed cause of missing acceleration

The test uses the existing scripted C&C source and gateway, long-course
landmark fixture, normal two-patch estimator, 100 m cube and 0.5 m voxels.
Velocity requests rise by 0.01 m/s every 0.1 wall seconds to +0.30 m/s, hold,
return gradually to zero, then repeat at −0.30 m/s. Actual acquisition stamps
and simulator motion determine every integration window. The existing script
source uses steady wall time; requested durations are not assumed to equal
simulation time. Production configuration is untouched.

At the normal 100 Hz IMU rate, both the initial ramp and instrumented repeat
reproduced effectively zero acceleration response during all four events.
Actual speed changed by approximately ±0.30 m/s each time. The slow request
sequence did not smooth the underlying millisecond contact/control response.

A passive, test-only Gazebo C++ system then observed the actual IMU entity's
`LinearAcceleration` component every **1 ms physics step**. It does not change
commands, forces, motion or IMU values. Link velocity/acceleration observation
checks were enabled for diagnosis. The system is attached only to the
launch-owned temporary world; source/build files remain ignored.

Across the moving interval, the observer recorded **360 nonzero acceleration
pulse samples** (diagnostic magnitude threshold 1e-4 m/s²). All occurred at
**1, 2 or 3 ms modulo the 10 ms control period**, with 120 samples in each of
those phases. The 100 Hz IMU sampled at phase zero and saw **none** of them.
At all 2,040 matched published sample instants in that interval, the native
IMU agreed with the actual instantaneous sensor component to numerical
precision. Thus the missing response is a **sampling/aliasing problem** in
this simulator/control setup: acceleration exists between published samples.
It is not evidence that the underlying physics never accelerated the rover,
or that the ROS bridge erased those values.

Integrating the complete physics-step IMU component matched all four measured
speed changes. A temporary **1,000 Hz** IMU test then sampled every physics
step and recovered all **360** pulses:

| Event | Actual X speed change m/s | 100 Hz native IMU integral m/s | 1,000 Hz native IMU integral m/s |
| --- | ---: | ---: | ---: |
| Forward start | +0.299999984 | −2.05e-9 | +0.299999984 |
| Forward stop | −0.299999984 | +1.81e-9 | −0.299999984 |
| Reverse start | −0.299999984 | +2.05e-9 | −0.299999984 |
| Reverse stop | +0.299999984 | −1.93e-9 | +0.299999984 |

The two rate tests are separate live trajectories; the agreement is between
each run's own measured motion and native sensor integral. This is not an
identical-input estimator tuning comparison. Native sample intervals were at
most 10 ms / 1 ms respectively. The 1,000 Hz run overrides only the temporary
sensor YAML rate and corresponding `mapping.imu_time_inte=0.001`; sensor noise,
estimator noise, LiDAR, physics and drivetrain configuration remain unchanged.
Neither 1,000 Hz nor a new filtering policy is an adopted production default.

The Gazebo backend actually loaded during the instrumented test was recorded
from process library mappings: **gz-physics DART plugin 7.9.0 / DART 6.13.2**;
the observer built against **Gazebo Sim 8.15.0**. Earlier speculative concern
that DART might not report contact acceleration is not established: the actual
IMU sensor component contains the correct impulses. Some separately requested
`base_link` ECM velocity/acceleration components retain stale last values when
pose stops changing; do not use their full-window integrals as truth. The
sensor component and actual pose are scored independently.

The observed behavior is consistent with the upstream discussion of
[IMU downsampling/aliasing](https://github.com/gazebosim/gz-sensors/issues/490).
That report is corroborating context, not a tested production patch. Filtering
only an already-published all-zero 100 Hz acceleration signal cannot recover
the missed pulses; any anti-aliasing correction must act before those samples
are discarded, or the acquisition rate must retain the physics-step signal.

### Why estimator accuracy is still unresolved

The live 1,000 Hz experiment recorded **35,530 native IMUs**, but only **34,815
ROS observer IMUs**, with a maximum observed gap of **189 ms**. All shared
timestamps had exactly matching measurement values. Live Point-LIO still
emitted tilt, but neither these observer counts nor finite output establishes
which messages the estimator received. **Do not conclude that corrected IMU
sampling fails to fix tilt from this live result.** A clean ingestion test is
still required; the earlier progress update describing remaining tilt was an
observation, not a valid causal conclusion.

To prepare a complete-input experiment, the probe serialized the actual saved
native measurements to ROS Imu. Every header, measurement and covariance field
was checked against all **34,815** corresponding captured ROS messages; all
matched. Original ROS payload bytes were retained where available. Only missing
observer messages were filled from recorded native values, with original
acquisition stamps. No interpolation, averaging, fabricated motion, truth
input or restamping was used. The diagnostic capture clips spawn/settling and
covers **5.000–35.511 s**, containing **30,512 IMUs and 335 original ROS clouds**.
This reconstruction is not a production converter or proof of healthy live
delivery. Its complete provenance is saved with the capture.

An isolated replay at requested 0.25x used the existing traced estimator and
strict native callback counters. It sent all **30,512 / 335**, but received
only **30,505 / 335**. The runner correctly exited **1** and marked the result
`FAIL: sensor callback counts differ from replay input`; estimator teardown
exited **0**. **Exclude its pose metrics from corrected-input accuracy claims.**
The next replay should add a test-only receipt acknowledgement/barrier so the
publisher waits for each accepted callback before sending the next message.
Keep stamps/order unchanged, fail on a missing acknowledgement, and never
resend or weaken the count assertion to force a pass. This test-only diagnostic
work is within the lead's existing continuation authorization.

### Artifacts, commands, failures and next gate

All new executable work is ignored under
`Rover/artifacts/localization/d2-acceleration/`. Important files are
`capture_ramp.py`, `analyze_ramp.py`, `observer/observer.cpp`, the temporary-world
shim under `observer-bin/`, `loaded-physics-libraries.json`, per-run original
sensor captures/full pose/clock/commands/logs and `ramp-summary.json`.
`ramp-physics-bound/sampling-closeup.png` / `.pdf` and the corresponding
1,000 Hz figures were generated and the 100 Hz closeup visually checked.

Inside `f3c1455b7984`, source ROS Jazzy and `Rover/install/local_setup.bash`:

```bash
python3 Rover/artifacts/localization/d2-acceleration/capture_ramp.py \
  ramp-native --domain 220 --landmarks
python3 Rover/artifacts/localization/d2-acceleration/capture_ramp.py \
  ramp-physics-bound --domain 222 --landmarks --observe
python3 Rover/artifacts/localization/d2-acceleration/capture_ramp.py \
  ramp-1000 --domain 223 --landmarks --observe --imu-rate 1000
python3 Rover/artifacts/localization/d2-acceleration/analyze_ramp.py \
  Rover/artifacts/localization/d2-acceleration/ramp-physics-bound
```

These commands need new run names to avoid overwriting evidence. Observer
build and exact failed-replay reproduction are in the continuation handoff.

- Three useful live captures and analyses exited **0**. All live managed
  Gazebo/spawner/C&C/estimator processes exited **0**, with no remaining
  temporary worlds. Those capture PASS labels refer to acquisition/smoke
  checks, not localization acceptance.
- Initial observer build exited **2** due to Gazebo component header names;
  corrected build exited **0**. The first attached-observer capture,
  `ramp-physics`, exited 0 but recorded no physics rows because a default-valued
  IMU component query did not match the configured SDF sensor. It is invalid
  for physics diagnosis. Enumeration by component type fixed the passive
  observer; `ramp-physics-bound` is the usable trace. Logs are retained.
- Initial native-to-ROS byte comparison exited **1** on arbitrary CDR alignment
  padding at bytes 25–27; decoded messages were equal. The corrected check
  verifies every decoded field and preserves original captured byte buffers;
  preparation exited **0**. This was a diagnostic serialization issue, not
  changed sensor values.
- A Docker health-check approval review timed out; a bounded retry succeeded.
  The container was found stopped after an interruption and restarted, not
  rebuilt. No work remains blocked by that review.
- Production source/configuration and the two approved patches are unchanged.
  No map-deletion cleanup patch, estimator math correction, permanent sensor
  rate change, tuning, commit or push was made.

**Next:** complete the acknowledged, loss-free native-data replay, then assess
whether correct acceleration removes the false bias/tilt. Review a production
solution to simulation aliasing separately: retaining a 1,000 Hz stream has
resource implications; pre-publication anti-aliasing or motor-model changes
would need explicit design/ownership review. Hold D3 and all later gates.

Final handoff checks: sensor/calibration suite **46 passed, 11 opt-in lifecycle
cases skipped** again; full colcon/lifecycle suites were not repeated for this
diagnostic-only change. Python syntax, whitespace, sampling/integral assertions
and the failed replay's exact count exclusion passed. Production config/patch
SHA-256 fingerprints were unchanged; patch helper verified only the two approved
patches. Process inspection found no remaining simulation/estimator/C&C test
processes. All useful live captures reported no temporary worlds remaining.

**STOP — requested fresh-chat handoff prepared; sampling fault confirmed,
corrected-input estimator verification remains incomplete.**

## 2026-12-03 — D2 complete native-input replay delivery checkpoint

**Delivery verification PASS; D2 remains PARTIAL.** The lead requested continued
troubleshooting using `localization_acceleration_handoff.md`, first establishing
complete estimator input delivery for the recorded native-data replay while
preserving approvals and review gates. Existing authorization covers this
test-only receipt barrier, isolated instrumentation and controlled replay.
No production correction, permanent default, noise change, architectural
decision, commit, push or PR was made. D3 and all later components remain held.

### Implementation and delivery evidence

Only the ignored isolated traced source and replay harness were changed:
`d2-followup/trace/src/point_lio/src/laserMapping.cpp` optionally writes a receipt
after accepted IMU/cloud buffer insertion; `d2-followup/replay_benchmark.py`
supports `--receipt-barrier`. A per-run regular file selected by
`D2_RECEIPT_PATH` reports sequence, kind, original integer acquisition timestamp,
cloud callback count and IMU callback count. Replay permits one input in flight
and waits up to **10 monotonic wall seconds** for the matching complete line.
It retains original acquisition spacing after receipt, with no catch-up bursts,
resend, synthesis, interpolation, restamping or count relaxation. Sensor QoS,
estimator math, state assignments and map decisions are unchanged.

Receipts establish **accepted callback insertion**, not that each individual
sample was integrated correctly. Final native callback counters, input sequence
hash and output assertions remain separate requirements. This controlled,
per-input-flushed replay is not a live delivery or throughput benchmark.

All new paths below are under ignored `Rover/artifacts/localization/`:

| Run / check | Exit | Observed result |
| --- | ---: | --- |
| Isolated one-job C++17/assertions build | 0 | One package, 29.6 s; existing upstream/compiler warnings retained in `d2-acceleration/receipt-tooling/build.log`. |
| `replay-native-1000-ack-prefix`, domain 225 | 0 | Three recorded seconds: 3,001 IMUs / 33 clouds, all 3,034 receipts, 30 valid poses, complete post-initialization coverage; 18.591 wall s, estimator exit 0. |
| `replay-native-1000-ack-full`, domain 226 | 1 | Diagnostic reader rejected a partial receipt row at sequence 17,925. A teardown assertion then prevented standard JSON output. Raw logs/trace/receipts and `failure-summary.json` retained; no accuracy result accepted. |
| Deterministic split-row/empty-EOF check of actual receipt reader | 0 | Corrected reader retains fragments until newline within the same deadline; `receipt-tooling/partial-read-check.json`. |
| `replay-native-1000-ack-prefix-v2`, domain 227 | 0 | Same strict 3,001 / 33 counts, 30 poses, 18.295 wall s; estimator exit 0. |
| **`replay-native-1000-ack-full-v2`, domain 228** | **0** | **30,512 IMUs / 335 clouds**, every one of **30,847** receipts checked; estimator exit **0**. **186.272 wall s** for **30.511 recorded s**, effective 0.163798 simulation seconds per wall second. |
| `replay-ack-timeout-control`, domain 229, old diagnostic binary without receipt support | 1 expected | One-second deadline rejects missing receipt after exactly one sent/received IMU, zero clouds, no resend or advance; estimator exit 0. Control assertion/wrapper exits 0. |
| `analyze_ack_replay.py` | 0 | Independently rechecks every full-run receipt and input hash before native/full-truth orientation and state-trace scoring; standalone figure generated and visually inspected. |

The full-run reader failure was a **diagnostic file-reading defect**, not a
demonstrated missing sensor input. The reader saw
`17925 imu 22729000000 195 17` before the line's remaining bytes/newline were
flushed at a stdio buffer boundary. The retained complete file ends with
`17925 imu 22729000000 195 17730`; final native counters are 195 clouds / 17,730
IMUs. The corrected reader accumulates partial lines and preserves failure JSON
instead of asserting during teardown. Native exit status for that failed run
was not persisted; do not infer it from the final counters. Its later passing
retry used a new directory/domain; no old result was overwritten.

Accepted input covers **5.000–35.511 s**, retaining all **360** recorded native
acceleration pulse samples and all **335 original ROS clouds** in the prepared
capture. It is exactly the same input sequence as the rejected seven-missing-IMU
unacknowledged run, SHA-256
`ef27f69b472ab5c1ef4246e78fc64b830579f255a08d93b2ecee64d1ca092ec0`.
No new native-to-ROS reconstruction or measurement alteration was needed.

### Output and residual tilt with complete callback delivery

All **332** output poses are finite with normalized quaternions and strictly
increasing stamps, covering **5.272999999–35.454999999 s**. Each matches an
original cloud within 1 ns. The first three clouds precede initialization output;
**all remaining 332 clouds, including the final pending cloud, have output**.
Maximum output gap is 180.999999 ms, preserving the recorded cloud stream's
coverage rather than assuming a perfectly periodic acquisition. The first 30
poses exactly match the corrected short prefix in all position/quaternion
values. Fresh output is about 10.967 Hz; none is fabricated between scans.

| Measurement | Observed result |
| --- | ---: |
| Native/simulator pitch at output stamps | Approximately 1e-8 to 5e-8 degrees, effectively level |
| Estimated minimum pitch | **−0.445804895° at 21.910 s** |
| Estimated final pitch | **+0.000125881°** |
| Full-orientation error after one initial rotation alignment, max / final | 0.445416° / 0.000617836° |
| 3D position RMSE / max / final after one initial full pose alignment | 0.031691 / 0.070527 / 0.009803 m |
| Planar position RMSE / max / final with the existing initial yaw/XY alignment | 0.007044 / 0.016197 / 0.009663 m |
| Actual planar travel in scored output interval | 3.498283 m |
| Saved simulator truth maximum interval | 19 ms; no truth extrapolation needed for scored outputs |

The pre-motion segment contains **86** poses before the first significant
recorded acceleration at **13.151 s**. Simulator full position and orientation
are exactly unchanged there. Estimated pitch ranges from −0.000484131° to
−0.000389293°, changing −7.9422e-5° from first to last. This stationary portion
is stable compared with the later transient; it is distinct from the earlier
120-second stationary control.

The correct recorded acceleration and complete callback delivery **do not
eliminate every false pitch excursion in this short experiment**. This does
not establish a remaining Point-LIO algorithm defect: individual propagation
timing/consumption, initialization, matching geometry and filter settings are
not isolated. It also does not show that the original 15-minute moving-run
drift is fixed or that the earlier 100 Hz and this 1,000 Hz trajectories form
an identical-input comparison. No mission accuracy threshold has been approved.

### Existing state trace inspected before selecting another test

All **332** output clouds have complete before-prediction, before-LiDAR and
after-LiDAR state groups; all **332** LiDAR updates report success. Internal
after-update and published quaternions agree to about **1.7e-21 rad**. There
are **zero negative scan prediction intervals** and **zero map shifts/evictions**
in this replay. This does not rule out errors inside individual IMU prediction
intervals, which these scan-level trace groups do not enumerate.

At peak false pitch, cumulative adjacent Euler-pitch changes are
**−0.104736° from prediction** and **−0.341069° from LiDAR corrections**. Gyro Y
bias is **+0.000674376 rad/s**. That scan goes from −0.445696° before prediction
to −0.449244° before LiDAR and −0.445805° after LiDAR, with 228 effective
features among 234 scan points. The maximum learned absolute gyro Y bias is
**0.000696713 rad/s**; raw gyro Y across the input window stays below
**1.17e-7 rad/s**. Bias state does not change during traced prediction, consistent
with the native `raw gyro - learned bias` propagation behavior. LiDAR updates
also recover much of the accumulated tilt later: over the full trace, summed
prediction/LiDAR pitch changes are **−0.139464° / +0.139590°**. These are
near-level straight-course Euler-pitch diagnostics, not a general additive
rotation decomposition or proof of the remaining cause.

### Reproduction, regressions and next gate

Container **`f3c1455b7984`** was already running; no restart/rebuild of the
container was needed. Branch/HEAD remain `localization` / `453ff77134bd516f9b81e4fc46dfde0a68fddfcb`.
Inside that container, from `/workspaces/Payload26_27`, source ROS Jazzy and the
existing rover install. Build only the isolated overlay as documented in
`d2-acceleration/receipt-tooling/README.md`. Accepted full command:

```bash
python3 Rover/artifacts/localization/d2-followup/replay_benchmark.py \
  ../d2-acceleration/replay-native-1000-ack-full-v2 \
  --capture Rover/artifacts/localization/d2-acceleration/native-complete-1000 \
  --domain 228 --speed 0.25 --receipt-barrier \
  --binary /workspaces/Payload26_27/Rover/artifacts/localization/d2-followup/trace/install/point_lio/lib/point_lio/pointlio_mapping \
  --params '{"cube_side_length":100.0,"mapping.imu_time_inte":0.001}'
python3 Rover/artifacts/localization/d2-acceleration/analyze_ack_replay.py \
  Rover/artifacts/localization/d2-acceleration/replay-native-1000-ack-full-v2
```

Choose new run names/domains for retries. Important accepted artifacts are
`input-receipts.txt`, `measurements.json`, `odometry.json`, `state-trace.txt`,
`accuracy-summary.json` and the visually inspected `accuracy-results.png` /
`.pdf`. `receipt-tooling/` retains before files, exact source/harness diffs,
fingerprints, build/regression logs and controls. These diagnostics still depend
on ignored earlier captures/helpers and are not clean-clone G tooling.

The existing sensor/calibration suite passed **46 tests**, with **11 opt-in
Gazebo lifecycle cases skipped**. Python syntax and whitespace checks passed.
The production patch helper verified exactly the two approved patches; shared
and simulation YAML/patch SHA-256 fingerprints remain unchanged. Normal colcon
and full live lifecycle suites were not repeated for diagnostic-only work;
their previous results remain historical. No production sensor rate, filter
covariance, geometry, map logic, launch or TF ownership changed. The proposed
map-deletion patch remains unapplied/untested. All passing replays and the
expected-timeout control shut down their estimator with exit 0.
Final process inspection found no remaining localization replay, estimator,
simulation or C&C test processes. No temporary world was created by this replay.

**Decision required:** review this completed delivery/short accuracy checkpoint
before selecting another test. Recommend a focused test-only audit of actual
per-IMU propagation timing/consumption and LiDAR residuals around **19–22 s**
before geometry/noise changes. No dependent experiment was selected or started.
Production remedies for the confirmed 100 Hz aliasing retain their separate
design/ownership review gate. **D2 remains PARTIAL; hold D3 and all later work.**

**STOP — complete recorded estimator input delivery established; residual
transient documented and traced; awaiting checkpoint review.**

## 2026-12-03 — D2 requested two-minute accumulated-error comparison

**Requested comparison complete; both delivery gates PASS; D2 remains PARTIAL.**
The lead asked whether the residual pitch is noise, whether filtering is useful,
whether approximately 0.45° is minor, and requested accumulated errors from a
shorter run. The lead explicitly selected **120 seconds**. Continued test-only
recording/replay approval covers this paired experiment. No added smoothing,
noise/tuning change, production sampling remedy, vendor correction or later
component was implemented. No commit, push or PR was made.

### Noise/filter interpretation and test design

Both configured simulated IMU noise standard deviations and LiDAR injected
range noise remain **zero**, including the temporary capture IMU YAML. This
rules out deliberately injected Gaussian sensor noise as the explanation;
finite precision, discretization, model/timing mismatch and scan matching
remain possible sources of deterministic estimation error. The existing
Point-LIO IMU-input path already uses its error-state Kalman filter; nonzero
filter covariance settings describe estimator uncertainty and do not inject
sensor noise. The existing trace shows LiDAR corrections changing tilt/bias,
followed by prediction using raw gyro minus learned bias. The exact reason for
those residuals/corrections remains unresolved. Extra smoothing of published
pitch would not correct the internal bias/map/state. Pre-publication filtering
before 100 Hz downsampling is a separate possible anti-aliasing remedy, not a
tested or adopted correction here.

One native **1,000 Hz** recording used the existing headless landmark fixture,
model-derived extrinsics, C&C gateway, temporary 100 m map cube, 0.5 m voxels
and repeated gradual ±0.3 m/s ramps. The helper is the ignored
`d2-acceleration/capture_accumulation.py`, copied from `capture_ramp.py` with
only repeated steps, a bounded simulation-duration stop and metadata/CLI
changes; `capture-accumulation.diff` retains the exact difference. Commands
remain wall-time scripted; actual acquisition stamps and simulator truth
determine measurement duration and motion. Capture stopped during a zero-command
phase after **120.338 simulation seconds / 122.167 wall seconds** of observation.
Its production estimator output is acquisition/smoke evidence only, not the
accepted accuracy comparison.

The replay window is exactly **5.000–125.000 s**, after physical settling.
`prepare_accumulation_pair.py` checks every decoded header/measurement/covariance
field against **126,164** observed ROS IMUs, preserving original ROS bytes where
present and filling observer gaps only with actual recorded native values.
The live ROS observer's maximum gap was **88 ms**; native acquisition was
complete at **1 ms**. No interpolation, averaging, invented motion or restamping.

The two paired captures contain the **same 1,320 original ROS clouds**, same
truth/trajectory and initial acquisition epoch. Full rate retains **120,001**
native IMUs; the **100 Hz phase control** selects **12,001 actual recorded
samples** at `stamp_ns % 10,000,000 == 0`, matching the publication phase
established in the physics investigation. This is a recorded sample-selection
control, not a second independently generated live sensor run. Full-rate data
contains **1,935 significant X acceleration pulse samples**; the phase-zero
control contains **zero**. The threshold is 1e-4 m/s² and is diagnostic only.

Both replays run serially through the existing receipt barrier and the same
isolated traced binary, at requested speed 1x with the existing ≤0.5x startup
pacing. `query_accumulation_params.py` read back all **41 actual parameters**
in each running estimator. The **only parameter difference** is the matching
`mapping.imu_time_inte`: **0.001 / 0.01 s**. All filter covariances, geometry,
extrinsics, map, input mode and output settings agree. This does not measure
live compute capacity: one-input receipt pacing deliberately slows delivery.

### Execution and complete delivery

All experiment paths below are relative to ignored
`Rover/artifacts/localization/d2-acceleration/`.

| Command/run | Exit | Actual result |
| --- | ---: | --- |
| `capture_accumulation.py accumulation-120-native --domain 230 --landmarks --duration 120 --imu-rate 1000` | 0 | Native/ROS recording, full truth and commands retained; C&C, estimator, spawner and Gazebo all exit 0; no temporary worlds remain. |
| `prepare_accumulation_pair.py accumulation-120-native accumulation-120-pair --duration 120` | 0 | Complete native window, all 126,164 shared ROS messages field-identical, paired 120,001/12,001 IMUs and identical 1,320 clouds. |
| `accumulation-120-replay-1000`, domain 231 | 0 | **120,001 IMUs / 1,320 clouds**, **121,321 exact receipts**, zero resend, **1,317 valid increasing normalized poses**, complete post-initialization cloud coverage; **336.360 wall s**, estimator exit 0. |
| `accumulation-120-replay-100`, domain 232 | 0 | **12,001 IMUs / 1,320 clouds**, **13,321 exact receipts**, zero resend, **1,314 valid increasing normalized poses**, complete post-initialization cloud coverage; **156.799 wall s**, estimator exit 0. |
| `query_accumulation_params.py`, once in each domain | 0 / 0 | 41 effective values match intended settings in both runs; only IMU interval differs. |
| `analyze_accumulation_pair.py` | 0 | Every original input receipt and sequence hash independently checked; identical-cloud hash verified; common-window full-truth scoring, JSON/CSV/NPZ and standalone PNG/PDF generated. |
| Independent standard-library CSV aggregation | 0 | Both position RMSE/max/final values agree with the JSON summary to 1e-12 m. |
| Existing sensor/calibration pytest suite | 0 | **46 passed, 11 opt-in lifecycle tests skipped**, 0.49 s. |

The identical original cloud sequence SHA-256 is
`3e73585cfbab4b4a8d58df9a28b7e20a803cf1561a8acb7b73a44d961319f14a`.
The full-rate estimator initializes output after three clouds; the 100 Hz
control after six. Scoring uses only the **1,314 common cloud stamps** within
1 ns of the original stamps: **5.546–124.910 s**, **119.364 s** of valid common
output. All post-initialization clouds have output in each run, including the
final cloud. No map shifts/evictions occurred. No failed replay or weakened
assertion was needed in this experiment.

### Accumulated errors on the same course

Each estimate receives one initial full rotation/translation alignment at the
same first common cloud; no later realignment or full-trajectory fit. Native
IMU and simulator pitch stay below about **5.5e-8°**. Actual travel in the
scored window is **19.371523 m** through repeated forward/reverse motions.
Full simulator truth has at most **19 ms** sample gaps; all scored truth is
interpolated within the recorded interval, with no extrapolation. The end of
the fixed replay window is not claimed to be a stationary closed-path endpoint.

| Common-window metric | 100 Hz phase control | Complete 1,000 Hz |
| --- | ---: | ---: |
| 3D position RMSE | **0.056143 m** | **0.064057 m** |
| 3D position max | **0.118299 m** | **0.145170 m** |
| 3D position final | **0.079605 m** | **0.107580 m** |
| Planar position RMSE | 0.015680 m | 0.053640 m |
| Maximum absolute height error | 0.113634 m | 0.074720 m |
| Final signed height error | −0.074667 m | −0.056128 m |
| Maximum absolute initially aligned pitch error | **0.554556°** | **0.474138°** |
| Final initially aligned pitch error | −0.440401° | −0.315828° |
| Maximum absolute raw native estimated pitch | 0.554946° | 0.474606° |
| 10-second relative position RMSE | 0.083338 m | 0.098163 m |
| 10-second relative orientation RMSE | 0.401710° | 0.279250° |

Both relative-pose metrics use the same **1,204 pairs** and actual matching
truth intervals; these clouds yield 10-second intervals to floating-point
precision. RMSE in the table is sample-weighted on identical cloud stamps;
time-weighted 3D RMSE is also retained in JSON. Different numbers in the
replay runner's planar-only metrics are a distinct XY/yaw alignment, not 3D
errors. The table uses the independently scored common full-pose alignment.

The result is **mixed**, not an overall accuracy improvement. Retaining the
correct acceleration reduces peak pitch, height error and relative orientation
error on this course, but **3D position RMSE is 14.1% worse**, with worse planar
and final position errors. A pulse-missing control producing smaller position
error on one course does not make its inertial measurements physically correct.
Complete callback availability still does not prove correct integration of
every IMU interval. The remaining filter/propagation/matching cause is not
isolated by this rate comparison.

The inspected `accumulation-120-comparison/accumulation-comparison.png` / `.pdf`
shows repeated motion-linked pitch and position excursions rather than
several-degree secular tilt growth within these two minutes. Full-rate 3D
RMSE in successive 30-second blocks is **0.033667, 0.083493, 0.064274,
0.064644 m**; control blocks are **0.046049, 0.067973, 0.054834, 0.053435 m**.
The first complete-rate pitch excursion is largest; later blocks stay below
approximately 0.33° while repeating. This is bounded behavior observed only
over this short repetitive course, not proof of a 15-minute bound, acceptance
on sparse terrain or hardware performance. Whether these angle/position
errors are minor enough depends on mission tolerances that are still unagreed.

### Reproduction and review gate

Inside container `f3c1455b7984`, from `/workspaces/Payload26_27`, source
`/opt/ros/jazzy/setup.bash` and `Rover/install/local_setup.bash`. The capture and
preparation commands above require the full script paths under
`Rover/artifacts/localization/d2-acceleration/`. Replay command template:

```bash
python3 Rover/artifacts/localization/d2-followup/replay_benchmark.py \
  ../d2-acceleration/NEW-RUN \
  --capture Rover/artifacts/localization/d2-acceleration/accumulation-120-pair/1000 \
  --domain 231 --speed 1 --receipt-barrier \
  --binary /workspaces/Payload26_27/Rover/artifacts/localization/d2-followup/trace/install/point_lio/lib/point_lio/pointlio_mapping \
  --params '{"cube_side_length":100.0,"mapping.imu_time_inte":0.001}'
```

For the control use paired capture `100`, interval `0.01` and unused domain.
Choose new run names/domains and run serially. While each replay runs, use
`query_accumulation_params.py --domain DOMAIN --rate RATE --source SOURCE
--output RUN/effective-parameters.json`. Analysis:

```bash
python3 Rover/artifacts/localization/d2-acceleration/analyze_accumulation_pair.py \
  Rover/artifacts/localization/d2-acceleration/accumulation-120-native \
  Rover/artifacts/localization/d2-acceleration/accumulation-120-pair \
  Rover/artifacts/localization/d2-acceleration/accumulation-120-replay-1000 \
  Rover/artifacts/localization/d2-acceleration/accumulation-120-replay-100 \
  Rover/artifacts/localization/d2-acceleration/NEW-COMPARISON
```

`accumulation-120-comparison/` contains `comparison-summary.json`, the inspected
figure, `error-series.csv` and compressed arrays. Paired provenance, individual
native counters/receipts, parameters, process profiles and raw logs remain
beside them. `accumulation-120-tool-input-sha256.json` fingerprints helpers and
inputs. The tools still depend on earlier ignored helpers/fixtures and do not
complete G's clean-clone tooling.

No full colcon or live lifecycle regression suite was repeated for these
diagnostic-only helpers; earlier results remain historical. Production source
and shared/simulation YAML/patch fingerprints remain unchanged, and the patch
helper still verifies only the two approved patches. The proposed deletion-box
patch remains unapplied/untested. No production sampling/default/noise/filter
change, TF/ownership implementation or D3 work was made.
Python syntax and whitespace checks passed. Final process/world inspection
found no remaining managed test processes or temporary worlds; machine-readable
`cleanup-check.json` and `independent-check.json` are retained with the comparison.

**Next review:** assess these measured centimeter-scale errors against mission
needs and review a focused per-IMU propagation/scan-matching residual audit
before deciding whether tuning is warranted. A production anti-aliasing/rate
remedy retains its separate design/ownership gate. No additional experiment or
filter has been selected. **D2 remains PARTIAL; hold D3 and later components.**

**STOP — requested two-minute accumulated-error comparison complete; sampling
correction alone has not established overall localization accuracy improvement.**


## 2026-12-03 — lead decision: retain 100 Hz and proceed to D3

The lead explicitly directed: **“keep 100 hz and proceed”**, expressing the
Raspberry Pi resource preference. Production `imu.yaml` was already 100 Hz and
`point_lio_sim.yaml` already used `mapping.imu_time_inte=0.01`; both are retained.
The 1,000 Hz runs remain diagnostics. No on-Pi cost/overload conclusion follows
from that preference or from the receipt-paced VM tests.

**D2 remains PARTIAL with an approved deferral of further tuning/investigation.**
The confirmed simulation acceleration aliasing, remaining tilt/accuracy issues
and map-deletion draft stay open for later review. This decision authorizes D3
launch/startup integration without adopting a sampling remedy, noise/filter
change, 100 m diagnostic cube as a production default or a vendor patch. It does
not mark localization accepted or approve E/F/G decisions. Existing standalone
view/C&C defaults and all later ownership/TF/canonical-output gates remain.

## 2026-12-03 — D3 100 Hz launch/startup implementation checkpoint

**Implemented and nominal/fault checks completed; D3 PARTIAL pending checkpoint
review.** The lead authorized proceeding at 100 Hz with D2 accuracy/sampling work
deferred. This component adds startup integration; it does not finish canonical
odometry/TF, independent wheel verification or mission acceptance. Review the
one-shot readiness criterion and full-restart clock-reset limitation below
before E. D2 is still PARTIAL with approved deferral; E/F/G retain their gates.

### Implementation and runtime contract

- `Rover/launch/localization/point_lio.launch.py`: shared estimator-only launch,
  with configurable clock domain, sensor topics, parameter files, authoritative
  sensor config paths, debug clouds, startup deadline and freshness limit.
  It launches no simulator or drivers. It composes the existing shared and
  simulation YAML with model-derived fixed extrinsics. IMU interval is derived
  from the selected sensor config (**0.01 s at 100 Hz**) and ring count from the
  LiDAR config. No filter/noise/map default is changed; the production **200 m**
  cube is retained. A configured model is expanded even for externally supplied
  drivers; physical driver/schema/calibration qualification remains future work.
- `Rover/launch/localization_sim_launch.py`: separate opt-in simulation bringup.
  Both sensors are enabled, existing controllers activate, and the existing
  C&C source/gateway start only after controller success and estimator readiness.
  Keyboard/scripted modes are reused. Sensor or estimator process exit observed
  before that point prevents late command startup. No mission-manager package,
  recovery policy or new production estimator logic is introduced.
- `Rover/launch/robot_model.py`: moves the existing authoritative sensor config
  readers to shared launch code, retaining their public names in the view launch
  for existing callers/tests. Model expansion and calibration use the same
  geometry as actual simulator bringup; no fixed transform is duplicated.
- `Rover/scripts/checks/check_localization.py`: one-shot, read-only startup/check
  tool following the existing Python sensor-check workflow. It exits and does
  not run a background supervisor. Input validation reuses the verified simulated
  sensor contract; native pose validation checks frames, finiteness and quaternion
  normalization. It checks live `imu_link <- lidar_link` TF against configured
  extrinsics during launch. It publishes no commands, measurements, pose or TF.
- `Rover/launch/simulation/view_rover_launch.py`: new opt-in
  `shutdown_on_sensor_exit=false` is used only by localization. Required sensor
  bridge exits/readiness failures log localization unavailable while preserving
  Gazebo, `/clock`, robot state publisher and the independent bridge. The
  standalone default stays **true**, preserving its original shutdown behavior.
  The existing C&C launcher, drivetrain/model/world/sensor files are unchanged.

The provisional startup criterion is **eight consecutive valid increasing
acquisitions per required stream**, latest ROS acquisition and wall receipt
within **0.5 s**, matching sensor TF, and eight native finite normalized poses.
Both the freshness limit and **60 s monotonic wall deadline** are configurable.
Source inspection verifies native odometry is published only after Point-LIO
completes IMU initialization/gravity alignment and builds its initial map. The
gate therefore uses actual initialized output, not a fixed sleep or a registered
topic. It does **not** establish full callback ingestion, input continuity over
the mission, accuracy, observability or recovery from earlier gaps. No pitch or
roll bound/clamp exists; a valid **25°** pose is explicitly accepted in tests.

The source is held uncommanded until the gate completes; nominal logs verify
`PASS localization sensors` → native initialization/output →
`PASS localization estimate` → existing C&C source activation. This is a startup
gate, not a continuous driving/fault policy. After startup, required process exits
are reported unavailable, but automatic command stopping, restart, recovery and
estimator arbitration remain future mission-manager decisions. The on-demand
checker returns nonzero for unavailable data. ROS launch can itself remain alive
or return zero after a child readiness failure; its parent exit is not health.

Output remains native `/aft_mapped_to_init` and `camera_init -> aft_mapped` TF.
Existing wheel odometry and its `odom -> base_link` authority are unchanged.
No canonical `/odom`, frame renaming/conversion, wheel fusion or E/F ownership
implementation was added. Default flat-world geometry is unchanged; fresh
initialized output there still does not establish usable translation.

### Observed 100 Hz bringup and fault results

All new forensic run paths below are under ignored
`Rover/artifacts/localization/d3/`. Probes use the established headless GUI shim
and temporary landmark corridor; they never feed truth into the estimator.
The nominal scripted source requests zero, straight motion, zero, a turn, then
zero. Actual motion is scored from full native simulator pose, not commands.

| Scenario / retained run | Runner exit | Observed result |
| --- | ---: | --- |
| Nominal `nominal-100-v3`, domain 215 | 0 | Correct startup ordering; on-demand health exit 0; **0.511302 m actual XY travel / 0.738288 rad yaw range**; finite normalized native poses. |
| Clean rerun `nominal-rerun-100`, same domain 215 | 0 | Fresh world/estimator epoch, gated startup and health pass; **0.507172 m / 0.752097 rad**. |
| Missing IMU input topic `fault-missing-imu-v3`, domain 217 | 0 | Readiness child exits **1** at configured 4 s deadline; no estimator or C&C source starts. Actual simulator IMU, LiDAR and clock remain active. Exact expected nonzero child is accounted for, all children terminate. |
| Missing LiDAR input topic `fault-missing-lidar-v3`, domain 218 | 0 | Same startup gate holds; existing raw streams/clock stay active. |
| IMU bridge exit `fault-imu-exit-v3`, domain 219 | 0 | IMU stops, LiDAR and clock continue, simulation remains alive, localization logged unavailable; new health check exits **1**. |
| LiDAR bridge exit `fault-lidar-exit-v3`, domain 220 | 0 | LiDAR stops, IMU and clock continue; health exits **1**. |
| Estimator exit `fault-estimator-exit-v3`, domain 221 | 0 | Native output stops, both sensors and clock continue; health exits **1**. |
| Pause/resume `fault-pause-v4`, domain 224 | 0 | Sensors/native estimates stop acquiring; simulation stamp freezes at 6.028 s while `/clock` may keep publishing it. Health exits **1** within a 3 s wall deadline, then exits **0** after resume within the configured 8 s bound. |
| Time-only clock reset `fault-reset-v3`, domain 225 | **1, retained unmet expectation** | Clock rewinds and LiDAR resumes new-epoch stamps; **IMU does not resume during the observed window**. Native Point-LIO rejects regressing clouds and emits no new pose; health correctly exits **1**. The probe's expectation that both raw sensors would immediately continue fails. No assertion was relaxed to turn this into a pass. |
| Full restart after reset `post-reset-restart-100`, same domain 225 | 0 | Fresh full bringup restores IMU, clouds, clock and initialized poses; health exits 0, gated motion **0.423439 m / 0.727374 rad**; clean teardown. |

The pause stamp above is recorded in the run metadata; exact acquisition rates,
timing and counts remain in the raw JSON files. All three accepted nominal runs
observed **10 ms median IMU intervals**, and live parameters confirmed
`mapping.imu_time_inte=0.01`, `cube_side_length=200`, fixed extrinsics derived
from the model, `extrinsic_est_en=false` and 11 scan lines. No 1,000 Hz default
was introduced. These short motion runs are integration smoke tests, not a new
accuracy benchmark or a Pi performance measurement.

The clock-reset result is a concrete limitation: **use Ctrl+C and restart the
full bringup for a fresh sensor and estimator epoch**. Pausing/resuming the same
epoch is distinct and passed. No automatic reset/recovery or Gazebo/vendor fix
was implemented. Earlier C checks of native gap/epoch behavior remain relevant;
a one-shot successful check cannot certify all future input history.

All accepted normal/fault tests return launch exit **0** after controlled
teardown, with all child exits accounted for and no surviving PIDs or temporary
worlds. Missing-input readiness children intentionally return **1**. The reset
probe's failed raw-continuity assertion also tears down cleanly. Detailed
outcomes are retained in `checkpoint-summary.json`; the sequential runner's
earlier `fault-summary.json` is an interrupted historical attempt, not an
all-passing summary.

### Builds, regressions, failures and reproduction

Normal scoped build in `Rover/` used one compiler job, symlink install, C++17
and `-D_GLIBCXX_ASSERTIONS`: **exit 0, two packages, 3.19 s**. Existing native
compiler warnings remain in `d3-build.log`; no new vendor source was compiled.
Normal `colcon test --base-paths src --return-code-on-test-failure` and
`colcon test-result --verbose` exit **0**, reporting **37 tests, zero errors,
failures or skips** (42.3 s). These logs are in `artifacts/localization/`.

`python3 -m pytest Rover/tests/localization Rover/tests/sensors -q` exits **0**:
**58 passed, 11 opt-in lifecycle cases skipped**, 0.56 s. This includes 12 new
startup tests for true pitch acceptance, native pose invalidity, both freshness
clocks, duplicate/regressing/invalid acquisitions, model/TF mismatch and malformed
sensor TF. The separate opted-in launcher lifecycle suite passes **all 11
cases**, exit **0**, 76.23 s, using the established headless fixture. It covers
view-only/C&C, disabled sensors, bridge exit, early interrupts and terminal
signal delivery. These are **headless process/lifecycle checks**, not fresh
visual GUI acceptance or a fix for the earlier Qt-loading limitation.

Retained diagnostic failures and corrections:

- The first launch-argument inspection omitted the rover overlay and failed
  package lookup; another Gazebo API inspection omitted ROS setup. Correctly
  sourced retries pass. Neither inspection started the rover.
- Initial nominal probes `nominal-100` and `nominal-debug` passed startup/health
  but recorded no truth: the new probe used ROS `nanosec` on Gazebo's `nsec`
  field. Only the ignored observer callback was corrected; no earlier motion
  accuracy/result was accepted. Original failed logs/data remain.
- Initial missing-input probe cleanup incorrectly demanded return 0 from an
  intentionally failing readiness child; the corrected accounting admits only
  that exact expected exit 1 and still requires every child to exit. Its next
  attempt checked cloud counts before DDS discovery completed; a bounded wait
  fixes the observer. `fault-missing-imu` and `-v2` remain excluded failures.
- The first pause probe incorrectly required `/clock` message count to stop;
  Gazebo publishes a constant stamp while paused. `fault-pause-v4` instead
  requires that stamp to remain frozen, all sensor/pose acquisitions to stop,
  bounded health failure, and resumed health success. `-v3` remains retained.
- The malformed-TF test initially assumed `Transform()` had a zero quaternion;
  this runtime defaults it to identity. The fixture now explicitly sets `w=0`;
  validation rejects it. The original failed pytest log remains beside the
  final passing log. Production TF validation was not weakened.
- The reset expectation genuinely failed as described above and remains open.

Inside the built container, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
ros2 launch Rover/launch/localization_sim_launch.py
# Existing scripted source:
ros2 launch Rover/launch/localization_sim_launch.py \
  input_mode:=scripted script_path:=/absolute/path/to/motion.yaml
# On-demand observation (0 = pass; 1 = unavailable):
python3 Rover/scripts/checks/check_localization.py --timeout 5
```

Run one localization bringup at a time. The shared launch for already-running
simulated sensors/TF is `ros2 launch Rover/launch/localization/point_lio.launch.py
use_sim_time:=true`; it starts no drivers or simulator. The source remains
workspace-root launch/check tooling, following existing repository layout,
without a new ROS package or custom estimator wrapper. Forensic reproduction
uses `d3/probe_d3.py SCENARIO --run NEW-NAME --domain UNUSED-DOMAIN`; choose new
names and preserve original results. Its headless/landmark dependencies remain
ignored prior helpers; clean-clone benchmark tooling is still G.

Documentation is updated in the repository README, localization config README
and both current handoffs. Source/configuration, input defaults and the two-patch
vendor stack are preserved; the proposed deletion patch is unapplied/untested.
No commit, push, PR, 1,000 Hz adoption or further accuracy tuning was made.
Final syntax/whitespace and two-patch helper checks pass. Shared/simulation
parameter and approved-patch SHA-256 fingerprints match the preceding baseline;
sensor configuration, model, world and drivetrain tracked files are unchanged.
`d3/source-fingerprints.json` records the new launch/check/test sources, and
`d3/cleanup-check.json` confirms no remaining managed D3/lifecycle processes or
D3 temporary worlds. No fresh GUI validation or on-Pi benchmark was performed.

**Review required:** the D3 startup implementation and provisional eight-sample,
0.5 s freshness criterion; acceptance of full bringup restart after time reset.
Keep D2's approved deferral explicit. Canonical body odometry/TF semantics and
ownership remain **E**, followed by F/G; neither this readiness gate nor this
launch is a claim that localization is complete or mission-accepted.

**STOP — 100 Hz retained and launch integration checkpoint prepared; await
D3 review before E and any further production/default/ownership decisions.**

## 2026-12-03 — E1 native output semantics checkpoint

**Authorization and scope.** After the D3 checkpoint and proposed E1 inspection,
the lead said **“go.”** Proceeded with source inspection and native-output
measurement only. Keep the 100 Hz decision, D2's approved deferral and D3's
documented startup criterion/reset limitation. Advancing past D3 does not turn
the failed time-reset continuity test into a pass or certify mission accuracy.
E1 explicitly requires reporting before deciding conversion; no new vendor
patch, production converter, controller parameter or TF ownership change was
implemented. E2/F/G retain their gates.

### Native contract: source and measured fields

Selected source remains dfloreaa Point-LIO
`a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7` with approved patches 0001/0002 only.
References below are paths inside `Rover/src/external/point_lio/`.

| Field | Verified meaning and consequence |
|---|---|
| Topic/type | `/aft_mapped_to_init`, `nav_msgs/msg/Odometry`, published by `rover_point_lio`. `odom_only=false`; no `/odom` publisher. |
| Frames | `camera_init` / `aft_mapped`; both names are configurable, but names do not change coordinates. |
| Pose reference | Full 3D **IMU** position and orientation in the estimator's local world reference. `Estimator.cpp:401` maps a LiDAR point by `R_world_imu * (R_imu_lidar * point + t_imu_lidar) + p_world_imu`; `laserMapping.cpp:599` publishes this same filter position/quaternion. This is not the LiDAR pose. |
| Initial reference | Initial position defaults to zero; configured gravity alignment initializes orientation (`laserMapping.cpp:855–880`, `IMU_Processing.hpp:143`). This is a local gravity-aligned estimator reference, without absolute world translation/heading. No Gazebo truth is fed to it. Initial body/IMU axes need not coincide with this frame on a tilted or rotated mount. |
| Current mount | Expanded model and `/tf_static` confirm `base_link -> imu_link` is identity for the stock configuration. Thus current body/IMU poses coincide geometrically, but general conversion must compose the model-derived IMU-to-base transform. |
| Linear twist | `laserMapping.cpp:620` copies `kf_input.x_.vel` unchanged. `Estimator.cpp:67` uses `d(pos_world)/dt = vel` and `d(vel)/dt = R_world_imu*(acc-ba)+gravity`, establishing **world-axis** velocity. It is not expressed in the declared child frame as canonical Odometry requires. |
| Angular twist | Selected IMU-input mode copies `imu_last.angular_velocity`, **raw gyro in IMU axes**, not `gyro-bg`. Prediction subtracts estimated gyro bias; publication does not. This is a held sensor rate from an earlier IMU acquisition, not an independent angular-rate state evaluated exactly at the pose stamp. The gyro bias is not exposed in the native message. |
| Covariance | With `odom_only=false`, neither pose nor twist covariance is assigned. Both remain default all-zero arrays. They are **unavailable**, not measured zero uncertainty. A downstream converter cannot reconstruct the missing filter covariance from these messages. |
| Estimate stamp | With `publish_odometry_without_downsample=false`, uses `get_ros_time(lidar_end_time)`. Snapshot point offsets are zero, so this represents the cloud acquisition time, not wall publication time. Upstream double-to-integer conversion can truncate one nanosecond; retain the published native stamp in any converter. |
| Native TF | Every native pose unconditionally broadcasts the same pose/stamp as `camera_init -> aft_mapped` (`laserMapping.cpp:674–692`). Parameter declarations have frame names but **no TF enable switch**. A per-node `/tf` remap can isolate native TF without another vendor change; that remap has not been tested/applied here. |

**The alternate `odom_only=true` does not solve uncertainty.** Source inspection
at `laserMapping.cpp:652–671` shows it always takes the position covariance from
`kf_output`, even when the selected active mode is `kf_input`. It supplies fixed
roll/pitch/yaw and twist entries rather than the active filter's complete
covariance, and changes the topic to `/odom_corrected`. It is not enabled or
runtime-tested as a remedy. Switching estimator modes to make that block use an
active filter would be a material estimator change and still leave incomplete
covariance and mixed velocity frames.

The active input state (`Estimator.h:38`) has position at 0:3, right-perturbation
SO(3) orientation at 3:6, world velocity at 12:15, and gyro bias at 15:18.
`MTK::SO3::boxplus` right-multiplies by `Exp(delta)`
(`include/IKFoM/IKFoM_toolkit/mtk/types/SOn.hpp:241`). Therefore exporting a raw
6-by-6 filter block as ROS fixed-axis pose covariance would also be wrong:
the angular tangent coordinates must be transformed, including cross terms.
The internal covariance exists; the current ROS output does not expose it.
No claim that provisional filter covariance is empirically calibrated follows
from its mathematical availability. Angular-rate uncertainty also needs an
explicit treatment of sensor noise, bias uncertainty, correlations and the
held measurement time; do not insert arbitrary constants or assume an IMU
all-zero covariance array is a measured noise model.

### Completed 100 Hz motion measurement

Ignored evidence root: `Rover/artifacts/localization/e1/`. `probe_e1.py` reuses
D3's existing headless GUI stub, landmark corridor fixture, isolated ROS domain
and Gazebo partition, normal startup gates, and existing scripted C&C. It adds
read-only subscriptions for complete native/wheel messages, raw IMU messages,
cloud headers, TF, static TF and the expanded model. No estimator instrumentation
or measurement alteration was needed. Native Gazebo pose is observer truth only.

Accepted full run: **`native-semantics-100-full-v3`**, ROS domain **226**, partition
`d3-a7ca78deae4f47f19307b0dca94ef320`. Script: stationary, straight, stop, turn,
stop, straight at the new heading, reverse, final stop. Its configured sequence
is 20 simulated seconds; startup/health capture extends the recorded interval.
The harness waits until the complete command interval, including negative
velocity and final zero, has been observed. Actual measured travel was
**1.342437 m XY**, yaw range **0.966397 rad**. This is a semantics check, not a
new accumulated-error or terrain-accuracy comparison.

Reproduction inside the existing built ROS container, from repository root:

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
python3 Rover/artifacts/localization/e1/probe_e1.py nominal \
  --run NEW-UNUSED-NAME --domain UNUSED-DOMAIN
python3 Rover/artifacts/localization/e1/analyze_e1.py \
  Rover/artifacts/localization/e1/NEW-UNUSED-NAME
```

Run serially, use a new evidence directory and unused domain, and retain the
existing forensic fixture dependencies. These ignored scripts are not a new
production dependency or a clean-clone validation framework.

| Observation | Completed-run measurement |
|---|---|
| Native output | **263** poses, acquisition stamps **2.273–26.091 s**, **11.000084 Hz**, strictly increasing. All pose/twist values finite; maximum quaternion norm error **6.66e-15**. Full XYZ/quaternion fields are retained, with no pitch clamp or 2D projection. |
| Other observed messages | **2,618** raw IMUs, **288** cloud headers, **1,281** wheel odometry messages, **3,536** dynamic TF edges, **6** static TF edges. These observer counts are not an estimator input-completeness proof. |
| Live parameter query | `use_imu_as_input=true`, `odom_only=false`, native frame names, gravity alignment true, `publish_odometry_without_downsample=false`, IMU interval **0.01 s**, cube **200 m**, model-derived fixed extrinsics and 11 scan lines all confirmed. Native publication is once per processed snapshot. |
| Covariance | All **36 pose + 36 twist entries** are zero in every native message. No uncertainty was recovered or invented. |
| Pose/TF equality | All **263** native stamps have native TF, with exactly equal XYZ/quaternion and stamp values. |
| Cloud/pose stamps | **160** match exactly; **103** native stamps are **1 ns earlier** than the matching observed cloud. Source `common_lib.h:181` truncates the fractional double to integer nanoseconds. This is recorded, not hidden by observer restamping. |
| Angular rate | All **263** angular vectors agree with a recent raw IMU within **2.50e-17 rad/s** per component; best matching samples were **1–10 ms earlier**. Repeated gyro values make the exact source sample ambiguous; source inspection establishes the use of `imu_last`. |
| Post-turn translation | **75** moving samples with native yaw approximately **0.966 rad / 55.3°**. Median native linear vector **(0.06478, 0.09458, −0.00048) m/s**; rotating each sample into IMU/body axes gives median **(0.11554, −0.00589, −0.00035) m/s**. This demonstrates why frame renaming would create false sideways motion. |
| Independent consistency check | Against the centered derivative of native position, median residual **0.02172 m/s** for the world-axis interpretation versus **0.12685 m/s** if those values are incorrectly treated as body-axis velocity. This checks internal semantics, not truth accuracy or velocity quality. |
| Startup and teardown | Sensor/TF gate, native estimate gate and C&C order pass; independent health returns **0**; root launch and all **15** managed children exit **0**. No retained processes or temporary worlds. |

Observed `/tf` publisher endpoints are `rover_point_lio`,
`diff_drive_controller`, and `robot_state_publisher`. Observed dynamic edges are
native `camera_init -> aft_mapped`, controller `odom -> base_link`, and four
`chassis -> wheel` edges. Static edges match the robot model, including
`base_link -> imu_link` and the LiDAR stand chain. The native and controller
trees are separate; there is no canonical localization `/odom` or competing
native parent for `base_link` in this unchanged setup. Native edge attribution
is supported by its source and exact native-message equality. The Jazzy Python
callback metadata exposes timestamps/sequence numbers, not a publisher GID;
this probe does **not** claim a runtime per-edge GID ownership audit. E2 still
must verify sole authority after the actual ownership change.

Artifacts in the accepted directory: `full-messages.json`, `robot_description.urdf`,
`truth.json`, `measurements.json`, `semantics-summary.json`, `motion.yaml`,
`launch.log` and `initial_health.log`. `source-fingerprints.json` in the E1 root
records inspected vendor/configuration hashes. The approved-patch helper exits
**0**, verifying exactly the existing two-patch stack; output is retained in
`approved-stack-check.log`. `cleanup-check.json` confirms no surviving managed
E1 process or temporary world across all attempts. Shared/simulation parameter
and approved-patch hashes match the D2-follow-up baseline, recorded in
`baseline-preservation-check.json`; probe/analysis syntax and whitespace checks
pass. No production source or parameter was changed in E1.

**Retained probe failures/retries.** `native-semantics-100` passed its original
D3-style early nominal condition but stopped at an intermediate zero command,
before post-turn translation/reverse. Its 136 poses are partial evidence only;
they are not included in the completed-run counts above. The next two full
attempts stopped in the observer because callback metadata was first treated as
an object and then assumed to contain `publisher_gid`; both assumptions were
wrong. Their failures remain recorded. Early teardown during startup caused
nonzero child exits in those attempts; both root launches exited 0 and no child
survived. The final observer records only supported metadata. The first offline
analysis asserted exact cloud-stamp equality and failed on the observed 1 ns
truncation; final analysis explicitly reports that offset and checks the
source-supported `{0, -1}` ns outcomes. A drafted expected wheel-edge list was
also corrected from assumed `base_link` parents to observed model `chassis`
edges before final validation. Final full run and offline analysis both exit
**0**. Host NumPy was unavailable; analysis used the existing container NumPy,
without installing packages. No additional runtime repeat was needed.

### Proposed implementation and required review

**Conversion is required.** Topic/frame remapping alone cannot meet the E
contract. Proposed next component work, **not applied**:

1. **Review a narrow native-output correction first.** Expose the selected
   active filter's uncertainty with a documented covariance convention and
   enough gyro-bias/rate information to avoid silently treating the raw held
   gyro as a bias-corrected estimator angular state. Preserve estimator updates,
   sensor acquisition, 100 Hz configuration and the two approved algorithm
   patches. Determine exactly which angular uncertainty is supportable, with
   assumptions/limitations explicit, before committing to a message contract.
   Draft/report any vendor patch before applying it, per D1's existing gate.
   Current native messages alone cannot satisfy meaningful pose/twist
   uncertainty. Do not disguise missing fields with zero or large guessed
   covariance; any deliberate partial-contract prototype needs user approval.
2. **After approval, add minimal shared C++ output conversion.** Preserve full
   3D pose and native estimate stamps; compose
   `odom_T_base = odom_T_native * native_T_imu * imu_T_base`, with fixed robot
   transforms derived from the expanded model. Prefer adopting the native
   local gravity-aligned basis for `odom`, with a documented fixed alignment;
   do not force initial pitch/roll to zero. Rotate world velocity into body
   axes and apply `v_base_world = v_imu_world + R_world_imu *
   (omega_imu cross r_imu_to_base)`, then rotate to `base_link`. Apply covariance
   Jacobians including lever-arm/orientation/cross terms once source
   uncertainty is available. No estimator redesign, extra smoothing,
   interpolation, fresh duplicate stamps or synthetic higher output rate.
3. **E2, after ownership/frame approval.** Isolate native TF with a per-node
   remap; disable controller `enable_odom_tf` only in localization mode while
   retaining its independent messages. Converter alone publishes
   `odom -> base_link`; robot state publisher retains model TF. Standalone
   C&C/view defaults remain unchanged. The proposed independent wheel pose
   reference `wheel_odom` requires user approval per E2/F; no concurrent
   `wheel_odom -> base_link` broadcast. Optional debug clouds remain disabled;
   world-frame clouds need a truthful fixed relation to canonical `odom`, and
   native body debug clouds use IMU coordinates under the literal frame
   `body`, which also needs an explicit correct transform/frame treatment
   before enabling them. No `map` frame/global correction/fallback is added.

Implementation acceptance must then cover nonzero translated/rotated mounts,
turning lever arms, genuine roll/pitch retention, velocity and covariance
conventions, exact native-stamp/message/TF agreement, no stale republishing,
one TF authority and standalone C&C regression. The 58/37/11 D3 regression
results above are historical for this E1 checkpoint; production source was not
changed here, so a build/full regression suite was not repeated. No Pi or GUI
acceptance, long-run accuracy, canonical contract compliance or completed
localization is claimed.

**STOP — E1 inspection/measurement complete; review the required output
correction and minimal C++ conversion before implementation. Do not apply a
vendor patch or change TF/wheel-frame ownership from this report alone.**

## 2026-12-04 — Component E body odometry, uncertainty and TF checkpoint

**Authorization.** After E1 and its proposed converter/output correction were
reported, the lead directed **“go head, then rigorously test”** and subsequently
asked to continue after interruption. This authorizes the described E conversion,
output patch, localization-only TF/wheel-frame changes and relevant tests. Patch
0003 was presented with its path and uncertainty assumptions before application.
The unrelated deletion-box draft remains unapplied. IMU stays **100 Hz**, with
**0.01 s** estimator interval; no sensor, filter, map or drivetrain tuning was
adopted. D2's approved deferral remains. **Stop at E review before F/G.**

### Implemented interfaces and mathematical conventions

- New C++ package `Rover/src/rover_localization/` contains only the required
  production body-odometry node and its mathematical conversion. It does not
  add an estimator or modify C&C. Tests follow existing root `Rover/tests/`
  conventions; launch/config remain at workspace root.
- New reviewed patch `0003-export-rover-imu-odometry.patch` adds an opt-in
  `/localization/imu_odometry` publisher. Default upstream behavior remains off;
  the shared launch enables it. This message copies the full native IMU pose
  and acquisition stamp, rotates world linear velocity into IMU axes, subtracts
  active estimated gyro bias from the held raw gyro, and exports active-input
  filter covariance. Unsupported non-IMU-input mode or invalid noise/interval
  fails startup when this publisher is enabled. Filter state updates and the
  original `/aft_mapped_to_init` topic are unchanged.
- `body_odometry_parameters(expanded_URDF)` derives `imu_T_base`, using the same
  fixed chain as existing calibration. The converter composes full 3D pose,
  transforms linear/angular velocity and includes the turning lever arm. No
  duplicate mounting numbers, pitch/roll clamp, interpolation or output timer.
- Public `/odom` is `nav_msgs/msg/Odometry`, `odom` / `base_link`: pose in `odom`,
  linear m/s and angular rad/s in body axes, with exact input estimate stamp.
  Its corresponding `odom -> base_link` TF is published from the same message.
  A fixed identity `odom -> camera_init` adopts the native gravity-aligned local
  reference; it does not force initial body orientation to identity.
- Shared launch remaps native `/tf` to `/localization/native_tf`. The simulation
  wrapper opts into a temporary controller YAML derived from the authoritative
  drivetrain file, overriding only `enable_odom_tf=false` and
  `odom_frame_id=wheel_odom`. Independent `/diff_drive_controller/odom` messages
  remain feedback-based and available. No wheel TF is broadcast in localization
  mode; standalone C&C keeps `odom` / `base_link` with its original TF. Model,
  drivetrain YAML and sensor YAML defaults are unchanged. Temporary controller
  files are cleaned up on simulator exit.
- World debug clouds are optional in `camera_init` and have the fixed connection
  to canonical `odom`. Native body debug clouds remain disabled: their literal
  `body` frame is not the public canonical body frame. PCD saving stays off.

Covariance conventions are explicit. IKFoM's right orientation perturbation is
converted to fixed world angular-error axes using `R_world_imu`. Native pose
covariance is the complete selected position/orientation projection of active
24-state `P`, including cross terms. For IMU-body linear velocity,
`d(R^T v) = [R^T v]x dtheta + R^T dv`; bias-corrected angular rate has
`d(gyro-bg) = -dbg + gyro_noise`. The joint state contribution is `A = J P J^T`;
`B` places configured gyro variance in the angular block. The exported joint
IMU twist covariance is **`2(A+B)`**. For arbitrary correlation,
`Cov(a+b) <= 2(Cov(a)+Cov(b))`, so no independence between the reused gyro sample
and state error is assumed. This is a conservative **first-order bound under
the existing noise/filter model**, not empirically calibrated confidence or a
limit on actual rover orientation. The existing input prediction uses `Q*dt^2`,
consistent with the configured gyro variance interpretation. These provisional
filter/noise settings were not changed. Future physical use/fusion requires
calibration and validation; no fusion is configured here.

The converter transforms the resulting full 6-by-6 covariances, including all
lever-arm/cross terms. For the fixed vector `r = t_imu_base`, the pose Jacobian's
position/angular block is `-[R_world_imu*r]x`. Its twist Jacobian is
`[[R_base_imu, -R_base_imu*[r]x], [0, R_base_imu]]`. It rejects missing/nonfinite,
asymmetric or materially indefinite covariance; covariance is not fabricated
from the original native all-zero arrays. Matrix symmetry/PSD checks allow only
small relative numerical tolerance, unrelated to state/pitch magnitude.

The enriched publisher withholds a scan's output if its held gyro is more than
two configured periods old (20 ms at 100 Hz), or is from a later time beyond
numerical tolerance. The converter additionally rejects stale (>0.5 s), future
(>0.05 s), duplicate/regressing or malformed inputs. A clock-jump callback
latches unavailability on backward time, including when input is absent during
the reset and resumes only after the clock passes its prior value. Full restart
is required to establish a new epoch. No stale pose is republished with a new
stamp. This is output validity, not a mission supervisor or runtime driving
policy.

Startup now requires fresh canonical odometry with valid pose/twist/covariance,
matching sensor and body mounting TF, and canonical pose/TF agreement at the
estimate time. The eight-message/0.5 s one-shot criterion and 60 s monotonic
startup deadline remain configurable. Genuine pitch is accepted: tests retain
25° C++/ROS input pitch and 35° startup-check pitch.

### Build and automated tests

Commands use the existing ARM64 Jazzy container, normal `Rover/src`, C++17,
bounds assertions and one compiler job. The first complete build finished all
**three packages in 54.3 s**. After fixing a teardown defect, the complete build
passed again in **29.8 s**. Final clock-jump hardening rebuilt only
`rover_localization` in **10.3 s**. Logs: `e2/build.log`, `build-final.log`,
`build-clock-guard.log` under ignored `Rover/artifacts/localization/`.

| Tests | Final result and scope |
|---|---|
| New C++ body conversion | **7 passed**: identity/full pitch, 30 translated/rotated rigid-body cases, stationary-body turning lever arm, numerical pose/twist Jacobians with cross covariance, malformed state/covariance rejection, 100 random PSD/mount cases, overflow rejection. |
| New native-output projection | **3 passed**: exact pose/frames/stamp and bias correction, numerical active-state covariance derivatives, 50 correlated state/gyro models proving the conservative covariance result. Tests cover the published projection, not third-party filter internals. |
| New executable ROS contract | **6 passed**: identity and translated/rotated mount, exact odometry/TF stamps/values, full covariance projection, missing/invalid configuration, 13 malformed/freshness cases per mount, no duplicate/missing-input republishing, recovery after rejected data, backward-clock latch. The final reset case occurs entirely between input messages. |
| Reviewed patch helper | **9 passed**: clean and exact 1/2/3-patch-prefix upgrade, idempotence/log preservation, unrelated/staged/new-header/partial edits and wrong revision refused without modifying them. All resets occur only inside its disposable clone. |
| Existing C&C workspace tests | The normal full scoped `colcon test` passes its existing **37 colcon-reported checks**, before localization tests. No C&C source changed. |
| Sensor/calibration/startup pytest | **60 passed, 11 opt-in cases skipped**, 0.57 s. New model-derived body transform and canonical uncertainty/pitch checks included. Opt-in lifecycle cases run separately below. |
| Existing opt-in launcher lifecycle suite | **11 passed**, **76.09 s**, serially with the established headless GUI stub. Covers repeated/steady view, C&C, bridge exit, sensor-disabled and early/terminal shutdown. This is process/lifecycle validation, not GUI acceptance. Log: `e2/lifecycle.log`. |

The complete localization suite (25 test cases plus CTest accounting) passed in
**85 s** after replacing repeated large-checkout fixtures with one disposable
clone. At that point `colcon test-result --verbose` reported **66**, zero
errors/failures/skips across the workspace. After the final node-only clock
callback change, reran the **6 executable cases**, passing in **8.81 s**. The
final result command reports **63**, zero errors/failures/skips: filtered CTest
execution includes one localization wrapper instead of four, while retaining
all individual gtest/pytest result files. These wrapper counts are not extra
unique test cases. No failed result is omitted to claim success.

Relevant commands from `Rover/`, after sourcing ROS/overlay:

```bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --base-paths src \
  --executor sequential --symlink-install \
  --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
# Node-only clock hardening retest after the full suite passed:
colcon test --base-paths src --packages-select rover_localization \
  --ctest-args -R test_body_odometry_ros
```

Logs include `colcon-test.log`, `localization-final-test-v3.log`,
`clock-guard-test.log`, `colcon-test-result-final.log`, and `sensor-pytest.log`.
The source tests are in `Rover/tests/localization/` plus the calibration test in
`Rover/tests/sensors/`. Helper test subprocesses have 30 s deadlines and the
whole helper suite a 150 s deadline for the large vendor checkout.

### Real simulation, conversion and authority checks

`e2/probe_e2.py` reuses the existing ignored D3 headless GUI stub/landmark fixture,
normal startup and scripted C&C path. No sensor/truth modification or estimator
instrumentation. `e2/analyze_e2.py` independently walks captured URDF geometry
and checks every captured canonical estimate against enriched input and TF,
including full covariance projection. These are output/availability checks,
not a new localization accuracy comparison or live input-completeness proof.
All accepted launches/children below exit 0 and leave no managed process or
temporary world/controller configuration. Missing-input checks deliberately
exit 1 and are accounted separately from successful teardown.

| Accepted run | Measured result |
|---|---|
| `nominal-stock-v2`, domain 227 | **214/214** enriched/canonical poses, **11.00036 Hz**, **1.335772 m** actual XY travel, **0.951845 rad** yaw range. All canonical/TF poses/stamps equal; covariance positive and projection residuals zero apart from floating-point orientation/rotation arithmetic. |
| `nominal-mounted-debug`, domain 228 | IMU translated `(0.12, -0.04, 0.06)` m and rotated `(0.15, -0.2, 0.5)` rad via private config. **276 native, 275 enriched/canonical** poses, **10.96 Hz**, **1.316870 m** actual travel, **0.935515 rad** yaw range, **276** world debug clouds in `camera_init`. Maximum body position projection error **8.42e-16 m**, velocity **5.56e-17 m/s**, covariance **6.94e-18**; exact canonical/TF message values/stamps. |
| `standalone-regression`, domain 229 | Existing C&C launch, **1.371868 m** travel, **0.982161 rad** yaw range. Controller retains `enable_odom_tf=true`, `odom` / `base_link`; controller TF observed, no localization or canonical `/odom` publisher. |
| `post-reset-restart`, domain 217 | Full fresh bringup in the reset test's same domain, with final clock callback. **223/223** native/enriched/canonical poses, **10.99990 Hz**, **1.373730 m** travel, **0.986200 rad** yaw range. Healthy reacquisition/gated motion, exact canonical/TF agreement and clean teardown. |

Across the accepted localization runs, minimum observed covariance eigenvalues
are positive (approximately **1.30e-6**). The canonical topic has one publisher,
`rover_body_odometry`. Native TF has only Point-LIO on its private topic. `/tf`
has endpoints for robot state publisher, converter and controller; **an inactive
controller TF publisher handle still exists with `enable_odom_tf=false`**.
Observed global dynamic edges are four `chassis -> wheel` edges and exactly one
`odom -> base_link` edge per canonical estimate, with equal pose/stamp. There
is no global native `camera_init -> aft_mapped`, wheel-odom/body TF, conflicting
sensor parent or `map` frame. Static geometry and `odom -> camera_init` match the
captured model. This combines actual edges, parameter queries and endpoints;
Jazzy's Python callback does not provide a per-edge publisher GID audit.

The mounted run intentionally withheld **one** enriched estimate at native stamp
**7.363999999 s** when held gyro freshness failed, then logged recovery. The
observer also has an IMU gap there (nearest earlier observed sample 44 ms old;
next observed sample 76 ms later). That does not prove native callback coverage,
but confirms this is not an uninterrupted-input performance result. No output
was fabricated for the missing sample, and every emitted canonical estimate
matched a valid enriched input/TF. No change to 100 Hz was adopted.

### Failure containment and reset limitation

`e2/run_failures.py` ran serially with zero requested motion, domains **210–217**.
All **8** runner/launch checks pass; exact per-case evidence is in
`failure-summary.json` and `failure-*/`:

- Missing IMU or missing LiDAR: input check fails within the configured 4 s wall
  deadline, no estimator/converter or C&C source starts. Real raw sensor/clock
  and independent wheel messages continue; expected input-check exit 1 retained.
- IMU/LiDAR bridge exit: the failed sensor stops, healthy sensor/clock and wheel
  odometry continue; canonical output stops and on-demand health returns 1.
- Estimator exit: raw sensors, clock and wheel odometry continue; canonical
  output stops, health returns 1 and the launch reports unavailable.
- Converter exit: native Point-LIO also continues alongside raw sensors/clock
  and wheel odometry; canonical output stops and health returns 1.
- Pause/resume: repeated `/clock` publications carry a frozen stamp, sensor and
  estimate acquisitions stop, health returns 1 within 3 wall seconds; same-epoch
  resume restores valid canonical output and health 0 within an 8 s deadline.
- Time-only reset: clock rewinds; canonical output stays unavailable and health
  returns 1. In the observation, IMU **and wheel odometry** did not resume, while
  cloud/clock streams continued. This verifies expected unavailability only;
  **D3's continuity failure remains unresolved**, not relabeled as a pass. Full
  bringup restart in the same domain passes as measured above.

No runtime command-stop, automatic restart, fallback or fusion policy was added.
Failure probes use zero commands; continued healthy wheel feedback must not be
interpreted as safe autonomous navigation after localization loss.

### Retained failures, final limits and review

The first new executable test used an isolated ROS context with the default
executor and failed before exchanging messages; an explicitly matching executor
fixed the fixture. Numerical tests and existing C&C tests had already passed.
The initial full live run `nominal-stock` passed measurement checks but failed
teardown: the added publisher had global lifetime and outlived its ROS node,
causing a Point-LIO abort. Patch 0003 now keeps it local to `main` and passes it
to the output function. All subsequent accepted normal/fault runs have clean
exits; the original failed run/log is retained and excluded from accepted counts.
The first authority assertion incorrectly equated an advertised controller TF
handle with actual broadcasts; final checks retain that endpoint and require
no controller edge, false parameter and exact converter edge/message equality.

An initial helper suite exceeded its 90 s deadline while making repeated large
clones. A diagnostic reached four passes and was interrupted; the fixture now
reuses one disposable clone with per-command deadlines, all nine cases pass,
and the whole-suite deadline is 150 s. One intermediate retry was interrupted
when the project container was stopped normally; its truncated log is retained.
On the lead's continuation, restarted the same container and completed tests.
The clock-jump callback was then added to cover resets entirely between input
messages; targeted final executable tests pass. Shell/syntax/whitespace and
baseline/source fingerprint checks accompany the final record.

Final `e2/approved-stack-check.log` verifies all three patches on the pinned
checkout. `baseline-preservation-check.json` confirms shared/simulation YAML and
patches 0001/0002 match the prior baseline; tracked sensor/model/world/drivetrain
files are unchanged. `source-fingerprints.json` records final production/test
sources. Shell/Python syntax and whitespace checks pass.
`cleanup-check.json` confirms no remaining managed E2 process, temporary world
or temporary controller file. `checkpoint-summary.json` consolidates accepted
motion, failure and regression results, retaining the original failed run in
the cleanup/history record. The existing container remains available; it was
not rebuilt or deleted.

GUI rendering/interaction, physical drivers/calibration, on-Pi compute, sustained
accuracy, independent-wheel acceptance and mission thresholds remain separate
F/G work. The new covariance does not repair the previously recorded D2 drift or
certify statistical calibration. No additional localization tuning, deletion-box
patch, commit, push or PR was made. **STOP at the Component E review before F/G.**

## 2026-12-04 — Component E operator visual review

The lead reported **“visual verification looks good”** after running the
Gazebo/RViz manual demo. This completes the requested qualitative visual review
alongside E's automated validation. It is operator-reported evidence; no new
numerical accuracy measurement or on-Pi result is implied. IMU remains 100 Hz,
D2's deferral remains, and the deletion-box draft remains unapplied.

The lead asked for Component F's scope. F implementation/testing has not been
authorized by that question. Preserve the gate before F: independent
feedback-based wheel-odometry verification, followed by G's broader validation.

## 2026-12-04 — Component F independent wheel-odometry checkpoint

**Authorization and status.** After E's successful operator visual review and
an explanation of F, the lead said **“go.”** This authorizes F verification of
the existing wheel controller. **F is PARTIAL:** feedback conversion, direction,
motion, independence and TF checks passed in the evaluated motion intervals,
but full recordings exposed intermittent startup timestamp/cadence anomalies.
Do not silently accept those recordings or begin G. No production controller,
sensor, estimator, model, world or launch change was made. IMU remains 100 Hz;
D2's approved deferral and the unapplied deletion-box draft remain unchanged.

### Configuration and interfaces verified

Queried the real controller and controller manager, and independently read each
run's expanded model. The configuration matches the existing authoritative
`Rover/config/drivetrain/tracked_rover_controllers.yaml`:

| Setting | Observed |
| --- | --- |
| Driven joints | `left_wheel_joint`, `right_wheel_joint`; continuous joints, +Y axes |
| Wheel radius / separation | 0.0275 m / 0.094 m; matches expanded collision geometry/joint origins |
| Feedback | `position_feedback=true`, `open_loop=false` |
| Manager update / odometry publication | 100 Hz / configurable `publish_rate=50.0` Hz |
| Velocity rolling window | 10 samples |
| Independent topic | `/diff_drive_controller/odom`, `nav_msgs/msg/Odometry` |
| Localization frames / wheel TF | `wheel_odom` / `base_link`, `enable_odom_tf=false` |
| Standalone frames / wheel TF | `odom` / `base_link`, `enable_odom_tf=true` |
| Pose and twist covariance diagonals | All zero in the existing configuration; uncalibrated |

No wheel adapter, encoder integrator, fusion, selector, fallback, hardware
protocol or slip correction was added. The C++ gateway remained the sole
publisher to `/diff_drive_controller/cmd_vel`. The existing controller remained
the sole publisher of its wheel-odometry topic. Actual body TF matched canonical
odometry in localization mode and wheel odometry in standalone mode, with one
body transform per observed stamp and no competing `wheel_odom -> base_link` or
global native Point-LIO edge.

### Probe, motion and scoring

Added opt-in test-only `Rover/tests/localization/verify_wheel_odometry.py`.
It starts existing C&C and real Gazebo in private ROS domains/Gazebo partitions,
records measured joint positions/velocities, request/downstream commands, wheel
and canonical odometry, actual TF, sensor counts and native Gazebo model poses.
It reuses the retained ignored headless wrapper and temporary landmark corridor;
it is not a clean-clone entry point without those fixtures. No fixture is
required in rover runtime. Logs/data are under ignored
`Rover/artifacts/localization/f/`.

Scenarios cover stationary, forward, reverse, both turn directions, combined
translation/rotation and return-to-start requests. The requested path is not
assumed to be the actual path. Existing scripted-source durations use steady
wall time; scoring windows use observed command acquisition stamps. Distinct
runs therefore need not travel identical simulated distances.

Offline wheel-increment reconstruction uses measured joint angles, without
commanded velocity as an input. Reported twist is checked against measured
position derivatives with the configured rolling window. Numerical probe
tolerances accommodate asynchronous 100 Hz feedback sampling: 0.3 mm / 0.006 rad
per increment and 0.006 m/s / 0.015 rad/s twist differences. Cadence diagnostics
check increasing odometry stamps, 45–55 Hz overall and gaps below 100 ms (five
nominal periods). These are probe checks, **not newly approved mission error or
startup tolerances**. The existing startup freshness criterion remains 0.5 s.

Truth is the native Gazebo `tracked_rover` model pose, whose reference is the
first URDF link `base_link`. Use a common initial planar pose only; no trajectory
fit, wheel-as-truth comparison or truth feedback into an estimator. Interpolate
between truth samples at most 20 ms apart, reporting unmatched coverage.
Gazebo repeats poses at the frozen stamp during pause and can slightly change
their values: repeated identical samples are counted; timestamps with differing
poses are excluded entirely and reported, rather than selecting a favorable
duplicate. All evaluated intervals retained over 98% truth coverage.

### Results and retained failures

Seven real launches covered five main scenarios, including three standalone
captures while correcting the observer. Results are deliberately separated:

| Run | Result |
| --- | --- |
| `localization` | **Full-run PASS**: 2,058 wheel samples, 49.98785 Hz over 41.15 simulated seconds, max gap 30 ms. All wheel samples matched truth. Measured-feedback increment differences at most 0.150 mm / 0.000400 rad; twist differences 0.001667 m/s / 0.005556 rad/s. |
| `standalone-exact-truth-comparison-failure` | Original analysis failed an overly strict bit-exact paused-truth assertion. **Corrected analysis PASS** on the retained capture: 1,908 wheel samples, 49.98689 Hz, max gap 30 ms, correct standalone TF/defaults and no LIO/canonical output. Original failed measurements remain; see `corrected-analysis.json`. |
| `imu-exit` | **Full-run PASS**: wheel/joint/truth/clock/commands continued during subsequent actual forward/turn/reverse motion; IMU and canonical output stopped. After settling, 932 wheel samples at 49.97316 Hz, max gap 30 ms. |
| `lidar-exit` | Required stream and canonical output stopped; wheel motion/feedback/TF checks passed in the diagnostic active-motion window. Post-failure wheel stream: 943 samples, 49.99735 Hz, max gap 22 ms. **Full-run FAIL retained** because of a 351 ms startup gap, before movement. |
| `estimator-exit` | Native/canonical output stopped; wheel motion/feedback/TF checks passed in the diagnostic active-motion window. Post-failure wheel stream: 939 samples, 49.99733 Hz, max gap 24 ms. **Full-run FAIL retained** because of a 140 ms startup gap, before movement. |
| `standalone` | Pause/resume and diagnostic active-motion checks passed. **Full-run FAIL retained** because of a 308 ms startup gap, before movement, with 32 repeated joint-state stamps. Active-motion wheel cadence was 50 Hz, max gap 26 ms. |
| `standalone-initial-pause-observer-failure` | Excluded observer failure: expected native truth publication to stop completely during pause. A blocking service call also caused observer queue loss. Replaced the service wait with spinning while the service process runs. Original capture/log/source remain. |

The LiDAR-exit capture also contains 32 repeated joint-state stamps during its
startup anomaly. No wheel-stamp duplicates or regressions were observed in
these captures. All three genuine cadence anomalies occurred before the first
nonzero movement request. Their later motion intervals passed the same
feedback/TF/direction checks; these diagnostic windows **do not turn the failed
full recordings into passes**. They retain 0.25 s of preceding joint history for
the rolling-twist comparison. See `steady-motion-analysis.json` in each folder.

The cause of the startup timing anomaly is **not established**. This is not
proof of encoder staleness or publisher-side message loss: native receipt counts
and controller-side timing were not instrumented. One captured interval shows
repeated controller joint stamps while the observed simulation clock advanced.
The observed gaps are below the existing 0.5 s startup freshness limit, and
none occurred during the scored commanded motion. Review their significance
and isolate clock/controller/observer timing before choosing any correction.

Standalone pause held the simulation stamp, with **zero wheel and joint
messages over one wall second**, while the existing gateway published 20 zero
commands. Resume restored wheel messages without a clock reset. Native clock
and pose messages repeated their frozen acquisition stamps; repeated message
counts alone are not evidence of advancing physics.

### Wheel accuracy characterization and limits

In the fully passing localization-mode run, Gazebo traveled **1.99948 m**.
Wheel-only position RMSE was **0.04746 m**, max **0.12333 m**, final
**0.00730 m**. Peak heading error was **0.20845 rad (11.94 degrees)**. Actual
final displacement from the initial position was 0.04023 m: this was a
return-to-start request, not a perfectly closed measured path.

The corrected standalone capture traveled **2.06659 m**, with wheel position
RMSE **0.04263 m**, max **0.10858 m**, final **0.00862 m**. Full recorded turn
segments consistently showed wheel yaw about **21.2–21.3% greater than actual
Gazebo yaw**. For example, one steady segment reported 0.832 rad wheel yaw
against 0.68570 rad truth. Straight steady segments agreed closely in the
current ideal simulator. The turning difference is consistent with skid-steer
contact/slip, rather than incorrect conversion of measured wheel rotation;
this experiment does not uniquely identify every physical cause.

These are wheel-only results. Point-LIO still supplies canonical `/odom` in
localization mode; no LIO accuracy improvement or wheel fusion is claimed.
No physical radius/separation calibration or mission acceptance follows from
these short simulated paths. Zero wheel covariance is not an uncertainty
estimate suitable for future fusion.

The existing ros2_control model exposes position and velocity state interfaces,
without an encoder acquisition-age interface. A whole-physics pause does not
test a hardware driver returning frozen values while controller updates
continue. Fresh wheel-odometry publication alone cannot certify fresh hardware
feedback; actual encoder fault handling and calibration remain drivetrain/hardware
work. No hardware feedback freeze was injected or claimed resolved.

### Reproduction, preservation and next gate

From the graphical or headless development container at repository root, after
sourcing ROS and the existing built overlay and ensuring retained fixtures exist:

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
python3 Rover/tests/localization/verify_wheel_odometry.py localization \
  --output Rover/artifacts/localization/f/new-localization --domain 225
```

Select `standalone`, `imu-exit`, `lidar-exit` or `estimator-exit` for the other
scenarios, using a new output directory and isolated domain/partition. The probe
exits nonzero on failed checks and retains recordings; do not rerun until a
failure disappears and then discard it. `--analyze-only` rechecks a previously
passing capture without starting Gazebo. Detailed diagnostic analysis of failed
runs is retained separately under `f/`, with the original failure intact.

Runtime used the existing ARM64 Jazzy container, `diff_drive_controller`
4.43.1 and `gz_ros2_control` 1.2.20. `baseline-preservation.json` confirms all
**17** prior E source/test fingerprints unchanged and no tracked production
runtime-path diff. `checkpoint-summary.json` records the partial result and
all seven launches. Each launch exited zero, all managed children exited
cleanly, and no recorded child PID, temporary world or temporary controller file
survived. Final syntax/whitespace and process cleanup checks accompany the
checkpoint. Existing production source was unchanged, so no rebuild or repeated
unrelated package suite was required; standalone real motion was the relevant
C&C regression.

**STOP — F PARTIAL, awaiting review of startup timestamp/cadence findings before
corrective changes or G.** No new mission tolerance, production change, commit,
push or PR is approved by this verification checkpoint.

## 2026-12-07 — F startup timing investigation and isolated correction candidate

**Authorization/status.** After the lead asked what remained, the proposed next
step was a focused startup-timing investigation. The lead said **“go.”** This
follow-up established a controller timestamp-source defect and independently
observed ROS publication/delivery stalls. A narrow dependency correction was
prepared and exercised **only in isolated diagnostic processes**. **F remains
PARTIAL:** the candidate addresses clock provenance but does not establish
continuous delivery. No installed dependency, production source/default,
sensor rate, map setting or drivetrain calibration was changed. Review the
candidate and remaining delivery finding before consequential dependency/ROS
configuration changes or G. IMU remains 100 Hz; the deletion-box draft remains
unapplied and D2's deferral remains intact.

### Confirmed clock mechanism

Pinned upstream sources were saved with URLs/hashes under ignored
`Rover/artifacts/localization/f-startup/source/`:

- [`gz_ros2_control` 1.2.20](https://github.com/ros-controls/gz_ros2_control/blob/1.2.20/gz_ros2_control/src/gz_ros2_control_plugin.cpp)
  supplies native Gazebo simulation time to controller-manager read/update calls.
- [`controller_manager` 4.50.0](https://github.com/ros-controls/ros2_control/blob/4.50.0/controller_manager/src/controller_manager.cpp)
  uses its asynchronously updated ROS clock for controller timing and passes
  its own `now()` to controller updates, rather than forwarding the supplied
  simulation timestamp. The relevant sites in the retained source are the
  `current_time` calculation and `trigger_update` call.
- [`diff_drive_controller` 4.43.1](https://github.com/ros-controls/ros2_controllers/blob/4.43.1/diff_drive_controller/src/diff_drive_controller.cpp)
  uses that update stamp for wheel integration and publication scheduling.
  A frozen stamp can prevent fresh scheduled odometry publication, followed by
  catch-up publication when the clock advances. Average rate alone misses this.

Test-only tracing recorded the actual manager update arguments, ROS-clock
reads/overrides, and later ROS publication calls. It forwarded calls unchanged
except in explicitly labeled counterfactual/candidate experiments. Tracing was
limited to launch-owned Gazebo server processes, with no installed-library
replacement or persistent preload configuration.

In natural `natural-trace-1`, Gazebo supplied increasing times at exactly 10 ms
steps while the manager read **1.292 s** at an update supplied **1.620 s**:
**328 ms behind**. During the corresponding 327.61 ms wall interval, 33 manager
updates advanced physics by 320 ms. The independent native-clock observer
continued receiving 1 ms acquisition steps, and the independent ROS-clock
observer's largest receipt gap in that interval was **1.887 ms**. This was not
a whole-physics pause. The wheel stream developed a **337 ms timestamp gap**.

A separate unmodified localization capture, `localization-natural-trace`,
observed **639 ms** maximum controller-clock lag and a **652 ms wheel timestamp
gap**. This extends the earlier 0.14–0.351 s observations; those older numbers
are not a guaranteed maximum. These follow-up probes requested zero motion.
Another untraced capture had a 29 ms maximum wheel gap, confirming the problem
is intermittent rather than an unconditional failure.

The traced boundary is established: the controller process can use late ROS
time despite receiving current simulation time directly. The exact middleware
lock, scheduling event or discovery operation that delays clock handling is
not established. Three read-only parameter-query bursts in
`natural-query-trace` did not reproduce a large lag (3 ms maximum in that run);
do not assign the cause to those queries or DDS discovery without further evidence.

### Controlled clock delay and candidate

The diagnostic launch optionally remaps only the simulation controller process's
clock subscription to `/diagnostic/controller_clock`. A test relay forwards the
real `/clock` and briefly withholds it; external clock, sensor and estimator
sources continue normally. The production model/world files are untouched.
After waiting three wall seconds beyond controller readiness, the settled
comparison withheld that clock for **350 ms wall time**:

| Measurement | Installed manager (`steady-relay-delay`) | Candidate update function (`steady-relay-delay-candidate-v2`) |
| --- | --- | --- |
| Maximum underlying ROS-clock lag | 347 ms | 346 ms |
| Wheel timestamp gap around hold/recovery | 360 ms | 20 ms |
| Joint-state repeated stamps, full capture | 34 | 0 |
| Joint-state maximum timestamp gap | 356 ms | 10 ms |
| Wheel fresh acquisition rate around hold/recovery | 49.951 Hz, with the gap | 50 Hz |

The candidate leaves the delayed ROS clock delayed: it forwards the valid
nonzero simulation timestamp supplied by Gazebo for controller scheduling and
controller updates. It does not restamp an already-produced odometry message,
change sensor acquisition times, interpolate measurements, or alter estimator
state. The fallback behavior for other modes remains the original source path.

The reviewable proposal is ignored artifact
`f-startup/PROPOSED-controller-manager-supplied-simulation-time.patch`, against
upstream `controller_manager` 4.50.0. Its two timing sites are guarded by
`use_sim_time_`, ROS clock type and a nonzero supplied timestamp. The exact
modified update-function body plus unchanged upstream utility helpers was
compiled against the installed headers into `candidate_update.so`. Only the
diagnostic server's update call was directed to that function. The live process
mapping was recorded in `loaded-candidate-libraries.json`.

This is **function-level integration evidence**, not a complete patched-package
build, upstream package test pass, portable dependency installation or approval
to adopt the correction. Do not put the diagnostic preload into production launch.
A proper reproducible dependency integration/build/regression remains a separate
reviewed step. No hardware-mode runtime test was performed.

Two earlier controls also remain recorded: a clock-read counterfactual restricted
to a manager-update call, and initial relay holds one second after readiness.
Those early 350 ms wall holds spanned about 684 ms of advancing simulation time
while Gazebo caught up. Their larger gaps are reported rather than assuming wall
time equals simulation time. The settled comparison above avoids that ambiguity.

### Motion regression and remaining publication/delivery limit

`localization-candidate-motion` ran the existing F motion probe with the isolated
candidate function. **Full probe PASS**:

- 2,118 wheel samples over 42.35 simulated seconds, **49.98819 Hz**, maximum
  timestamp gap 30 ms; 4,289 joint samples at **100 Hz**, max gap **10 ms**.
- Measured-feedback increment comparison agreed within 3.54e-12 m and 7.85e-16 rad.
  Rolling-twist comparison agreed within 6e-15 m/s and 2e-14 rad/s.
- Stationary, forward/reverse, both turn directions and combined/return motion
  checks passed. All 2,118 wheel samples matched truth within the configured
  interpolation coverage. Actual travel was 2.13103 m; wheel-only position
  RMSE/max/final were 0.04532 / 0.11799 / 0.00625 m. This is a different actual
  path from the older run, not an estimator-accuracy improvement comparison.
- The observed 443 canonical body TF messages exactly matched canonical poses;
  no conflicting wheel/native body TF appeared. Controller parameters and
  standalone defaults were unchanged. IMU interval remained 0.01 s.

**Do not generalize that pass to continuous delivery.** The short
`localization-candidate` capture still had a **320 ms wheel acquisition-stamp
gap** and about **343 ms receipt gap**, despite the candidate and uninterrupted
10 ms native manager update arguments. In `publication-candidate`, acquisition
stamps stayed regular (30 ms max wheel / 10 ms max joint), but the observer still
had a **344.54 ms wheel receipt gap**. Accurate stamps do not guarantee prompt
publication or receipt.

Additional `rcl_publish` tracing in `publication-stock` recorded a **332.163 ms
joint-state publication call**, during which **32 manager updates** continued.
The installed `realtime_tools` 3.14.1 publisher uses a separate publishing thread
and returns to its realtime-accepting state after publication. This gives a
concrete publication-side explanation for some dropped/skipped output samples.
In that capture wheel publication calls themselves stayed below 0.886 ms;
in `publication-candidate` the largest wheel/joint publication calls were
1.337 / 0.711 ms. Receipt-side delays can therefore remain without a matching
long publication call. These traces locate separate timing boundaries; they
do not identify a particular RMW lock or prove a universal fix for startup stalls.

The wheel turning/slip bias, zero wheel covariance, physical calibration,
time-reset restart requirement and lack of a continuous mission supervisor
remain as previously documented. No Point-LIO tuning, 1,000 Hz IMU adoption,
wheel fusion or automatic driving policy is justified by this investigation.

### Artifacts, reproduction and review gate

Ignored `Rover/artifacts/localization/f-startup/` contains the pinned source
manifest, tracer/probe/build scripts, exact proposed patch, raw captures and
per-process CSV traces, `clock-summary.json`, and the explanatory
`clock-provenance.png` / `.svg`. The figure uses held last-received stamps between
messages, not invented intermediate publications. Example commands after ROS
and the existing workspace overlay are sourced in the development container:

```bash
python3 Rover/artifacts/localization/f-startup/build_trace.py
python3 Rover/artifacts/localization/f-startup/probe_startup.py \
  --run new-natural-trace --domain 160 --trace
python3 Rover/artifacts/localization/f-startup/analyze_clocks.py
```

The recorded matrix covers natural traced/untraced startup, relay without hold,
early/settled deliberate clock holds, counterfactual clock reads, parameter-query
bursts, the exact candidate function and normal motion. Fourteen diagnostic
captures completed cleanly, including the one strict F motion PASS; deliberately
invalid clock-delay controls are captured evidence, not functional passes.
Three setup attempts were excluded and retained: an incorrect Gazebo executable
path, an initial tracer symbol-resolution crash, and a candidate run started
before its test-library build was ready. None is labeled a product failure or
included as passing evidence. The setup was corrected before the accepted runs.

`baseline-preservation.json` verifies the prior 17 E fingerprints and F probe
fingerprint unchanged; package verification checks the installed controller
manager against its package records. Final cleanup and source fingerprints
accompany the checkpoint. The existing container is left available. No commit,
push, PR, ROS dependency installation or production correction was made.

**STOP — focused investigation complete; F remains PARTIAL pending review of the
candidate timestamp correction and residual startup delivery stalls.** The
handoff's dependency-change and G gates remain in effect.

## 2026-12-07 — F complete-package correction build and regression follow-up

**Authorization/scope.** After the remaining work was explained, the lead said
**“go”** to building and regression-testing the startup correction. This follow-up
uses a complete, isolated controller-manager package instead of the previous
single-function prototype. Production adoption and G remain separate review
gates. The source/default preservation and runtime results are recorded below;
100 Hz IMU, 0.01 s estimator interval, D2's deferral and the unapplied map-deletion
draft are unchanged.

### Complete package and review artifact

The exact upstream ros2_control **4.50.0** archive was downloaded into ignored
`Rover/artifacts/localization/f-package/`; `source-manifest.json` records its URL
and SHA256 `9907d1e7a5d4e5ba19adc6866290fad909c272f5f37b3fd37c4300f535db0ed4`.
The original manager implementation matches the previously retained upstream
source byte for byte. Installed controller-manager/interface/hardware/message
packages are 4.50.0; Gazebo control is 1.2.20, diff-drive 4.43.1 and realtime_tools
3.14.1. Full Debian revisions are retained in `installed-versions.txt`.

The separate `f-package/ws` builds the complete controller_manager library,
node, Python tools, generated parameters and upstream tests against the matching
underlay. Unmodified hardware_interface and hardware_interface_testing sources
from the same archive supply the upstream test plugins. These libraries live
only in the ignored overlay; no package is installed into `/opt/ros/jazzy` or
the normal `Rover/install`.

The complete stock manager build took **113 s**. The final candidate build took
**26.2 s**, with Release optimization and BUILD_TESTING enabled. Existing
upstream warnings are retained in build logs. The candidate implementation is
exactly the earlier two-site clock-source draft, not an expanded correction.

Review artifact:
`f-package/PROPOSED-controller-manager-supplied-simulation-time-with-tests.patch`.
It includes the correction, seven focused unit cases and their CMake target.
`generate_review_patch.py` dry-runs/applies this combined patch to a temporary
pristine package and confirms that all three changed files exactly match the
compiled source. The two supporting hardware packages are unmodified.

### Focused regressions and complete upstream suites

All **seven focused cases pass** against the complete candidate package:
fresh stamps/periods during a frozen ROS clock, slower-controller scheduling,
operation before the first clock message, zero-time fallback with a started
clock, rejection of zero time without a clock, asynchronous timestamp delivery,
and preservation of the hardware clock/period path. On the complete stock
package, the four relevant simulation cases fail and the other three pass.
This is a retained negative control, not a stock acceptance pass.

The complete candidate upstream invocation ran **22 CTest runners: 20 passed,
two failed**. The failures are six individual strict wall-timing cases in
`test_controller_manager` and one strict sleeping-policy case. All seven new
timestamp cases pass within that invocation as well. `colcon test-result`
reports 265 checks / nine failures because its count includes wrapper failures;
that is not nine distinct functional failures. No assertion or tolerance was
relaxed; ROS2_CONTROL_STRICT_TIMING_TESTS remains **ON**.

The stock baseline retains nine passing runners from `log-test-stock-v3` and
the remaining twelve from `log-test-stock-final`: **20 of 21 upstream runners
pass**, with one individual spawner case failing to contact the manager service
within its original one-second timeout. That exact case passes on an isolated
retry. The original whole-record failure remains recorded. The patched full
suite passes that spawner runner; do not turn the stock retry into a claim that
startup service delivery is guaranteed.

Setup attempts are retained separately. The initial test environment lacked
upstream hardware fixtures; the declared hardware_interface_testing package
provides the required test_actuator classes. Spawner tests also needed the
declared Python coverage dependency. **coverage 7.6.1** was installed only in
`f-package/python-deps/`, with wheel URL/hash in `coverage-install.json`.
Incomplete attempts were stopped and affected tests rerun; they are not passes.
An initial compile error in the new test's time constructor was corrected before
the accepted negative control/candidate runs. No system Python/apt packages were
changed. Logs and exact commands remain in this directory and its README.

### Paired strict-timing repeats

`compare_timing.py` reran the six failing manager cases in the order
**stock, candidate, candidate, stock**, using the same test executable and
unchanged strict assertions. Each private process's actual loaded manager DSO
and hash were checked. Stock uses a byte-identical copy of the installed
unmodified manager; candidate uses the complete newly built package library.
There is no clock override, function trampoline or LD_PRELOAD in this comparison.

The two stock repeats each fail **one of six** cases on a strict wall-periodicity
bound. Candidate repeats fail **one of six**, then pass **all six**. Stock's
average-periodicity failures include **86.496 Hz** and **80.174 Hz** against the
original 90 Hz lower bound; one candidate period was **6.214 ms** against the
6.5 ms lower bound. These results reproduce timing sensitivity outside the
candidate and do not establish a clean full upstream pass or a new algorithmic
regression. The hardware-mode time-selection path is unchanged by the guarded
patch; VM scheduling sensitivity is an inference, not a proven sole cause.

The unchanged sleeping-policy overrun case was also repeated after each run:
stock passes both, candidate passes once and fails once. Its original comparison
uses a **500 microsecond** wall-time tolerance. This failure remains recorded;
it was not fixed or waived. See `paired-timing.json`, `paired-sleeping.json`,
per-repeat XML/logs and the complete failed upstream suite results.

### Full-package rover runtime checks

The serial runner used private ROS/Gazebo domains and byte-identical copies of
the existing stationary diagnostic launch/probe. It sourced the complete test
overlay only in candidate children and recorded the actual loaded manager DSO
for every server. **No tracer, LD_PRELOAD or function interposition was used.**
All new captures stay under `f-package/`, preserving the older `f-startup/`
evidence and scripts.

The controlled hold withheld only the controller process's clock for 350 ms
wall time, after the existing three-second settling period. In the measured
hold/recovery window:

| Measurement | Installed stock manager | Complete candidate package |
| --- | --- | --- |
| Maximum wheel timestamp gap | 354 ms | 20 ms |
| Maximum joint-state timestamp gap | 354 ms | 10 ms |
| Repeated joint-state stamps | 34 | 0 |
| Wheel fresh acquisition rate | Gap followed by catch-up | 50 Hz |

These stationary captures are controlled diagnostic evidence, not functional
mission passes. The candidate's **whole capture** still had a 30 ms maximum
wheel acquisition gap and **122.548 ms** maximum wall receipt gap. Within the
hold/recovery window its wheel receipt gap was 22.158 ms. Do not substitute
the favorable controlled window for the whole recording or assume accurate
acquisition timestamps guarantee timely receipt.

The existing strict F probe then ran five motion/fault scenarios using the
complete candidate package:

| Scenario | Full result | Wheel samples / rate | Maximum acquisition gap |
| --- | --- | --- | --- |
| Localization motion | PASS | 2,055 / 49.98783 Hz | 30 ms |
| Standalone C&C, including pause/resume | PASS | 2,033 / 49.98770 Hz | 30 ms |
| IMU bridge exit | **FAIL** | 1,128 / 49.40815 Hz | **220 ms** |
| LiDAR bridge exit | PASS | 1,160 / 49.97844 Hz | 30 ms |
| Estimator exit | PASS | 1,144 / 49.97814 Hz | 30 ms |

The passing recordings verify measured-feedback position/twist conversion,
motion directions, independent wheel output, expected frames/TF ownership and
unchanged controller parameters. Localization matched all **403** observed
canonical body TF messages exactly to canonical poses. Its wheel-only truth
characterization was **1.97582 m** travel, **0.04520 m** position RMSE and
**0.01885 m** final position error. These are wheel-reference measurements on
this particular route, not a new Point-LIO accuracy claim or an improvement
comparison against a different driven path. Standalone retains its existing
paused-truth ambiguity handling; one sample was unmatched/excluded there.

The failed IMU-exit recording has simultaneous wheel/joint gaps from **1.550 s
to 1.770 s**, before the IMU exit at **3.195 s** and the first nonzero downstream
command at **8.830 s**. The full failure is retained; this test did not pass.
After the existing failure-settling window, wheel output continued for **956
samples at 49.84342 Hz**, with an 80 ms maximum gap. Those earlier-in-the-probe
independence/rate checks passed, but the later whole-record cadence assertion
failed before feedback/truth analysis. No cropped diagnostic window is promoted
to a full pass. This specific capture did not trace native manager updates or
publication calls, so it does not identify the precise boundary responsible for
its gap. It confirms that the timestamp-source correction is insufficient to
guarantee uninterrupted output delivery.
The unchanged F observer uses SensorDataQoS (depth 5); capture-side queue loss
is also possible. Publication tracing or a simultaneous deeper-queue observer
is needed to separate producer stalls from recorder delivery/drop behavior for
this particular event. Do not identify it as a controller-update or IMU sampling
failure from subscriber stamps alone.

LiDAR-exit and estimator-exit recordings retained **927 / 932** settled
post-failure wheel samples at **50 Hz**, each with a 20 ms maximum gap. Their
healthy streams continue and canonical output stops as expected. The IMU
interval queries remain **0.01 s**. No sensor tuning, fusion, startup tolerance
change, wheel calibration or driving policy was introduced.

### Existing regressions, preservation and next gate

With the normal Rover overlay and isolated candidate overlay sourced, the
existing rover_control/rover_localization `colcon test` completes in **129.6 s**;
`colcon test-result --verbose` reports **66 checks, zero errors/failures/skips**.
The separate existing localization/sensor pytest invocation reports **69 passed,
17 skipped** in **78.32 s**. The default pytest invocation skips opt-in executable
and Gazebo cases; the seven real launches above and executable tests in colcon
are recorded separately rather than counted as those skipped cases passing.
Commands, exit codes and logs are retained in `rover-regressions.json` and the
corresponding log files. No production rebuild was needed because those sources
did not change.

Final `preservation-and-cleanup.json` verifies all **18** prior E/F source/test
hashes unchanged, the installed controller-manager library hash unchanged,
clean package verification for controller-manager/hardware-interface/controller-
interface, and no production-path diff. Only the three described files differ
in the copied candidate source; supporting hardware sources are unchanged.
All **seven** runtime launches exit cleanly, with no recorded surviving children,
temporary world/controller files or remaining managed ROS/Gazebo processes.
The check was repeated after the existing regressions completed. Python syntax
and `git diff --check` pass. The existing container remains available; no commit,
push, PR, installed dependency replacement or production/default change occurred.

`results.json`, `checkpoint-summary.json`, the complete source/patch manifests,
all negative/failed attempts, loaded-DSO mappings and README retain the restartable
evidence. The combined review patch contains exactly the correction and tests
that were built. It is **not adopted** into the normal dependency setup.

**STOP — the authorized complete-package build/regression checkpoint is complete;
F remains PARTIAL.** Review the correction and the retained timing/delivery
limits before dependency adoption. For the new 220 ms event, the next diagnostic
distinction is publisher-side loss/stall versus depth-5 observer delivery/drop;
the timestamp correction alone does not answer that. Mission thresholds,
continuous supervision, Pi measurements and hardware calibration remain outside
this checkpoint. Preserve the separate G gate, 100 Hz decision, D2 deferral and
unapplied deletion-box draft. A clean full upstream strict-timing pass or
uninterrupted real-time delivery has not been established.

## 2026-12-07 — Component F closeout with accepted startup limitations

**Authorization and disposition.** The lead asked to limit the remaining work.
The proposed closeout was one final publication-versus-reception check, then
closure with any unresolved startup limitation explicitly accepted, while the
manager patch remains experimental. The lead replied **“proceed with the
closeout.”** This authorizes the scoped closeout/deferral; it does not authorize
production dependency adoption, new tolerances or G.

**F is CLOSED WITH ACCEPTED STARTUP LIMITATIONS.** Measured-feedback wheel
semantics, motion directions, frames/TF ownership and continued independent wheel
output have the prior verification evidence. Intermittent simulation startup
publication/delivery timing and strict VM wall-timing limits are accepted and
deferred. The earlier failed recordings and upstream suite results stay failed;
this status is not a clean all-tests-pass or a continuous delivery guarantee.

### One final diagnostic and result

Ignored `Rover/artifacts/localization/f-closeout/` retains the single attempt,
source/build commands, raw publication trace, independent receipt streams,
original F recording, analysis and preservation/cleanup manifests. There were
no retries, broad sweeps, changed test tolerances or production source edits.
The existing unmodified F **IMU-exit** probe was run once against the already
built isolated candidate package, in private ROS domain 201.

A separate lightweight process subscribed simultaneously at best-effort queue
depths **5 and 2,000**. A test-only tracer confined to the launch-owned Gazebo
server recorded `rcl_publish` entry/return for wheel and joint messages. It
forwarded calls unchanged and intercepted **no clock or controller update
function**. Process mappings verified the complete experimental manager DSO and
the publication tracer; defined-symbol checks confirm the absence of time/update
overrides. The trace retained **6,974 rows** without overflow, and all recorded
publication calls returned success.

| Measurement | Wheel odometry | Joint states |
| --- | --- | --- |
| Largest observed publication-stamp gap | **240 ms** | **230 ms** |
| Longest publication-call elapsed wall time | **225.960 ms** | **230.262 ms** |
| Published stamps in common receiver coverage | 1,143 | 2,340 |
| Published stamps missing from original recorder / depth-5 / depth-2,000 receiver | 0 / 0 / 0 | 0 / 0 / 0 |
| Largest publication-stamp gap from first nonzero command onward | 20 ms | 10 ms |

Two wheel gaps span **1.420–1.620 s** and **1.720–1.960 s**. No intermediate
wheel stamps were published, and the lightweight receivers saw the same gaps as
the original recorder. The corresponding wheel publication calls elapsed
**184.577 / 225.960 ms**. Joint gaps/call durations align with those events.
This identifies **publication-side stalls in this new recording**, rather than
queue loss in the original recorder. The exact middleware lock/scheduling cause
is not established; instrumentation itself may affect timing. The historical
220 ms event is not retroactively assigned a cause with certainty.

All large gaps ended before IMU bridge exit at **3.865 s** and the first nonzero
downstream command at **8.883 s**. From that command onward, observed wheel/joint
publication gaps were **20 / 10 ms**; maximum publication-call durations were
**0.854 / 0.735 ms**. After the existing failure-settling window, **948 wheel
samples** continued at **50 Hz** with a **20 ms** maximum gap. These characterize
this later interval, not a proof that a future moving run cannot stall.

**The original full F probe still FAILS** its unchanged whole-record cadence
assertion and exits 1. Feedback/truth analysis after that assertion is not
claimed for this run. The runner/receiver capture and managed shutdown complete
successfully; the failed whole recording is preserved without relabeling or
cropping it into a pass. Its startup limitation is explicitly carried into this
closeout under the lead's approved plan.

### Preservation and scope after closure

The final check verifies **18 prior E/F source/test fingerprints unchanged**,
the prior complete-package artifact hashes unchanged, the installed manager
library hash unchanged and clean package verification for controller-manager,
hardware-interface and controller-interface. The one launch exits cleanly, the
independent observer exits 0, and no managed children, ROS/Gazebo runtime or
temporary world/controller files remain. Python syntax and `git diff --check`
pass. Existing broad regression results remain the preceding **66 colcon checks
and 69 pytest passes / 17 expected skips**; they were not rerun because no
production code/configuration/dependency changed.

Normal bringup retains the installed stock manager; the timing correction stays
experimental. Production IMU remains **100 Hz / 0.01 s**, D2 remains deferred,
and the deletion-box draft stays unapplied. Existing wheel turn/slip bias,
uncalibrated covariance, full-restart requirement after time reset and absence
of a continuous mission supervisor remain documented. This closeout adds no Pi,
hardware or mission accuracy acceptance.

**STOP — F closeout complete with accepted/deferred startup limitations.** Do not
reopen the investigation or rerun suites without a new finding/change or lead
request. **G and production dependency adoption each require separate approval.**

## 2026-12-07 — Component G1 truth audit and first smoke checkpoint

**Authorization/gate.** After reviewing G's explanation, the lead said **“go.”**
G1's first checkpoint is ready for review; **stop before G2**. This is functional
smoke validation and short-run characterization with delivery limits retained.
F remains closed with accepted startup limitations; D2 remains deferred.

**Truth audit and implementation.** The new opt-in
`Rover/tests/localization/verify_localization_truth.py` reuses F's private-domain
lifecycle pattern, actual scripted C&C, one-shot readiness checks and retained
A0/D2 headless/landmark fixtures. F only captured XYZ/yaw and scored planar wheel
motion; G1 independently expands the actual latched URDF with `gz sdf -p`.
`base_link` is the first/canonical SDF link with identity model-to-link pose.
The model is spawned directly at world XYZ `(0, 0, 0.030)` m with zero rotation.
The unchanged `rover_flat` datum has gravity `(0, 0, -9.8)`, no spherical datum;
settled native height is about 0.0275 m. Truth frames are established independently
of localization, rather than relying on F's model/body comment.

Installed Gazebo **8.15.0** already provides `OdometryPublisher`: model world pose
and simulation acquisition stamps, with `robot_base_frame` a label rather than
a link selector. The probe attaches that native system through the test world's
`entity/system/add` service: 3D, configurable nominal **50 Hz**, zero offsets/noise,
`world` / `base_link`, `/ground_truth/odom`. Standard one-way ros_gz bridges
`gz.msgs.Odometry` to ROS Odometry. Native TF is isolated on Gazebo Transport
`/ground_truth/native_tf`, never bridged to ROS TF; truth never enters Point-LIO.
No custom converter, production node/package, dependency patch or default change
is needed. The actual temporary 68-landmark world, motion YAML, plugin request,
expanded model and fixture hashes are retained. These ignored fixtures remain a
clean-clone limitation for the later scenario stage. No explicit seed override
was set, and deterministic repeatability is not claimed.

Offline scoring retains XYZ/quaternions, linearly interpolates position and uses
quaternion SLERP only across supported brackets of at most **20 ms**, inherited
from F. It rejects extrapolation, invalid/regressing poses and ambiguous duplicate
timestamps (quaternion sign alone is equivalent). The gap bound is data validity,
not an attitude clamp or mission error threshold. One initial rigid alignment
per independent odometry coordinate frame uses the **same 2.273 s timestamp**;
there is no trajectory fit. Whole raw captures and unmatched/pre-alignment counts
remain visible. Native acquisition records are the reviewed offline scoring
reference; missing ROS samples are not filled or claimed as received.

**Successful short run — `g1/smoke-03/`.** Normal Rover overlay, stock manager,
100 Hz IMU / 0.01 s estimator interval, default 11 Hz LiDAR, private ROS domain
**207** and unique Gazebo partition. Loaded mappings verify installed
`/opt/ros/jazzy/lib/libcontroller_manager.so` and native odometry DSO **8.15.0**,
without the experimental overlay/preload. ARM64 development VM: Linux 7.0.0-44,
Python 3.12.3, NumPy 1.26.4, SciPy 1.11.4, rclpy 7.1.12, ros_gz_bridge 1.0.25,
controller_manager 4.50.0. Exact versions/library hashes are in
`g1/platform-versions.json`. HEAD remains `ec47e413e135a66a312bc572537860e6176c875a`;
Point-LIO remains `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`.

- **Native truth:** 1,032 full 3D samples, **0.092–20.712 s**, exactly **50 Hz /
  20 ms maximum gap**, with no duplicate/ambiguous/regressing stamps.
- **Independent scene capture:** 1,229 samples, 19 ms maximum gap. All **57 exact
  timestamp overlaps** match all seven native pose components exactly. Bounded
  interpolation supports 1,031 native samples, with one unmatched endpoint;
  largest interpolated differences are 0.00005644 m / 0.00011633 rad.
- **ROS truth:** 982 poses/stamps match native records exactly. **34** native
  records precede first ROS coverage and **16** more are missing inside common
  coverage. ROS maximum gap is **200 ms before motion / 20 ms afterward**.
  Bridge versus observer loss is unresolved; uninterrupted 50 Hz ROS delivery
  is **not established**. Complete native records are a separate scoring path.
- **Actual motion:** first nonzero request **8.016 s**; straight-request interval
  traveled **0.555146 m** forward; positive-turn interval rotated **0.877152 rad
  (50.26°)**. Transition/settling movement is also retained. Durations belong to
  the source's steady clock; measured segments use acquisition-time requests
  and truth, not inferred commanded distances.
- **Output/TF:** all recorded poses finite/normalized, twists/covariances finite.
  Sole `/odom` publisher is `rover_body_odometry`; downstream commands come only
  from the gateway. **201** canonical body transforms match `/odom` pose/stamp
  exactly, with no duplicate body stamps or competing body edges. Wheel TF is
  disabled, its reference is `wheel_odom` / `base_link` at configured 50 Hz, and
  only expected endpoints advertise `/tf`. Jazzy rclpy callback metadata lacks
  per-message publisher GIDs; authority evidence uses endpoints, actual edges
  and controller parameters as in E/F, without claiming that metadata.

| Reviewed native-truth comparison | Canonical localization | Independent wheel |
| --- | --- | --- |
| Recorded / scored samples | 201 / 201 | 1,008 / 922 |
| Before common alignment | 0 | 86 |
| Unsupported truth samples after alignment | 0 | 0 |
| Scored acquisition interval | 2.273–20.637 s | 2.290–20.702 s |
| 3D position RMSE | 0.011290 m | 0.041329 m |
| Maximum / final position error | 0.033959 / 0.009857 m | 0.083926 / 0.083926 m |
| Maximum full orientation error | 0.003437 rad | 0.206860 rad |
| Maximum / final wrapped heading error | 0.001316 / -0.000967 rad | 0.206860 / 0.206804 rad |

Wheel whole-capture scored fraction is **91.47%** because 86 earlier samples
precede alignment. Both streams have complete native truth support for their
retained post-alignment samples; this does not establish unobserved outputs or
sensor ingestion. Original live-run `measurements.json` retains its original
ROS-truth comparison. Separate **`analysis-recheck.json`** is the reviewed native
comparison and includes capture, original runtime-result and final scorer hashes.
No further simulation was needed for this offline scoring clarification.

**Startup gaps remain visible:** whole-capture wheel/canonical maxima are
**249 / 273 ms**, compared with **23 / 91 ms** from first motion onward. F's strict
failed cadence gate has not been rerun or relabeled. The G1 functional pass does
not accept these gaps, prove complete estimator receipts, establish long-duration
accuracy, calibrate covariance, or establish Pi/hardware feasibility. Mission
accuracy/resource thresholds are still unselected.

**Checks and attempts.** `test_truth_alignment.py`: **8 passed**, covering bounded
interpolation/exact endpoints, yaw wrap/full attitude, ambiguous/quaternion-sign
duplicates, three invalid-input cases, rigid 3D alignment retaining drift, and
coverage accounting. The successful live smoke and offline recheck pass. Syntax
and `git diff --check` pass. Broad colcon/pytest were not repeated for test-only
Python/docs changes.

`smoke-01` stopped on a probe metadata `AttributeError`; `smoke-02` stopped on
`KeyError` after an incorrect first fix. Both failed attempts remain intact;
their early startup aborts include negative/forced child exits, but no surviving
runtime or temporary world/controller files. The final probe removes unsupported
GID handling and signals the bridge's owned process group. `smoke-03` launch and
bridge exit **0**, all launch children exit cleanly, and no managed processes or
temporary world/controller files remain. Independent post-run inspection also
found no live ROS/Gazebo run.

Fingerprint comparison verifies **85 preexisting source/config/dependency/test
files unchanged**. The user's preexisting overall-handoff edit and untracked G
handoff were preserved and updated for this checkpoint. No commit/push/PR/merge,
dependency adoption or tuning occurred. Raw evidence is Git-ignored under
`Rover/artifacts/localization/g1/`; its README lists artifacts and source references.

Reproduce inside the existing ROS container from repository root (choose a fresh
output directory; live runs refuse overwrite):

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
python3 -m pytest -q Rover/tests/localization/test_truth_alignment.py
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/localization/g1/smoke-NEW --domain 207
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/localization/g1/smoke-03 --domain 207 --analyze-only
```

**STOP — G1 first checkpoint ready for review; do not begin G2.** Native truth
needs no custom converter approval. Keep ROS truth/startup delivery limitations
explicit without reopening upstream timing investigations by default. Following
review, the next stage is short configurable scenarios/reproducible fixtures;
long-duration testing remains separately gated.

## 2026-12-07 — Component G2 short scenarios and approved algorithm deferral

**Authorization.** “start next” authorized the short G2 checkpoint. After the
interruption, the lead reviewed its scope/results and directed **“we can go back
and improve the algorithms later, continue with G.”** Record the poor accuracy
and incomplete physical closure as deferred limitations and continue baseline
validation. This does not accept mission accuracy or authorize tuning, dependency
patches, defaults/interfaces changes, or reopening D2/F. Remaining G2 long-run
and G3 measurements are the next work; G2 is not yet fully validated.

**Implementation.** `localization_scenarios.py` and tracked
`fixtures/headless-bin/gz` replace ignored A0/D2 helpers for the G probe. Rich
uses G1's 66 panel/two-wall geometry; sparse has four separated landmarks;
featureless has only flat ground. Equal temporary floor extents keep edges out
of the local sensor view. Source world, physics, sensor and estimator settings
are unchanged. The shim verifies launch-owned paths, adds headless rendering and
forwards supported Gazebo `--seed 42`; actual server command/world/motion/model
and hashes are saved. `Rover/tests/localization/README.md` describes clean-checkout
usage. No custom runtime node, converter or dependency change is introduced.

The probe now selects stationary, maneuvers or nominal-square scenarios. It
checks the complete observed request sequence and actual translation/rotation
signs against native truth. Maneuvers include forward, reverse, both turn signs
and coupled motion, with stationary/settling intervals. Stationary has no nonzero
request and is analyzed without requiring motion. Square requests four sides
and four nominal quarter turns; physical shape/closure is measured, not assumed.

**Six short runs, no retries.** ARM64 development VM, normal Rover install,
stock controller manager, 100 Hz IMU / 0.01 s interval and 11 Hz LiDAR, private
ROS domain 207 and unique partitions. Versions are recorded in
`g2/platform-versions.json`; controller library hash matches G1's installed
baseline. All poses are finite/normalized, observed canonical TF matches `/odom`,
wheel TF remains disabled and gateway ownership is preserved. Functional pass
labels describe these checks, not accuracy acceptance.

| Case | Actual travel (m) | Localization position RMSE (m) | Wheel RMSE (m) |
| --- | --- | --- | --- |
| Rich stationary | 0.000000 | 0.000234 | approximately 0 |
| Rich maneuvers | 1.759473 | 0.011025 | 0.057942 |
| Rich nominal square | 2.773922 | 0.013908 | 0.381833 |
| Sparse maneuvers | 1.763613 | **6.270074** | 0.056395 |
| Featureless maneuvers | 1.755779 | **0.239270** | 0.048328 |
| Rich identical-input repeat | 1.749994 | 0.011494 | 0.056440 |

Sparse maximum/final localization errors are **8.773278 / 7.826403 m**, with
maximum orientation error 6.889 degrees. Its sensor/estimator process liveness
and finite outputs do not establish useful localization. Featureless is explicitly
`CHARACTERIZED_DEGENERATE_SCENE`; maximum/final position errors are
0.584173 / 0.366965 m. The cause of sparse error is not established by this
matrix, and its worse result than featureless does not isolate an algorithm or
sampling defect. No clamping, sweeps, tuning or rate changes followed.

The rich nominal square ends **0.671862 m** from its starting position, with
**288.884 degrees** total heading change. Individual commanded turn intervals
rotate about 65–68 degrees, with additional settling motion. Pure-turn requests
also translate. True geometric square/closed-loop coverage remains unverified;
the lead's deferral permits continuing characterization, not claiming closure.

Rich repeat uses identical seed, world hash and motion hash. Actual travel differs
by **-0.009479 m** and localization RMSE by **+0.000469 m**. Existing source
durations use steady wall time; equal inputs/seed do not promise identical
simulation travel or filter output. No bitwise repeatability is claimed.

All six native truth captures have **20 ms maximum acquisition gaps**. ROS truth
has whole-capture gaps up to **260 ms** and 0–12 missing records inside common
coverage. Whole canonical gaps reach **364 ms**; moving canonical gaps are about
91 ms. Whole wheel gaps reach **208 ms**, with 23–30 ms maxima from first motion.
These remain separate from F's accepted startup timing limits. All retained
post-alignment estimate samples have native truth support; sparse/featureless
exclude 2/3 pre-alignment canonical samples, explicitly reported. Native truth
support says nothing about complete estimator sensor receipts.

**Checks/preservation.** 14 focused tests passed (8 G1 controls and 6 fixture /
scenario cases). Offline G1 capture regression gives unchanged canonical/wheel
comparisons and bridge-loss accounting. All six launches and truth bridges exit
0, with every launch child cleanly exited and no remaining world/controller
files. Independent `/proc` partition inspection found no G2 process survivors.
Source/dependency and prior G1 evidence fingerprint checks are retained under
`g2/`. No production build/broad suite was repeated for test-only tooling.

`g2/short-results.json` and `.csv` contain the measured matrix and capture hashes;
`repeat-comparison.json`, raw per-case captures/logs, exact serial command script,
executed source snapshots and focused-test record retain reproducibility.
No commit/push/PR/merge occurred. The original documentation closeout was
interrupted; this section completes that record without rerunning the matrix.

**Disposition:** short G2 characterization complete with algorithm/physical-path
limitations deferred by the lead. Continue the separately measured long-duration
baseline and G3 scoring/resources. No mission thresholds or Pi feasibility are
accepted by these short results.

## 2026-12-07 — G2 long baseline and G3 scoring/resource checkpoint

**Authorization/disposition.** The lead directed **“we can go back and improve
the algorithms later, continue with G.”** G2's interrupted short-run record is
now closed out above. One long baseline and G3 quantitative characterization
are complete for review; map/instrumentation coverage remains partial. **Stop
before G4.** Algorithm improvement, D2 tuning, dependency adoption and mission
acceptance thresholds remain deferred/unapproved. Poor accuracy is retained,
not relabeled as acceptable.

### Tools and verification

`long_straight` uses the existing scripted source: three wall seconds stopped,
900 wall seconds forward at 0.15 m/s, then three stopped. The test additionally
requires **at least 900 simulated seconds after observing C&C startup**, and
completion of the whole timed script, under a 1,500 s monotonic wall deadline.
This avoids assuming wall time equals simulation time; any additional tail is
stationary. Geometry is the unchanged rich test corridor and seed 42. Runtime
defaults remain 100 Hz IMU / 0.01 s, 11 Hz LiDAR and original map/filter settings.

`localization_resources.py` passively reads `/proc` once per wall second for the
estimator, Gazebo and recorder separately. CPU is normalized to **100% per one
logical core**, without dividing by the VM's core count. It records process RSS,
kernel VmHWM and raw CPU counters. No debugger, preload, dependency instrumentation
or production diagnostic node is used. Sensor/output header receipt times are
stored without raw cloud payloads or invented timestamps. Profile mode observes
all delivered clock callbacks but retains at most 100 Hz in acquisition time,
plus resets, to reduce recorder memory. Observed/retained counts are explicit.

`score_localization.py` reuses G1's initial alignment and truth coverage. It adds
one-second body-relative SE(3) error, final error/travel, stationary drift,
physical closure coverage, observer receipt/age/freshness, observed real-time
factor and resource summaries. Relative-pose interpolation keeps the inherited
20 ms data-gap bound; unsupported pairs are counted, not fitted or extrapolated.
Freshness preserves the existing **absolute sim-clock age and wall receipt age
of 0.5 s**, and uses wall receipt ordering so delayed output cannot count as
available in hindsight. Negative latest-clock ages are retained separately.
The clock-observation fraction omits periods with no clock callbacks; it is **not
continuous wall-time uptime**, isolated processing latency or a mission policy.

**22 focused tests pass:** prior alignment/fixture controls, long-route input,
Linux counter units/parenthesized names, CPU normalization, world-frame-invariant
relative error preserving scale drift, unsupported pairs, receipt ordering,
negative ages and the existing clock/wall freshness contract. A single short
profiler smoke passed with an exact 20-simulated-second observation gate and all
three process roles. No long-run retries, sweeps or broad upstream/colcon suites.

### One long capture and accuracy

`g3/long-straight-01/` completed **900.000 simulated seconds** after the C&C
observation start. Native truth spans **0.020–904.320 s**; the common initial
alignment is **2.637 s**. Actual measured travel is **130.055402 m**. The
stationary tail is retained. Observed simulation/wall real-time factor is
**0.962656**. Existing ARM64 development VM/container and normal Rover overlay
were used. Actual process maps show the installed stock controller manager and
Gazebo 8.15.0 truth publisher; source/dependency versions/hashes are retained.

| Long-run metric | Canonical localization | Independent wheel |
| --- | --- | --- |
| Recorded / scored pose samples | 9,915 / 9,912 | 45,068 / 45,000 |
| 3D position RMSE | **7.034748 m** | 0.000224 m |
| Maximum / final position error | **14.125695 / 14.123612 m** | 0.001363 / 0.000014 m |
| Final error / scored truth travel | **10.8597%** | 0.0000109% |
| Maximum full orientation error | 0.197093 rad | approximately 0 |
| One-second relative translation RMSE | 0.019619 m | 0.000089 m |
| Supported / candidate one-second pairs | 9,852 / 9,901 | 35,148 / 44,950 |

Final aligned localization error XYZ is **(-3.358214, +0.211279, +13.716930) m**;
component RMSE is (1.790342, 0.127585, 6.801917) m. The actual path stays level.
The error plot preserves full height/pitch behavior and shows accumulated drift;
no clamps, trajectory fitting, filter/rate changes or deletion-box patch were
applied. Finite/fresh-looking output clearly does not establish accuracy.
Wheel performance here is an ideal simulated straight route, not physical encoder
calibration, turning accuracy or authorization for fallback driving.

All retained post-alignment estimate samples have native truth support. Three
canonical and 62 unique wheel samples precede the common alignment. Wheel has
six identical repeated stamps removed from scoring (45,062 unique poses before
alignment filtering); duplicate counts remain visible. Unsupported one-second
RPE pairs are **49 / 9,802** for localization/wheel. These are pairing/data-gap
coverage counts, **not inferred sensor-loss counts**. Raw poses/twists/covariances
are finite and poses normalized. All **9,900 observed** canonical body transforms
match `/odom` pose/stamp, without duplicate body stamps or competing body edges;
15 canonical message stamps lack an observed body transform. Complete TF delivery
is not claimed. Sole `/odom` and downstream command publishers remain correct.

### Timing, observed receipts and limits

Native truth has **45,216 records at 50 Hz, 20 ms maximum gap**. ROS truth has
45,033 records: all match native pose/stamp exactly, but **60** native records
precede ROS coverage and **123** are absent within common coverage. ROS truth's
maximum gap is **740 ms during motion**. Canonical/wheel whole and moving maximum
stamp gaps reach **454 / 721 ms**. Observed IMU/LiDAR header maxima are
**780 / 454 ms**. These **moving** events are additional limitations; F's accepted
startup-only deferral does not establish their acceptability or cause.

The observer received **90,142 IMU** and **9,942 LiDAR** headers. Counts and gaps
describe this subscriber, not native sensor publication or estimator ingestion.
Observed latest-clock-minus-stamp age can be negative (IMU minimum -0.802 s),
showing that observer clock ordering/delivery cannot be treated as isolated
measurement latency. Recorded-clock freshness is **89,805/89,810** localization
observations and **89,809/89,810** wheel observations under existing criteria;
those fractions do not count wall intervals without clock callbacks. All raw
clock and wall receipt gaps/negative-age counts remain in the final score.
899,099 clock callbacks were observed, with 90,001 retained by the documented
capture policy. This deliberate retention is separate from transport loss.

The existing read-only health check passed once at about 250.75 simulated seconds;
that is a point observation, not continuous health or accuracy acceptance.
No publication-side versus subscriber-side timing investigation was reopened.

### Resource characterization and unmeasured coverage

| Process | Mean CPU, one core = 100% | First / last RSS (MiB) | Peak RSS (MiB) |
| --- | --- | --- | --- |
| Point-LIO | **40.926%** | 166.496 / 171.914 | **173.273** |
| Gazebo | 61.175% | 267.613 / 625.859 | 862.457 |
| Recorder | 42.151% | 98.398 / 1,283.852 | 1,284.086 |

Estimator sampling spans **936.264 wall seconds**, with maximum one-second CPU
sample 54.983%. Whole capture RSS linear trend is **4.653 KiB/wall second**;
this includes allocation/startup effects and is not a bounded-memory guarantee.
Recorder trend is about **1.264 MiB/wall second** because raw evidence is retained
in memory. Capture-phase process sampling ends before JSON serialization/offline
scoring, so their memory/CPU peaks are not included. Recorder cost is substantial
and reported separately from estimator cost. Active VM/observer load and source
wall timing are part of these conditions; these are not on-Pi feasibility data.

Map point count, confirmed eviction, estimator backlog and complete callback /
filter input consumption are **unmeasured**: the unchanged public interface has
no counters. The route supplies substantial actual travel, but travel and RSS
cannot prove map eviction. No instrumentation/dependency patch or deferred map
cleanup was adopted to fill those gaps. Accuracy/resource thresholds remain
unselected; G3 is characterization with explicit incomplete coverage.

### Evidence, preservation and next gate

Primary reviewed metrics: `g3/all-scoring-final.json` and `metrics.csv` (six G2
runs plus profiler smoke/long capture). Initial/reviewed scoring outputs are
retained separately; offline freshness semantics were corrected to match the
existing health contract, without rerunning or changing captured inputs.
`long-position-error.png` and `long-resources.png` have reproducible plot scripts.
Source snapshots/hashes, scored-input hashes, full raw records, versions,
loaded-library maps and negative/unmatched coverage are retained in `g3/`.

Both profiler smoke and long launch/bridge exit **0**, every launch child exits
cleanly, no temporary world/controller files remain, and an independent process
scan finds no G simulation survivors. Existing **85** source/config/dependency/
test fingerprints and **107** G1 evidence files remain unchanged. Syntax and
`git diff --check` pass. No commit, push, PR, merge or production change occurred.

**G2 duration coverage complete; G3 baseline checkpoint ready for review with
the limitations above. STOP before G4 recording/replay.** Preserve the lead's
algorithm deferral and the newly measured moving gaps; future fixes, dependency
instrumentation, mission thresholds and Pi acceptance remain separate decisions.

## December 7 — Component G4 selective rosbag2 and fresh-estimator replay

The lead's **“continue”** authorized G4 after the G3 checkpoint. Algorithm
improvements remain deferred. This stage adds opt-in test recording/replay and
focused controls; no production defaults, interfaces, nodes or dependency
patches changed. G4 began on clean `localization` HEAD `6c749b8` (`Feat more long
term testing and error reporting`). Runtime is the existing ARM64 Jazzy container
on the development VM, not Raspberry Pi acceptance.

### Recording and replay boundary

`verify_localization_truth.py --record-bag` opens a selective rosbag2 SQLite
writer before simulation. Raw subscriptions preserve original CDR bytes, sensor
headers, cloud fields and point bytes. Topics are IMU, LiDAR, clock, static and
dynamic TF, canonical/enriched/legacy native outputs, independent wheel odometry,
truth, both command topics and robot description. The current baseline has no
converted-cloud topic to record. Bag timestamps are **system receipt time**,
separate from unchanged acquisition headers. `bag-recording.json` saves actual
source endpoint/recorder QoS, effective estimator/body parameters, platform and
package versions, dependency commit, configuration/source snapshots and bag
hashes. Source snapshots, expanded URDF, actual temporary world, scene/seed and
motion YAML accompany the capture. Large evidence stays Git-ignored under
`Rover/artifacts/localization/g4/`.

One rich-scene seed-42 `smoke` capture (stationary/forward/turn/settling) passed
existing functional checks: **18.25 s** received-clock span and **0.598385 m**
actual native-truth travel. The bag is **15.878 MiB** and contains:

| Stream | Bag messages |
| --- | ---: |
| IMU / LiDAR | 1,771 / 201 |
| Clock / static TF / dynamic TF | 17,428 / 2 / 504 |
| Canonical / enriched native / legacy native odometry | 172 / 154 / 154 |
| Wheel / bridged truth | 885 / 841 |
| Source requests / gateway commands | 322 / 321 |
| Robot description | 1 |

Recorder counts equal an independent bag read, and all stored-file hashes match.
IMU acquisition spans **0.002–18.240 s**, with a **270 ms** maximum recorded gap;
clouds span **0.002–18.182 s**, with maximum **91 ms** gap. These are bag records,
not complete native sensor acquisition or proven live estimator receipts. The
recorder adds load. Different independent subscribers can observe different
counts; canonical/native recording counts do not prove converter fabrication
or estimator ingestion. All raw records remain available.

`verify_localization_replay.py` starts the **current normal installed** Point-LIO
and body converter directly, with saved effective parameters and exact parameter
read-back. There is no Gazebo, driver, C&C source or bridge in the replay. Only
original IMU/cloud messages are published, once each, in acquisition-stamp order
(IMU before cloud ties); original per-topic regressions/duplicates fail before
sorting. One generated `/clock` advances to original sensor acquisition values
and holds after the final input. The full recorded clock stream remains saved;
its original wall receipt schedule is not reproduced. Recorded outputs, commands,
truth and dynamic TF remain offline. Native TF stays isolated. Necessary static
sensor chains are selected from the saved URDF and checked against recorded
transforms, including `base_link -> lidar_stand -> lidar_link`. The fresh body
converter owns `odom -> camera_init` and canonical `odom -> base_link`.

Replay uses original SensorDataQoS, one input/clock publisher, quarter-speed
pacing, monotonic deadlines and managed cleanup. No catch-up burst, synthetic
sensor sample, resend or restamping fills gaps. Bag metadata leaves offered QoS
empty; the helper uses explicit profiles, with actual source and recorder QoS
saved alongside the bag. **Do not replay every recorded topic into an active
estimator namespace.** Use the selective helper in the test README.

### Input proof and output characterization

The old D2 diagnostic binary lacks the current enriched-output baseline and was
not used. GDB runs the unchanged installed estimator and reads its existing
`scan_count`, `publish_count`, `last_timestamp_lidar` and `last_timestamp_imu`
once after drain; no breakpoint, dependency patch or debugger state write is
introduced. Counters increment at callback entry before rejection checks. The
pinned source was audited: timestamp rejection is logged, and IMU-counter
decrements occur only in debug cloud publishing, disabled in both saved/read-back
parameters. Exact counts, final stamps, no logged rejection, a sole input
publisher and the independent observer's exact ordered sensor-field identity
establish **aggregate native callback delivery**. This is not a per-input receipt
barrier, individual IMU integration proof or live throughput measurement.

The fresh replay took **81.829 wall seconds** to publish the dataset. Results:

- **1,771 IMU / 201 cloud callbacks**, exactly the bag counts; final native input
  stamps agree with the originals within the native floating-time conversion.
  Independent observer matches every sensor field and point byte in order.
- **190 enriched and 190 canonical outputs**, finite normalized poses, expected
  frames, finite twist/covariance. Every observed canonical output has one exact
  body TF match, no duplicate body stamp or competing canonical authority.
- Output spans **0.546–18.181999999 s**. Six clouds precede the first output;
  five cloud stamps within the output interval have no output:
  **1.546, 1.637, 1.728, 4.000 and 4.091 s**. Maximum output gap is **364 ms**;
  final recorded cloud has a native/canonical output (1 ns native conversion
  allowance). Callback delivery does not imply a pose for every cloud. No
  missing output was invented, resent or excluded from the coverage report.

One common alignment time is **2.637 s**, using the established single initial
SE(3) alignment and 20 ms truth interpolation bound; no trajectory fit. The
first 20 replay outputs precede common live coverage. All 170 remaining replay
outputs have supported live and native-truth comparison; live has 172 supported
samples. Measurements are:

| Comparison | Position RMSE | Maximum | Final | Maximum full orientation error |
| --- | ---: | ---: | ---: | ---: |
| Replay vs recorded live canonical | 0.001992 m | 0.005173 m | 0.003604 m | 0.001458 rad |
| Replay vs native truth | 0.010492 m | 0.019620 m | 0.012434 m | 0.002062 rad |
| Recorded live canonical vs native truth | 0.011060 m | 0.019862 m | 0.014442 m | 0.001346 rad |

This demonstrates similar short-run behavior with quantified differences,
not bitwise repeatability or approval of a new accuracy/replay tolerance. Live
startup gating and subscriber delivery differ from fresh replay of all captured
inputs. Do not attribute differences to a particular estimator algorithm without
further evidence. Long G3 drift and sparse/featureless limitations remain open.

### Checks, retained failures and next gate

Initial replay `replay-smoke-01` stopped during prelaunch validation because the
new helper assumed a direct body-to-LiDAR edge. The saved model actually has an
intermediate stand. No estimator child was started. The correction derives the
full fixed sensor chain from the saved authoritative URDF and verifies each
recorded translation/rotation. The failed log is retained; `replay-smoke-02` is
the single executed replay. Later source refinements add explicit provenance,
coverage reporting and negative controls; saved-data review verifies those
assertions without repeating the simulation/replay.

**27 focused pytest checks passed**: existing alignment/scenario controls plus
G4 original-order/tie handling, invalid/duplicate stamp rejection, missing sensor,
intermediate mount/invalid movable chain, sensor payload/covariance identity,
and native receipt gate negative controls (missing/ambiguous counters, lost
input, timestamp rejection and wrong final stamp). Syntax and `git diff --check`
pass. No C++ build, broad suite or GUI rerun was needed for these test-only Python
additions. Record launch/bridge exit **0/0**, all children/temp files clean;
replay debugger/estimator and converter exit **0/0**, with no surviving children.
An independent process scan finds no localization/Gazebo/bridge survivors.
All **85** prior production/config/dependency fingerprints remain unchanged.

Reproduce commands are in `Rover/tests/localization/README.md`. Primary evidence:
`g4/record-smoke-01/` (bag, metadata, raw capture/model/world/config),
`g4/replay-smoke-02/` (input identity sequence, native debugger log, parameters,
canonical/native/TF capture, original measurements), `reviewed-analysis.json`,
`metrics.csv`, `analyze_record_replay.py`, `focused-tests.txt`, `preservation.json`
and `post-run-processes.txt`. Original measurements and failed driver log are
retained; final-source hashes distinguish later test/report refinements.

**G4 checkpoint ready for review; STOP before G5 faults.** Complete live capture,
per-sample filter integration, live throughput, mission accuracy/resource limits
and Pi feasibility remain unaccepted. No tuning, dependency adoption, commit,
push, PR or merge occurred.

## December 7 — Component G5 bounded faults and accelerated-input stress

The lead's next **“continue”** authorized G5 after the G4 checkpoint. The scope
remains characterization with deferred algorithm improvements. G5 began on
`localization` HEAD `6c749b8`, preserving all uncommitted G4 work in `g5/before/`
and `before-sha256.json`. All additions are opt-in test tooling; normal launch,
sensor/filter/map/controller settings, interfaces and dependency patch stack
remain unchanged. Runtime is the existing ARM64 development VM/container,
not a Raspberry Pi or physical-driver acceptance test.

### Existing coverage reused

E2 already records eight zero-command live failure/lifecycle cases: missing IMU
or LiDAR, IMU/LiDAR bridge exit, estimator/converter exit, pause/resume and clock
rewind. Missing inputs prevent gated startup; failed streams/outputs become
unavailable while independent healthy streams continue. The rewind test retains
the IMU/wheel continuity failure and requires full bringup restart. F's startup
limitations and G3's later moving gaps remain unresolved. Those simulation
cases were not repeated merely to duplicate evidence.

The existing body executable malformed-output/freshness/reset tests were freshly
run with the **normal installed executable explicitly provided**, so they did
not skip. Together with existing startup and G4 input-identity/receipt controls,
**31 pytest checks pass in 8.26 s**. This covers both mounts, malformed enriched
pose/twist/covariance/frame, stale/future/duplicate/regressing stamps, invalid
configuration, no fabricated republishing, backward-clock latch, startup health
and strict callback-receipt negative controls. It does not fuzz every malformed
raw sensor payload or implement recovery/fallback.

### New live input faults

`verify_localization_truth.py --fault ... --scenario stationary` reuses the
tracked rich-scene/headless/native-truth harness and existing scripted C&C.
The existing observer forwards original raw sensors into **test-only**
`/g5/imu` and `/g5/lidar`; standard launch arguments select those private inputs
for Point-LIO/startup checks. Original `/imu/data`, `/lidar/points`, clock and
wheel feedback remain independent. No new runtime node or production topic is
introduced. Every recorded command is **zero**; continued stream availability
is not authorization for autonomous motion during localization loss.

One fault begins a wall second after normal startup and lasts three wall
seconds. The four serial cases use fresh domains **215–218**, rich scene and
seed 42. The test observer records actual fault wall/clock boundaries, raw and
injected headers/receipts/validity, process states, actions, and 10 Hz passive
readiness using the **existing** eight-increasing-valid-sample / 0.5 s ROS-age
and wall-age criteria. These observations are test-only and add no continuous
mission supervisor. On-demand existing health runs during each fault with a
1.2 wall-second deadline and returns **1, localization unavailable**.

| Fault | Injection | Raw IMUs / clouds / wheel messages during fault | Stable fault readiness |
| --- | --- | ---: | --- |
| `drop_imu` | Drop 295 forwarded IMUs; raw IMU unchanged | 295 / 33 / 147 | 23 observations: input IMU/native/canonical unavailable; healthy raw sensors/wheel ready |
| `delay_lidar` | Release 23 original clouds at exactly 0.750 s acquisition age; flush 8 remaining originals in order when fault ends | 288 / 31 / 144 | 23 observations: delayed cloud/native/canonical readiness unavailable; raw sensors/IMU/wheel ready |
| `bad_imu_frame` | Change only frame ID in 285 forwarded copies | 285 / 32 / 143 | 22 observations: invalid input IMU, but native/canonical output remains ready in all 22 |
| `bad_lidar_frame` | Change only frame ID in 31 forwarded copies | 291 / 31 / 145 | 23 observations: invalid input cloud, but native/canonical output remains ready in all 23 |

Stable observations start 0.75 wall seconds after fault onset. All raw IMU,
raw cloud and wheel streams are ready in every such observation. Both estimator
and converter remain alive. Actual fault spans are **2.853–2.957 simulated
seconds** / approximately **3 wall seconds**, not assumed equal. Delayed
originals are never restamped/resynthesized; the end flush is an intentional
backlog burst recorded separately. These are input-fault actions, not a claim
of complete native live callback ingestion or normal replay pacing.

**Unavailable freshness is distinct from no messages.** During the whole delay
window 24 enriched estimates and one canonical estimate are observed; the latter
occurs before the stable interval. Their existence does not make the delayed
stream current. The 23 stable observations have zero native/canonical readiness.
The drop window has no native/canonical messages. Readiness and valid output
resume after fault removal in every case, with **43–50** post-fault canonical-ready
observations. This is observed behavior, not an approved automatic recovery or
permission to keep driving. The fault tool changes future result labels to
`CHARACTERIZED_INPUT_FAULT`; retained original runtime results used the inherited
functional-scenario label for truth/authority/cleanup assertions only.

**Wrong-frame inputs expose a remaining health boundary.** The existing sensor
validator rejects the injected frame, and each on-demand health command fails.
Point-LIO nevertheless continues processing the finite values and the body
converter continues publishing fresh valid-structure odometry/TF. The converter
validates enriched output semantics, not upstream raw input health, and startup
checking is one-shot. Fresh estimates therefore do not establish valid input
frames or overall localization readiness. No continuous supervisor, output gate,
command stop, fallback or restart policy was added. In the short wrong-LiDAR
health command, sensor-frame rejection is explicit and TF discovery is also
pending at timeout; the passive observer and full-run TF audit retain their
separate evidence. No single health-check exit is treated as a complete cause
or estimator-accuracy diagnosis.

### Bounded accelerated replay

G4's strict default replay behavior remains: exact delivery/final-cloud drain
are required. An explicit **`--characterize-overload`** mode permits requested
speed >1 up to 10, removes the normal 3 ms clock-delivery allowance and reports
shortfalls/output gaps rather than asserting complete delivery. Sensor payloads,
stamps/order, SensorDataQoS, one clock, isolated native TF and selective inputs
are preserved. There is no resend/restamping, Gazebo, driver or command source.
The same unchanged normal estimator binary runs under the existing one-time
GDB counter read after a two-wall-second drain.

One run in domain **219** requests 10x on the original G4 bag. Actual publication
of **18.238 acquisition seconds** takes **5.259452 wall seconds**: **3.467661x**,
not 10x. Results are:

- Observer: exact ordered fields/point bytes for **1,771 IMUs / 201 clouds**.
- Native callback counters: **1,753 IMUs / 201 clouds**. **18 IMUs are missing
  at the estimator callback boundary**, despite complete observer delivery.
  There is no logged timestamp rejection. Aggregate counters do not identify
  which IMUs were lost or prove each accepted IMU's filter integration.
- Output: **190 enriched / 190 canonical estimates**, **190 exact body TF
  matches**, final recorded cloud drained. The same six pre-first-output clouds
  and five later output omissions from the G4 bag remain explicitly counted.
  Similar output coverage does not erase the 18-callback loss.
- Canonical receipt age against the **latest published replay clock** is
  **0.005–0.110 s**; none exceeds the inherited half-second health age bound.
  This is not the converter's internal clock receipt or isolated processing
  latency, and says nothing about periods without output. Apparently fresh
  output and complete observer receipt do not prove complete ingestion.
- Estimator CPU averaged **48.485% of one logical core**, including drain;
  process RSS after drain is **164.586 MiB**. This short VM stress does not
  establish hardware saturation, a capacity limit, a specific CPU/DDS/scheduling
  loss cause, map size or Pi feasibility. Debugger/observer overhead is present.

The run is **`CHARACTERIZED_OVERLOAD`**, not a complete-replay pass. Its missing
callbacks are retained as a measured negative outcome. No more aggressive sweep
or timing root-cause investigation was started.

### Evidence, preservation and next gate

All four live runs pass their targeted injection, source-independence, expected
on-demand unavailability, finite pose/TF authority and cleanup assertions. That
is characterization, not a claim that production output is suppressed for every
bad sensor input. All live launch/bridge exits are **0/0**, no launched children
or temporary world/controller files survive. Stress debugger/estimator and body
converter exit **0/0**; independent process scan is empty. All **85** prior
production/config/dependency fingerprints remain unchanged. Python syntax and
`git diff --check` pass. No C++/dependency code changed, so no rebuild/broad suite
was repeated during G5; G6's final verification/report remains a separate stage.

Evidence under `Rover/artifacts/localization/g5/`: four live run directories
with full captures/model/world/logs, fault journals/readiness/actions/health logs;
`overload-replay/` with original input identity, runtime source snapshots,
parameters, native counter log, output/TF capture and measurements;
`focused-existing-tests.txt`; independently generated `summary.json`,
`live-faults.csv`, `analyze_faults.py`, `scored-input-sha256.json`;
starting/executed/final source fingerprints and `post-run-processes.txt`.
Commands and test-only semantics are in the tracked localization test README.

**G5 checkpoint ready for review; STOP before G6 final reporting/acceptance.**
Wrong-frame output gating, complete ingestion under stress, timing, calibrated
accuracy/covariance, mission thresholds, physical stale encoders, automatic
fallback/recovery and Pi feasibility remain unaccepted. No algorithm tuning,
dependency adoption, commit, push, PR or merge occurred.

## December 7 — Component G6 final reporting and review package

The lead's **“cotinue”** authorized G6 after G5. G6 began on clean `localization`
HEAD `1b39cdf` (`Add testing for localization`), which includes preceding G work.
The [standalone final report](localization_component_g_report.md) consolidates
G1–G5 outcomes, commands, platform/configuration/dependency provenance, scenario
metrics, plots and unresolved acceptance criteria. **Reporting is prepared for
final review; mission/hardware acceptance and a green regression checkpoint
are not established.** No algorithm tuning or production change occurred.

### Offline deliverables

Tracked `Rover/tests/localization/report_localization.py` validates G3's scored
input hashes, G4 reviewed-input and bag hashes, and G5 scored-input hashes before
using the retained results. It does not rerun simulations, invent samples or
change existing scores. It generates:

- `g6/report-final/report.json`: reviewed full metrics, 16 scenario/stream rows,
  replay/fault evidence, fresh check outcomes, open criteria and source hashes.
- `scenario-metrics.csv`: full 3D RMSE/max/final, heading/orientation, relative
  error, actual travel, stationary/closure coverage, valid/paired/unmatched
  fractions, gaps, sampled freshness, CPU/RSS and real-time factor.
- `replay-comparison.csv`: G4 replay/live/truth measurements with supported counts.
- `short-trajectories.png`: six short XY projections with equal axis units,
  separate panel scales and explicit full-3D/received-sample caveats.
- `long-trajectories.png`: XY and XZ views of the 900-sim-second / 130.055 m
  trajectory, showing long height drift. Existing G3 time-error/resource figures
  remain linked rather than duplicated or resimulated.

Initial `g6/report/` is retained; short-panel labels were improved after image
inspection by using clear XY projections, then final offline outputs were
rendered once into `report-final/`. This changes visualization only; full 3D
errors are unchanged. Both final figures were visually checked. Output/source
hashes accompany the machine products. Raw artifacts remain ignored and a
source-only clone does not include the measured dataset. Exact regeneration
requires those retained captures/check files and a fresh output directory.

### Fresh required checks

Normal `/opt/ros/jazzy/setup.bash` and Rover overlay were explicitly sourced;
no experimental overlay/preload was enabled. Existing C++17 and
`-D_GLIBCXX_ASSERTIONS` settings were preserved. Build discovery stayed scoped to
`Rover/src`, finding only Point-LIO, rover_control and rover_localization.
Actual command arrays/cwd, versions/platform/environment, exits and durations
are retained in `g6/checks.json` and driver logs.

| Check | Measured result |
| --- | --- |
| `colcon build --base-paths src --executor sequential --symlink-install` with existing C++17/assertions flags | **3 packages finished, exit 0**, 1.052 wall s including driver overhead |
| `colcon test --base-paths src --executor sequential --return-code-on-test-failure` | **Exit 1**, 132.214 wall s; one unique C&C logging assertion failure |
| `colcon test-result --verbose` | **66 reported tests, 0 errors, 2 failure entries, 0 skips**, exit 1; entries are the case plus its CTest wrapper |
| Remaining sensor/localization pytest | **94 passed, 11 expected opt-in lifecycle skips**, exit 0; 0.63 s pytest-reported |
| One unchanged diagnostic gateway-case rerun | **1 passed**, 11.56 s pytest-reported; original full suite remains failed |
| Syntax, whitespace, evidence/source preservation | Pass; all **85** prior production/config/dependency fingerprints unchanged |

The separate pytest selection includes sensor/config/model/calibration/startup,
truth alignment, scenarios, scoring/resources and bag controls. C&C transport,
body executable and patch-helper suites were already exercised through colcon,
so those were not redundantly rerun by that separate selection. The 11 skipped
Gazebo lifecycle cases are explicit opt-in cases with prior E/F evidence; they
are not fresh G6 runtime passes. No new GUI interaction or long simulation was
needed for the report tool. Wrapper counts must not be added as independent
unique tests.

`test_gateway_event_logs` expected **one** `Decelerating to zero (source timeout)`
event and observed **two**. Its original XML assertion and wrapper failure are
preserved in copied `g6/colcon-results/`, initial result copies and full colcon
logs. One targeted diagnostic rerun used the same test/configuration and only
captured the child's `communicate()` output after shutdown; it passed with full
output saved in `gateway-recheck-child-0.log`. No gateway source/test assertion
was changed or weakened, no cause was established, and the full suite was not
repeated to obtain green results. This is an **unresolved regression observation**,
not a proven timing explanation or fixed issue. The test-result files continue
to retain the original failure.

### Preservation and final disposition

Installed Point-LIO remains pinned to
`a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`; the normal binary hash remains
`f640049fcdba84effad590898686e4694a747501b01941f99173c28edc63a695`, matching G4/G5.
`final-runtime-provenance.json` saves all three installed executable hashes and
actual ARM64 platform. Final independent process inspection finds no managed
estimator, converter, gateway, source, console, Gazebo or bridge survivors.
Final source/output manifests and the checkpoint README retain provenance and
commands; documentation handoffs now point to this report.

**STOP for final review.** G's characterization/reporting package is prepared,
but final acceptance remains unresolved: the initial C&C regression, mission
accuracy/resource thresholds, sparse and long-run drift, actual closed-path
coverage, map count/confirmed eviction/backlog, complete live/stress ingestion,
continuous health/output/command policy, later delivery gaps, calibrated physical
covariance/encoder-slip behavior and Pi/outdoor performance. D2 sampling/tuning
and unadopted map/controller experiments remain deferred. No arbitrary tolerance
was selected, no fallback/navigation/fusion/mission architecture started, and no
commit, push, PR or merge occurred.
