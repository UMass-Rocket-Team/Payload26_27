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

