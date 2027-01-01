# Rover localization and odometry

The localization stack estimates motion in a local `odom` frame. Navigation
uses the body pose and velocity to follow a route relative to the deployment
pose. The [configuration guide](../../Rover/config/localization/README.md)
covers startup, dependency versions and output contracts.

## Sensor inputs and estimation

The rover uses a dedicated IMU and a LiDAR. The simulation bridges publish
`/imu/data` and `/lidar/points`. The IMU provides angular velocity and linear
acceleration including gravity. The LiDAR publishes instantaneous point
clouds without per-point acquisition times. The estimator preserves the
original measurement times. The physical sensor pattern and clock
synchronization still need validation.

Point-LIO couples the two streams for state and bias estimation, geometric
matching and local mapping. The simulated IMU runs at 100 Hz, with a 0.01 s
integration setting. The simulated LiDAR runs at 11 Hz. The robot model
defines sensor extrinsics and the IMU-to-body transform. Physical mounts
will need measured calibration.

## Pose and transform ownership

The estimator exports IMU-frame odometry on `/localization/imu_odometry`.
The body converter transforms the pose, twist and covariance to the rover
body and publishes `/odom` and `odom -> base_link` at the original acquisition
stamp. It is the sole owner of that transform during localization. The
covariance is model-based and needs empirical calibration.

The drivetrain controller derives independent wheel odometry from measured
joint positions. Localization disables the controller's competing odometry
transform. Wheel odometry remains available for comparison. If future fusion
combines wheel and LiDAR-inertial estimates, it must account for correlated
inputs and avoid counting the same IMU data twice.

## Operating limits and future work

The estimator's local geometry supports state estimation. The mission's
terrain map is built offline from recorded observations. Global correction,
loop closure, automatic estimator switching and recovery policies remain
future work.

The [Component G review](localization_component_g_report.md) records the
simulation results. The long straight baseline reached 14.124 m final
position error, dominated by vertical drift. Feature-poor terrain limits
observability and 100 Hz simulation can miss short acceleration pulses.
Startup readiness and fresh data alone cannot establish trajectory accuracy.

Simulation truth is reserved for independent evaluation. The validation
suite compares time-aligned estimates after initial pose alignment, retaining
missing samples and coverage gaps. Hardware work still requires accuracy
limits, physical calibration, timing checks and onboard resource measurements.
