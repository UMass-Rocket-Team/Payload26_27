# Point-LIO dependency and configuration (D1)

This is a validation baseline, not integrated localization bringup. D3 owns
startup/readiness; E owns canonical `/odom` and TF. Standalone C&C is unchanged.

## Reproduce the dependency

Rebuild the repository Dev Container after pulling the Dockerfile change. It
installs `pcl_ros`, `pcl_conversions`, Eigen, Python development headers and
NumPy through Ubuntu/ROS packages; no private PCL overlay is needed. The full
installed package list is `/usr/local/share/rover/dependencies.tsv`.

Inside the container, from `Rover/`:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p src/external
vcs import src/external < rover.repos
bash scripts/localization/apply_point_lio_patches.sh
rosdep update --rosdistro jazzy
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --base-paths src \
  --executor sequential --symlink-install \
  --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS
source install/setup.bash
colcon test --base-paths src --return-code-on-test-failure
colcon test-result --verbose
```

The single compiler job limits memory pressure on the development VM. Bounds
assertions preserve the checked validation build. `--base-paths src` prevents
colcon from discovering forensic overlays under `artifacts/`.

`rover.repos` pins dfloreaa Point-LIO at
`a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`. The patch helper checks the actual Git
root and exact revision, checks both patches before applying, and verifies the
result against a temporary index. Repeating it is safe. It refuses staged,
partial, or unrelated tracked vendor source edits; it never resets a checkout.
Only the three tracked outputs that upstream rewrites (`Log/pos_log.txt`,
`Log/mat_out.txt`, `Log/imu_pbp.txt`) are excluded from working-tree comparisons
and preserved untouched.
Inspect and preserve those edits before using a separate clean checkout.

Patch 0001 fixes sensor QoS, nonfinite XYZ ingestion and vector sizing. Patch
0002 rejects LiDAR timestamps that regress within the same second. Imported
sources and generated outputs remain ignored. The upstream root license and
package metadata disagree (GPLv2 text versus BSD metadata); resolve this before
distribution. See the B1 record in `docs/rover_docs/localization_validation.md`.

## Parameter composition

Apply `point_lio.yaml`, then `point_lio_sim.yaml`, then the dictionary returned
by `point_lio_extrinsic_parameters(expanded_robot_description)` in
`Rover/launch/localization/calibration.py`. The model must include both sensors.
No extrinsic translation or rotation is duplicated in these YAML files.
The future D3 launch must perform this composition before starting Point-LIO;
running either YAML by itself silently uses upstream identity extrinsics.

The shared file selects the dedicated `/imu/data` and raw `/lidar/points`, the
Unitree parser, stationary initialization, fixed extrinsics and IMU-input mode.
Gyro input is rad/s. `acc_norm=9.81` gives unity gain for m/s² specific force.
The selected mode uses acquisition-stamp differences for propagation. The
simulation file uses `/clock`, zero IMU lag, the world's −9.8 m/s² gravity and
the stock 100 Hz IMU/11-ring LiDAR settings. Update `imu_time_inte` and
`scan_line` with sensor configuration when exercising other rates/layouts.

The estimator subtracts `common.time_lag_imu_to_lidar` (seconds) from incoming
IMU time. Preserve acquisition stamps. Gazebo clouds are simultaneous snapshots
without `time`; this path relies on the verified PCL 1.14.0 zero-offset fallback
and emits a missing-field warning. Reverify if PCL or Point-LIO changes. Never
fabricate sequential offsets; real hardware offsets must remain intact.

The lead approved C's provisional D1 process covariance values: gyro 0.01,
acceleration 0.1, both bias terms 0.0001, LiDAR measurement covariance 0.01.
Point-LIO ignores ROS IMU covariance. These filter settings are separate from
the zero injected simulation noise and are not hardware calibration.

The 200 m cube, 0.5 m scan/map voxels, 20 m range, 0.5 m blind distance and
plane threshold 0.1 retain the C diagnostic baseline. They are not D2 tuning
decisions or proven resource bounds. Unitree preprocessing does not use the
`point_filter_num` setting. Native high-rate odometry, optional clouds, path,
PCD saving and runtime pose logging are disabled. Upstream still opens debug
files under its source `Log/` directory and writes some data independently of
the logging flag; assess this in D2 before sustained operation.

Hardware drivers, timing, noise, limits and mounting still require their own
configuration and validation. There is intentionally no ready-to-use physical
hardware profile. Native output is `/aft_mapped_to_init` with upstream frames;
do not rename it to `/odom` or connect native TF to the rover tree before E.
