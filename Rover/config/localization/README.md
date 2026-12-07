# Point-LIO dependency, configuration and startup

The D1 estimator baseline now has gated startup and canonical body `/odom`
through Component E's C++ converter. Localization owns `odom -> base_link`.
Standalone viewing and C&C retain their existing entry points and defaults.

## Start localization in simulation

Inside the built Dev Container, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
ros2 launch Rover/launch/localization_sim_launch.py
```

This starts the existing simulator with both sensors, activates the existing
controllers, waits for sensor/TF readiness, starts Point-LIO and waits for
initialized canonical output and matching TF before starting keyboard C&C. For the existing
scripted source, add `input_mode:=scripted script_path:=/absolute/path/motion.yaml`.
Run one localization launch at a time. Press Ctrl+C to stop its children, then
rerun the same command for a fresh simulation and estimator epoch.

The lead selected **100 Hz** for continued integration. `imu.yaml` remains
100 Hz, `mapping.imu_time_inte` is derived as 0.01 s, and the 1,000 Hz experiments
remain test-only. No claim of measured Pi overload or 15-minute accuracy follows
from this selection. The simulation's missed acceleration pulses and remaining
orientation/position errors are recorded limitations, with further D2 tuning
deferred by the lead. The default flat world is unchanged and has limited
translation observability; startup readiness does not certify motion accuracy.

`launch/localization/point_lio.launch.py` is the shared estimator launch. It
starts no simulator or drivers; external raw sensor and robot TF sources must
already be running. For those existing simulated sources, invoke it with
`use_sim_time:=true`. Its default `false` supports a wall-clock acquisition
domain, but physical driver/configuration/calibration acceptance remains future
work. The launch expands the same authoritative sensor configs and model as
simulation, derives fixed extrinsics and IMU-to-base geometry, and checks both
against live sensor/body TF.
Rate and scan-line parameters follow those sensor configs. Shared/simulation
parameter files, input topics and optional debug clouds are configurable.
The existing 200 m production cube and provisional filter covariances are retained.

Readiness is a **one-shot startup gate**: eight consecutive valid increasing
messages per required stream, latest acquisition and wall-receipt age within
`max_sensor_age` (default 0.5 s), matching sensor/body TF, and finite normalized
canonical poses/twist with valid covariance and matching `odom -> base_link` TF
after Point-LIO's own IMU/map initialization. The deadline is monotonic
wall time (`startup_timeout`, default 60 s), including while Gazebo is paused.
Pose validity imposes no pitch/roll limit. These configurable startup criteria
are not mission accuracy thresholds or proof of complete estimator ingestion.

An on-demand check returns 0 when the observation passes and 1 when unavailable:

```bash
python3 Rover/scripts/checks/check_localization.py --timeout 5
```

Add `--phase sensors` to check raw sensors/TF without requiring an estimator.
The simulation wrapper opts into `shutdown_on_sensor_exit:=false`: losing one
sensor bridge leaves Gazebo, `/clock` and the healthy bridge running, and logs
localization as unavailable. The standalone view launch retains its original
whole-launch shutdown policy. Startup failures leave the command source gated;
ROS launch's own exit code is not a health signal, so inspect the check's exit
and PASS/FAIL messages. After startup there is no continuous supervisor,
automatic command-stop policy, recovery or estimator switching. Clock reset
requires restarting the full bringup: a time-only reset paused IMU publication
in the observation window while native Point-LIO rejected new earlier-stamped
clouds. Use Ctrl+C and rerun this bringup for fresh sensor and estimator epochs.
Pausing and resuming the same clock epoch is supported.

## Body odometry and TF contract

For visual review in the current development checkout, a test-only demo is
prepared under ignored `Rover/artifacts/localization/manual-review/`. From a
graphical Dev Container terminal at the repository root, after closing earlier
simulations:

```bash
bash Rover/artifacts/localization/manual-review/start_demo.sh
```

It reuses the tested landmark corridor in a temporary world and opens real
Gazebo, RViz and the existing pygame controls. The production world and 100 Hz
settings are unchanged. Wait for localization/controller readiness, then focus
the pygame window: W/S move forward/reverse, A/D turn, release to stop. Drive
forward briefly, stop, turn, then drive forward again. Compare actual motion in
Gazebo with the rover/green odometry arrows in RViz; registered landmark points
should remain approximately stationary as the rover moves. Green arrows show
the estimate, not ground truth. Ctrl+C in the launch terminal stops the demo.
Use a full restart after time reset. This is a manual qualitative check, not a
numerical accuracy measurement. The preset/launch were parsed and inspected;
the lead reported successful visual verification on December 4, 2026. The demo
depends on retained ignored test fixtures and is not a clean-clone entry point.

`rover_localization/body_odometry` is a small C++ output converter. The shared
launch enables Point-LIO's reviewed output patch 0003 and passes the model-derived
`imu_T_base` transform to the converter. The standard output is:

| Interface | Meaning |
|---|---|
| `/odom`, `nav_msgs/msg/Odometry` | Full 3D body pose in `odom`, linear/angular velocity in `base_link`; native estimate stamp preserved exactly. |
| `odom -> base_link` | Converter alone broadcasts this transform, once per accepted estimate; identical pose and stamp to `/odom`. |
| `odom -> camera_init` | Fixed identity relation: `odom` adopts Point-LIO's local gravity-aligned reference, without forcing initial body pitch/roll to zero. |
| `/localization/imu_odometry` | Private converter input: IMU pose, IMU-axis velocity and bias-corrected held gyro, with active-filter/model uncertainty. |
| `/aft_mapped_to_init` | Original native diagnostic output, retaining its mixed velocity axes and unpopulated covariance. Use canonical `/odom` downstream. |
| `/localization/native_tf` | Native `camera_init -> aft_mapped` diagnostic TF, isolated from `/tf` by launch remapping. |
| `/diff_drive_controller/odom` | Independent feedback-based wheel odometry, `wheel_odom` / `base_link` in localization mode, with **no wheel TF**. Standalone C&C retains `odom` / `base_link` and its original TF. |

The converter composes the full mounting transform, rotates velocity and applies
the turning lever arm. Pose and twist covariance include rotation, translation
and their cross terms. No pitch clamp, smoothing, interpolation or pose timer is
used. Invalid poses, frames, covariance, duplicate/regressing stamps, estimates
older than 0.5 s, and estimates more than 0.05 s ahead of the clock are rejected.
A backward clock jump latches output unavailable until the converter restarts,
even if the jump occurs while its input is stopped. Use a **full bringup restart**
after simulation reset because the sensor/Point-LIO epochs also need restarting.

Patch 0003 leaves estimator state updates and the legacy native topic unchanged.
It exports active input-filter pose covariance in fixed world angular-error axes,
rotates velocity into IMU axes, and subtracts estimated gyro bias from the held
raw gyro. Twist covariance uses a conservative first-order `2(A+B)` bound from
state uncertainty and configured gyro variance, allowing unknown correlation
between the gyro sample and state error. This follows the existing input filter's
`Q * dt^2` noise model. The covariance is **model-based and provisional**, not an
empirically calibrated accuracy guarantee or a limit on actual pitch. An angular
sample older than two configured IMU periods is withheld from enriched output;
no fresh canonical estimate is invented for that scan. Recorded live testing
observed one such withheld estimate in the rotated-mount run.

The simulation wrapper derives a temporary controller configuration from the
single authoritative drivetrain YAML, changing only `enable_odom_tf=false` and
`odom_frame_id=wheel_odom`. It cleans up that file on simulator exit. No drivetrain
configuration/model default is changed. The controller may still advertise a
`/tf` publisher handle while emitting no transforms; authority checks inspect
actual edges as well as parameters and endpoints.

`debug_clouds:=true` enables world clouds in `camera_init`, connected by the fixed
transform above. Native body debug clouds remain disabled because their literal
`body` frame is not the rover's canonical body frame. PCD saving stays disabled.
No `map` frame, global correction, source fusion, automatic fallback or continuous
mission policy is added. Physical calibration, mission validation and Pi
performance remain separate gates. See the latest E checkpoint in
`docs/rover_docs/localization_validation.md` for measured results and limitations.

## Independent wheel odometry (Component F)

The existing `diff_drive_controller` publishes `/diff_drive_controller/odom`
from measured joint positions (`position_feedback=true`, `open_loop=false`).
Its configurable publication rate remains 50 Hz. In localization mode its
reference is `wheel_odom`, its child is `base_link`, and wheel TF is disabled.
Standalone C&C retains `odom` / `base_link` and its wheel TF. No wheel adapter,
fusion or automatic fallback is added.

**Current F status, December 7 closeout: CLOSED WITH ACCEPTED STARTUP
LIMITATIONS.** The lead approved the proposed one-check closeout. The final
publication/receiver comparison confirms a real startup publication stall
(240 ms observed wheel gap), before movement or the IMU exit. The full strict
test still fails and is retained; startup timing is explicitly deferred, not
fixed or declared a pass. The timestamp patch remains experimental, normal
bringup is unchanged, and IMU remains 100 Hz. Read the final closeout in
`docs/rover_docs/localization_validation.md`. G and dependency adoption require
separate approval; earlier PARTIAL checkpoints below remain historical evidence.

December 4 F verification was **PARTIAL**: measured-feedback conversion, motion,
TF and independence during sensor/estimator exits passed in evaluated motion
intervals. Full captures also exposed intermittent startup gaps of 0.14–0.351 s
before movement, with repeated joint-state stamps in two runs. Preserve those
failures. Steady turns showed wheel yaw about 21% greater than Gazebo truth,
consistent with skid-steer slip. The existing wheel covariance remains zero;
it is not calibrated uncertainty.

The opt-in probe is `Rover/tests/localization/verify_wheel_odometry.py`; it uses
retained ignored headless/landmark fixtures. See the latest F checkpoint in
`docs/rover_docs/localization_validation.md` for commands, complete outcomes,
diagnostic-window exclusions and the gate before corrective changes or G.

The December 7 follow-up confirmed that the installed controller manager uses
late ROS clock time in place of the current time supplied by Gazebo. A
review-only dependency candidate passed an isolated clock-delay comparison and
F motion probe; it is not installed. Independent ROS publication/delivery
stalls remain, so F is still PARTIAL. See the newest validation checkpoint and
ignored `Rover/artifacts/localization/f-startup/` for traces and the exact
proposal. No sensor-rate change or production diagnostic preload is adopted.

The subsequent authorized complete-package test is recorded under ignored
`Rover/artifacts/localization/f-package/`. The complete correction builds and
passes all seven focused timing cases; a real rover controlled hold gives
354 ms stock / 20 ms candidate wheel gaps. Four of five strict F motion/fault
scenarios pass, while IMU-exit retains a 220 ms startup gap before movement or
the injected exit. The full upstream suite retains strict timing failures,
also observed in paired stock repeats. **F remains PARTIAL and the dependency
correction is not adopted.** Review the latest validation checkpoint and combined
correction/tests patch before installation or G; retain production 100 Hz IMU.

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
root and exact revision, checks all three patches before applying, and verifies
the result against a temporary index. Repeating it is safe. Exact reviewed
prefixes (including the prior two-patch checkpoint) can upgrade to the full
stack. Partial hunks, staged changes and unrelated source edits are refused;
the helper never resets a checkout.
Only the three tracked outputs that upstream rewrites (`Log/pos_log.txt`,
`Log/mat_out.txt`, `Log/imu_pbp.txt`) are excluded from working-tree comparisons
and preserved untouched.
Inspect and preserve those edits before using a separate clean checkout.

Patch 0001 fixes sensor QoS, nonfinite XYZ ingestion and vector sizing. Patch
0002 rejects LiDAR timestamps that regress within the same second. Patch 0003
adds opt-in `/localization/imu_odometry` output, disabled by default upstream and
enabled by the shared rover launch. The converter has its own `rover_localization`
package because it is a production C++ node; the C&C package stays unchanged. Imported
sources and generated outputs remain ignored. The upstream root license and
package metadata disagree (GPLv2 text versus BSD metadata); resolve this before
distribution. See the B1 record in `docs/rover_docs/localization_validation.md`.

## Parameter composition

Apply `point_lio.yaml`, then `point_lio_sim.yaml`, then the dictionary returned
by `point_lio_extrinsic_parameters(expanded_robot_description)` in
`Rover/launch/localization/calibration.py`. The model must include both sensors.
No extrinsic translation or rotation is duplicated in these YAML files.
The shared launch performs this composition before starting Point-LIO;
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
files under its source `Log/` directory. D2 source inspection confirmed pose
writes are guarded by the logging flag; all three files stayed empty through
903 simulated seconds with logging disabled, and no PCD files were created.
See the D2 validation record before adopting tuning: the long-course run found
substantial native pitch/height drift despite fresh output.

December 3's D2 follow-up reproduced identical drift at two controlled replay
speeds and found a missing translational acceleration response in native
Gazebo IMU messages during a measured start from rest. Native and bridged
values matched exactly. Later gradual-ramp tests identified sampling aliasing:
acceleration pulses between the 100 Hz publications are missed. A temporary
1,000 Hz diagnostic captured them correctly. A test-only receipt-paced replay
now accepted all 30,512 recorded native IMUs and 335 original ROS clouds, with
332 valid poses and complete cloud coverage after initialization. It still
showed a transient −0.445805° pitch excursion, ending at +0.000126°, while
native/simulator orientation stayed level. This short controlled replay does
not establish live delivery, correct use of each IMU during propagation or
15-minute accuracy. D2 remains PARTIAL. See the latest validation and
`docs/rover_docs/localization_acceleration_handoff.md` before adopting tuning or
a permanent rate change. Correct stationary gravity and gyro readings alone
do not validate dynamic acceleration input.

The requested two-minute paired replay used the same recorded trajectory and
1,320 original clouds, with complete receipts for 120,001 full-rate IMUs and
12,001 phase-zero 100 Hz samples. Peak initially aligned pitch error improved
from 0.555° to 0.474°, while 3D position RMSE worsened from 0.0561 to 0.0641 m.
The errors repeat with motion over this short course; higher sampling alone
has not established an overall accuracy improvement. No smoothing or noise
tuning was added. See the latest validation section and the ignored
`d2-acceleration/accumulation-120-comparison/` plots before choosing a remedy.

Hardware drivers, timing, noise, limits and mounting still require their own
configuration and validation. There is intentionally no ready-to-use physical
hardware profile. Use the shared launch and canonical `/odom`; the original
`/aft_mapped_to_init` remains diagnostic output with the legacy semantics above.
