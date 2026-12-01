# Rover localization handoff for a fresh Codex session

You are continuing localization development for the UMass Rocketry IREC Payload Rover. Work on the `localization` branch of `Payload26_27`, normally mounted at `/workspaces/Payload26_27` in the devcontainer. The development stack is Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim, C++17, and Python for launch and tests. The deployment target is a Raspberry Pi 5.

## Start here

The D1 session started clean at `65b79a0253371a34ea01676873423aaafcaff412` on `localization`. The earlier verified implementation commit was `a00036b22776f5a1d322b1bc316ce122ab8bfaed`; the branch descends from the teammate’s `imu-sensor` branch at `ee42924`. D1 changes were validated in the working tree on December 1 and were not committed or pushed by the agent. Check the actual branch, commit, working tree and applicable `AGENTS.md` before editing. Preserve user and teammate changes.

**The next approval gate is Component D2, output rate, map size and compute tradeoffs.** D1 is complete within its dependency/configuration scope. Read the December 1 D1 section of `localization_validation.md` first. If my current message explicitly approves D2, work on D2 only; otherwise summarize the checkpoint and ask for approval. B3 was skipped with approval for the verified stack. Component C’s launch-level follow-ups remain open for D3.

The D1 working tree now pins Point-LIO in `Rover/rover.repos`, supplies `Rover/scripts/localization/apply_point_lio_patches.sh`, and keeps shared/simulation YAML and reproduction instructions in `Rover/config/localization/`. The calibration helper remains in `Rover/launch/localization/`; there is still no integrated launch. Confirm the live checkout in case it has advanced.

The Ubuntu VM storage expansion left 37 GB free at D1 startup. Docker images and containers had been removed; the repository Dev Container was rebuilt and restored as `f3c1455b7984`. It uses system `pcl_ros` 2.6.5, PCL 1.14.0 and Eigen 3.4, with no private overlay. Use the normal `Rover/install` built in D1. Check current disk/container state before rebuilding again. The host still has no ROS installation.

## Read these repository files

1. `docs/rover_docs/localization_mvp_handoff.md` in full. This is the implementation specification, component order and verification protocol. A0 through C are recorded in the validation file. The original A0-first instruction has already been fulfilled.
2. `docs/rover_docs/localization_validation.md`. This is the chronological implementation and test record. Read **“Component D1, dependency and configuration”** plus the earlier **“B3 decision and Component C, calibration and synchronization”** and **“Component C follow-up, LiDAR timestamp guard”** before acting.
3. `docs/rover_docs/localization_design_notes.md` for rationale. Use the updated interface below where early design proposals differ. The older `localization_session_handoff.md` is a B2-era checkpoint.
4. `README.md`, `docs/rover_docs/development_setup.md` and `docs/rover_docs/devcontainer_quickstart.md` for repository, devcontainer and build conventions. `docs/rover_docs/cnc_validation.md` and `docs/rover_docs/lidar_milestone1_validation.md` describe the existing regressions.
5. Inspect `Rover/launch/simulation/view_rover_launch.py`, `Rover/launch/cnc_sim_launch.py`, `Rover/models/test_diff_drive_xacro.urdf`, `Rover/models/sensors/`, `Rover/config/sensors/` and `Rover/config/drivetrain/tracked_rover_controllers.yaml` for the actual sensor, clock, TF and drivetrain setup.

The committed files and this handoff carry the needed context. Previous overlays, test-only launch shims, probes, recordings and JSON logs were Git-ignored under `Rover/artifacts/localization/`. A clean devcontainer may have none of them. Use the validation record as prior evidence. Rebuild or recreate only what the current gate needs, and identify which results you actually reproduced.

## My instructions and approved design

- Work sequentially through the handoff. Before each component’s edits, report the intended changes and unresolved decisions. Get approval for consequential choices, including schema changes, new nodes, parameter defaults, test tolerances, TF ownership, dependency patches and scope changes.
- At an explicit VERIFY gate, report measured evidence before making a decision that depends on it. After each component, run its tests and relevant regressions, update `localization_validation.md`, present the checkpoint and end the turn. Wait for explicit approval before proceeding. Record blocked and skipped checks accurately.
- Keep changes small. Prefer native parameters and remapping, then narrowly scoped custom code. Use C++ for production logic with thin ROS wrappers and Python for launch, probes and analysis. Preserve the existing standalone IMU, LiDAR and C&C behavior.
- Verify actual messages, motion and teardown. A build, a registered topic or a finite pose alone is insufficient. Use bounded headless tests, the existing scripted C&C path and Gazebo truth where appropriate. Gate motion on fresh sensors, TF and estimator readiness. Use monotonic wall time for deadlines and simulation time for sensor rates and freshness. Keep process liveness, sensor readiness and usable odometry distinct.
- Use isolated ROS domains and Gazebo partitions for experiments. Preserve acquisition stamps and use real simulated IMU data. Label test-only bridges, landmark fixtures and replay conditions. Do not invent sequential point offsets for simultaneous snapshots. Record commands, exit codes, configs, versions, measured results, failures, retries, artifacts and the next gate.
- Do not reset or overwrite user changes. Merges into the IMU branch or `main`, pushes, and PR creation require explicit authorization. Follow ownership review requirements for changes to another workstream.
- Use Point-LIO with the **dedicated rover IMU**. Keep feedback-based wheel odometry independently available from `diff_drive_controller`. The MVP target is local body `/odom` and sole ownership of `odom -> base_link` in localization mode, at the later E/F gates. Physical drivers and calibration, global localization, GPS, `robot_localization` fusion, and automatic fallback are deferred.

## Sensor contract

- **IMU:** `/imu/data`, `sensor_msgs/msg/Imu`, `imu_link`, configurable **100 Hz** default. Gyro is rad/s. Acceleration is specific force in m/s² with gravity retained. Coordinates are ROS right-handed. Simulated gyro and acceleration injection noise are **zero**. The published covariance arrays are all zero, meaning unknown uncertainty. The pinned estimator uses its own noise parameters. A physical IMU driver is intentionally deferred.
- **Mount:** use the default IMU at the `base_link` origin with zero relative rotation. Keep geometry configurable and derive extrinsics from the robot model. The translated and rotated 50 Hz IMU used in validation was a test fixture.
- **LiDAR:** `/lidar/points`, `sensor_msgs/msg/PointCloud2`, `lidar_link`, configurable **11 Hz** default and **zero** injected range noise. Each Gazebo GPU LiDAR cloud is a 180 × 11 instantaneous snapshot with XYZ, intensity and ring. The raw cloud has no `time` field and can contain nonfinite returns.
- **Clock and QoS:** both sensors retain Gazebo acquisition stamps and share `/clock`. Both live bridge publishers were confirmed best effort, volatile, keep last, **depth 5**, using the bridge source and live parameters. The patched estimator uses compatible `SensorDataQoS()` on both inputs. Keep the raw publishers and opt-in behavior.

## Progress and verified results

**A0/A1.** Verified both native sensor streams, frame IDs, common clock, gravity, turn signs, mount and rate configurability, and live QoS. The stock IMU measured about 100 Hz with +9.800 m/s² on stationary Z. The rotated mount test verified that TF and the measured gravity vector follow the configured mount. The default acquisition contract passed.

**B1.** Both Point-LIO candidates built on ARM64 Jazzy in isolated overlays. The selected fork is `https://github.com/dfloreaa/point_lio_ros2.git` at `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`. Porterclev had timestamp and processing-cadence problems and produced no odometry in the extended diagnostic. Dfloreaa needed `pcl_ros`, which was built as an isolated 2.6.5 overlay in the previous environment. Check the new devcontainer’s installed packages before choosing dependency changes.

**B2 and patch 0001.** The stock fork requested reliable IMU QoS. It also put nonfinite returns through voxel filtering with incorrect density metadata, producing zero effective LiDAR matches, and indexed two vectors that had reserved capacity but size zero. The approved patch uses sensor QoS, rejects nonfinite XYZ in the Unitree parser and resizes the vectors. The bounds-checked patched estimator used the stock `/imu/data` and `/lidar/points` directly. With landmarks it estimated **0.931 m** against **0.910 m** of Gazebo forward travel. In the flat world it estimated **0.00053 m** against **0.907 m**, while tracking yaw. Fresh output at about 11 Hz is not proof of valid translation. Use a landmark scene as the forward-motion positive control.

**B3.** The lead approved skipping the adapter for the verified Point-LIO and **PCL 1.14.0** stack. Gazebo points all share the cloud-header time. With the corrections, raw clouds and explicit-zero clouds yielded identical recorded state across **210 paired scans**. The raw path relies on the tested PCL missing-field fallback to zero and emits a missing-`time` warning. Reverify that behavior when PCL or the estimator changes. Real Unitree L1 clouds carry sequential offsets and should retain them.

**C calibration.** `Rover/launch/localization/calibration.py` implements `point_lio_extrinsic_parameters(robot_description)`. It derives `inverse(base_T_imu) * base_T_lidar` from the expanded URDF, including the LiDAR stand and sensor center. It returns `mapping.extrinsic_T` in meters, row-major `mapping.extrinsic_R`, and `mapping.extrinsic_est_en=false`. The stock expected translation is `(0.075, 0, 0.0575)` m with identity rotation. Those numbers are a verification reference, not a config to hardcode. Stock and rotated mounts agreed with live TF. See `Rover/tests/sensors/test_localization_calibration.py`. Wiring the helper into production bringup belongs to D.

**C timing and patch 0002.** Point-LIO subtracts `common.time_lag_imu_to_lidar` in seconds from incoming IMU stamps. Zero lag is verified for simulation. The +0.050 s replay required 50 ms more raw IMU coverage before releasing the same scan. C verified pause/resume and recorded that the selected IMU-input mode consumes gyro directly and scales acceleration by `9.81 / mapping.acc_norm`. The diagnostic used `mapping.acc_norm=9.81` for unity gain on m/s² input and gravity `[0, 0, -9.8]` for the Gazebo world. Estimator noise settings remain a separate decision. Patch 0002 retains fractional seconds in the LiDAR regression guard. Replay verified that an older scan within the same second was dropped and the next in-order scan produced a valid pose at both tested offsets.

**Pre-D1 regressions.** The previous environment recorded **46 sensor pytest tests**, **37 colcon-reported C&C tests** with zero failures, and **11 opt-in Gazebo LiDAR lifecycle tests** passed earlier in A0. The final patch-stack replay built with bounds assertions on ARM64 Jazzy. These are historical results. Pi 5 sustained performance remains unverified.

**D1, December 1.** Rebuilt the repository Dev Container; imported the exact selected commit; applied both approved patches reproducibly; built normal `Rover/src` with C++17 and bounds assertions. The lead approved C's IMU-input mode and provisional filter values for D1 only. Shared/simulation YAML plus model-derived extrinsics matched all **41** queried live parameters. Landmark forward travel was **0.831 m estimated / 0.821 m truth**, with about **11 Hz** output. The flat-world repeat produced essentially zero translation against **0.912 m** truth despite continuous observed IMU data. An earlier flat run had an unexplained 290 ms observer IMU gap; the native/ROS follow-up had a 10 ms maximum and did not reproduce it. Both zero/+50 ms timestamp replays passed. **46 sensor tests, 37 colcon-reported C&C tests and all 11 lifecycle cases passed again** in the restored container. Eight patch-helper cases also passed. All managed live/replay processes exited 0. See the D1 record for failures/retries, exact commands, measurements and scope limitations.

## Open checks that D must carry forward

- **IMU gaps.** Point-LIO withheld output while IMU data was absent, then emitted a pose after a sample covered the pending scan even across a permanent gap of roughly 0.36–0.37 sim s. Its buffer gate checks endpoint time rather than continuous coverage. Verify how integrated readiness handles this. A finite pose across a gap does not establish valid motion.
- **Clock epochs.** A separate replay sent earlier-epoch samples after a clock rewind. The running estimator rejected them and emitted no new estimates. Verify integrated restart and reacquisition, and ensure output from an old epoch is never presented as fresh. A single regressing LiDAR frame and a clock-epoch change need distinct tests.
- **Failure containment belongs to the launch manager.** The current shared simulation launch shuts down Gazebo, LiDAR and `/clock` when the IMU bridge exits. The acceptance check is to stop either sensor bridge independently and verify continued healthy sensor data and `/clock`, with localization unavailable while a required stream is lost. Keep this item open until the launch manager path passes it.
- **Native odometry semantics and TF.** The tested candidate publishes `/aft_mapped_to_init` with `camera_init` / `aft_mapped` and native TF. E must verify actual pose, twist, covariance and frame semantics before publishing canonical body odometry. Simply renaming frames is insufficient. Coordinate sole TF authority with the drivetrain and preserve standalone C&C behavior.

## D1 reproduction reference (completed December 1)

Use the selected fork and both already-approved patches in order:

1. `Rover/patches/point_lio/0001-fix-rover-sensor-ingestion.patch`
2. `Rover/patches/point_lio/0002-reject-regressing-lidar-timestamps.patch`

Pin the exact upstream commit in `Rover/rover.repos`, using `point_lio` as the manifest key relative to `Rover/src/external`. From `Rover/`, that means `vcs import src/external < rover.repos`. Verify the imported revision and make patch application reproducible. In a clean actual Point-LIO Git checkout, use `git apply --check --whitespace=error` on the two patches, then apply and inspect them. If using a source archive nested under the rover repo, target it explicitly with `git apply --directory=...` and verify each hunk. An earlier `git -C <archive> apply` silently skipped the patch when Git discovered the enclosing repository.

Keep rover-owned configuration outside the vendor tree. Configure the dedicated IMU and stock LiDAR topics, simulation time, zero simulation lag and model-derived fixed extrinsics. Verify portable system dependencies using the repo’s devcontainer and rosdep workflow. The previous isolated build used C++17, PCL 1.14.0, Eigen 3.4 and `pcl_ros` 2.6.5. Keep imported sources, builds, bags and large test artifacts out of Git. The selected fork’s root license and package metadata disagree, as documented in B1. Carry that forward before distribution.

Use the repo’s normal build and tests. From `Rover/`, restrict colcon discovery to the source tree, such as `colcon build --base-paths src --symlink-install` and `colcon test --base-paths src --return-code-on-test-failure`, followed by `colcon test-result --verbose`. Unrestricted discovery found duplicate packages in old forensic overlays. From the repo root, the sensor suite is:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest Rover/tests/sensors -q -p no:cacheprovider -rs
```

For simulation entry points, see `Rover/launch/cnc_sim_launch.py` and `Rover/launch/simulation/view_rover_launch.py`. Both support `imu_enabled:=true lidar_enabled:=true`. Reuse the checked-in acquisition probes and existing scripted C&C workflow.

D1 evidence is now recorded in `docs/rover_docs/localization_validation.md`; the setup workflow is in `Rover/config/localization/README.md`. The retained C map/filter settings are not final D2 tuning. Upstream opens/truncates tracked debug files despite the runtime logging flag; evaluate storage behavior in D2 before proposing further vendor changes. D2 map/rate/performance decisions, D3 integrated launch and readiness, E canonical odometry and TF, F independent wheel odometry, and G mission validation each retain their own gates.
