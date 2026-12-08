# Rover localization handoff for a fresh Codex session

You are continuing localization development for the UMass Rocketry IREC Payload Rover. Work on the `localization` branch of `Payload26_27`, normally mounted at `/workspaces/Payload26_27` in the devcontainer. The development stack is Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim, C++17, and Python for launch and tests. The deployment target is a Raspberry Pi 5.

## Start here

For the next agent's Component G assignment, start with the focused
[Component G handoff](localization_component_g_handoff.md). It preserves the
closed F scope and G's remaining review gates; writing it did not start G.

**Latest status — December 7 G6 final review package:** the lead's **“cotinue”**
authorized reporting/final checks after G5. Read the standalone
[Component G report](localization_component_g_report.md), final validation
section and ignored `g6/README.md`. The offline generator verifies retained
evidence hashes and emits JSON/CSV plus short/long trajectory figures; no long
simulation or tuning was repeated. The scoped three-package C++17 build passes.
Separate sensor/localization tests pass **94**, with **11 opt-in lifecycle skips**.
The initial workspace test reports **66 / 2 failure entries**: one C&C gateway
logging assertion and its CTest wrapper. One unchanged diagnostic rerun passes;
the cause remains unresolved and the full suite remains failed. **STOP for final
review; do not declare all regressions passed or mission/hardware acceptance.**
Accuracy/resource tolerances, sparse/long drift, map/closure coverage, continuous
health policy, stress ingestion and Pi/physical behavior remain unresolved.
All **85** baseline fingerprints remain unchanged; no production/dependency
changes, commit/push/PR/merge or next architecture work are authorized.

**Earlier status — December 7 G5 checkpoint:** the lead said **“continue”** after
G4. Four bounded stationary live input faults are characterized: dropped IMU,
delayed LiDAR and individually wrong IMU/LiDAR frames. Original raw sensors and
wheel feedback remain healthy; on-demand health rejects every fault. Wrong-frame
inputs nevertheless leave native/canonical output fresh, because no continuous
input-health/output supervisor is implemented. One accelerated replay achieves
**3.468 simulated seconds per wall second**, with **18 missing IMU callbacks**
despite full observer delivery; all **201 clouds / 190 outputs** still arrive.
This is measured unavailability/loss behavior, not a fault-policy pass or tuning.
Existing malformed-output/freshness/reset plus startup/replay controls freshly
pass **31 checks**. Processes clean up and all **85** prior production/config/
dependency fingerprints remain unchanged. **G5 ready for review; stop before G6
final report/review.** Read the final validation section and ignored `g5/README.md`.
G4 work remains uncommitted and preserved; no commit/push/PR/merge is authorized.

**Earlier status — December 7 G4 checkpoint:** after the lead said **“continue”**,
one short selective rosbag2 recording and fresh current-estimator replay ran
without Gazebo/live sources during replay. Existing native counters verify all
**1,771 IMUs / 201 clouds** reached callbacks; independent sensor-field hashes
match, with no resend/restamp. Replay produced **190 canonical estimates and
190 exact body TF matches**; replay/live position RMSE is **1.992 mm** over
170 common samples. **27 focused checks passed**, processes cleaned up, and
production/dependency files remain unchanged. Recorded IMU gaps reach **270 ms**;
five cloud stamps within output coverage have no estimate despite callback
receipt. Full live acquisition, per-sample integration and live throughput
remain unproven. GDB reads existing counters after drain; no dependency patch
or old D2 estimator is used. **G4 checkpoint ready for review; stop before G5.**
Read the final validation section and ignored `g4/README.md`. No algorithm
changes, mission accuracy/tolerance or Pi acceptance occurred.

**Earlier status — December 7 G2 long / G3 checkpoint:** the lead deferred
algorithm improvement and authorized continuing G. One long existing-baseline
run completed **900 simulated seconds / 130.055 m**; G3 offline scoring and
passive CPU/RSS characterization are recorded, with **22 focused checks passed**.
Localization RMSE/final error are **7.035 / 14.124 m**, dominated by height drift.
Moving wheel/ROS-truth gaps reach **721 / 740 ms**, so timing observations extend
beyond F's startup deferral. Keep them explicit; no corrective investigation or
tuning was undertaken. Map counts/confirmed eviction and estimator ingestion /
backlog remain unmeasured. **G3 checkpoint ready for review; stop before G4.**
See the final validation section and ignored `g3/` evidence. This is measured
characterization with limitations, not mission accuracy/resource or Pi acceptance.

**Earlier status — December 7 G2 continuation:** six short scenarios and 14 focused
checks completed. Sparse localization RMSE is 6.270 m; nominal square endpoint
separation is 0.672 m. After reviewing these results the lead directed **“we can
go back and improve the algorithms later, continue with G.”** Preserve those
limitations and defer algorithm changes. Continue the remaining long-duration
baseline and G3 characterization with existing defaults; no accuracy acceptance,
dependency changes, or D2 tuning is implied. See the newest validation section
and ignored `Rover/artifacts/localization/g2/` evidence. G2 documentation was
interrupted originally and is now reconciled with the measured results.

**Earlier status — December 7 G1 checkpoint:** the lead subsequently said **“go”**
after reviewing G's scope. G1's native 3D truth audit and short motion smoke are
complete for review; **stop before G2**. Gazebo's built-in OdometryPublisher plus
one-way ros_gz bridge supplies test-only `/ground_truth/odom` without a custom
converter or production change. Native offline truth was uniformly 50 Hz; the
ROS truth capture retains startup delivery loss, alongside stock wheel/LIO
startup gaps. Read the newest validation section and ignored `g1/` evidence.
These are functional smoke/characterization results, not mission accuracy,
continuous delivery or complete-estimator-ingestion acceptance. F's accepted
limitations and the D2 deferral remain in force.

**Current status — December 7 F closeout:** after the proposed single diagnostic
and explicit limitation closeout, the lead said **“proceed with the closeout.”**
**F is CLOSED WITH ACCEPTED STARTUP LIMITATIONS.** This accepts and defers the
documented simulation startup timing issue; it does not turn failed full
recordings or strict upstream timing checks into passes. Read the newest
closeout section in `localization_validation.md` and ignored
`Rover/artifacts/localization/f-closeout/`.

The one diagnostic confirmed publication-side stalls in its new capture:
wheel publication calls took up to **225.960 ms**, with a **240 ms** stamp gap;
the original recorder and lightweight depth-5/depth-2000 receivers all observed
the same gaps, with no published stamps missing over common coverage. The gaps
ended by **1.960 s**, before IMU exit (**3.865 s**) or movement (**8.883 s**).
During movement the observed wheel/joint publication gaps were **20 / 10 ms**;
948 settled post-IMU-exit wheel samples continued at 50 Hz. The strict full
probe still fails on its startup gap, and that failure is retained. The exact
middleware/scheduling cause and universal delivery guarantees remain unresolved.

Normal bringup/dependencies remain unchanged. The complete timestamp correction
stays experimental; no clock function/update override was used in this last
publication-only diagnostic. IMU stays **100 Hz / 0.01 s**, D2 remains deferred,
and the map-deletion draft stays unapplied. **Stop before G or production
dependency adoption; each needs separate approval.** Do not reopen the startup
investigation or rerun broad suites without a new finding/change or lead request.

**Earlier follow-up (December 7, complete package):** the lead said “go” to the
proposed complete-package build/regression step. The exact controller-manager
4.50.0 correction now builds as a complete isolated package, with seven focused
tests passing and a combined correction/tests patch under ignored
`Rover/artifacts/localization/f-package/`. Real rover processes were verified to
load that package without preload/interposition. A controlled clock hold gives
**354 ms stock / 20 ms candidate** wheel gaps and **34 / 0** repeated joint
stamps. Four of five strict F motion/fault scenarios pass; IMU-exit retains a
**220 ms startup wheel/joint gap before movement and before the injected exit**.
The candidate clock probe also retains a **122.548 ms wall receipt gap** outside
the controlled window. The full upstream suite is **20/22 runners passed**;
strict timing failures remain, with stock/candidate paired repeats showing
timing sensitivity in both. These are not clean universal passes or evidence
that all delivery stalls are fixed. **F stays PARTIAL; the correction is not
installed/adopted.** Read the newest validation section and combined patch before
reviewing dependency adoption and residual startup delivery; G is not authorized.
Do not repeat completed builds/sweeps without a new change or unresolved check.
Production defaults remain 100 Hz / 0.01 s, D2 remains deferred, and the map
deletion draft stays unapplied. The normal installed dependencies/source remain
unchanged; all seven managed runtime launches cleaned up.
Existing rover colcon regressions report 66 checks with zero failures; separate
localization/sensor pytest reports 69 passed / 17 expected skips. Preservation
and process cleanup were checked again afterward. The next unresolved diagnostic
is whether the retained startup event is publication-side or observer queue loss;
the F observer retains its original SensorDataQoS depth 5.

**Earlier follow-up (December 7):** the lead authorized the focused F startup
investigation with “go.” The controller manager was confirmed to substitute
late ROS clock time for directly supplied Gazebo time. Natural traces reached
639 ms lag / 652 ms wheel timestamp gap; these are intermittent startup effects,
not IMU-rate/noise evidence. An isolated, review-only controller-manager patch
kept 20 ms wheel intervals during a controlled clock hold and passed the full
F motion probe. **It is not installed or adopted.** ROS publication/delivery
stalls also remain independently observed, including a 332 ms publication call
and a candidate capture with a 320 ms acquisition-stamp gap. **F stays PARTIAL.**
Read the latest validation section and ignored `f-startup/` evidence/proposed
patch. Full dependency packaging/tests and any adoption require review; G is
not authorized. Production settings, including 100 Hz IMU, are unchanged.

**Earlier authorization/checkpoint (December 4):** after reporting successful E
visual verification and reviewing F's scope, the lead said **“go.”** F wheel
verification is now **PARTIAL**. Measured-feedback conversion, direction,
independence during IMU/LiDAR/Point-LIO exits, TF and evaluated motion intervals
passed. Full recordings also exposed 0.14–0.351 s startup wheel-odometry gaps,
with repeated joint-state stamps in two captures, before movement. Preserve the
failed runs; do not promote diagnostic motion-only windows into full passes.
Wheel yaw overestimated actual turning by about 21%; existing wheel covariance
is zero. No production configuration/source was changed. Read the latest F
checkpoint in `localization_validation.md` and ignored evidence under
`Rover/artifacts/localization/f/`. Review the latest follow-up above before
corrective changes or G.

The D2 session started clean at `453ff77` (`Add reproducible config`) on `localization`, after the user committed D1. The earlier implementation commit was `a00036b22776f5a1d322b1bc316ce122ab8bfaed`; the branch descends from the teammate’s `imu-sensor` branch at `ee42924`. D2 documentation changes and ignored diagnostic artifacts were left uncommitted; no push or PR was made. Check the actual branch, commit, working tree and applicable `AGENTS.md` before editing. Preserve user and teammate changes.

**Latest decision: the lead explicitly directed “keep 100 hz and proceed.”** Retain production `imu.yaml` at **100 Hz** and matching estimator interval **0.01 s**. D2 remains PARTIAL with approved deferral of further accuracy/sampling work; 1,000 Hz stays diagnostic, with no measured Pi-overload claim. Do not resume tuning, change sensor defaults or apply the deletion-box draft without further review.

**Earlier E authorization: after reviewing E1 and the proposed converter/output correction, the lead said “go head, then rigorously test,” then asked to continue after an interruption.** This authorized Component E implementation and testing. The output patch was presented before application; no additional sensor/algorithm tuning, deletion-box correction, G, commit, push or PR is authorized by that progression. F was subsequently authorized as recorded above.

**Component E is implemented and rigorously tested; read its latest validation checkpoint.** `rover_localization/body_odometry` publishes full 3D `/odom` (`odom` / `base_link`) and alone broadcasts canonical `odom -> base_link`. Model-derived mounting transforms handle rotation/translation/turning lever arms. Native estimate stamps and real pitch/roll are preserved. Native TF is remapped to `/localization/native_tf`; `odom -> camera_init` is fixed identity. The simulation wrapper derives temporary controller parameters with wheel TF disabled and independent `wheel_odom` / `base_link` messages, leaving standalone C&C defaults unchanged. Shared launch/startup checks require canonical output and matching sensor/body/odometry TF.

**Approved patch stack is now 0001/0002/0003.** The new `0003-export-rover-imu-odometry.patch` adds opt-in `/localization/imu_odometry`: unchanged native IMU pose, IMU-axis linear velocity, gyro minus estimated bias, active-filter pose covariance, and conservative joint twist covariance. The original `/aft_mapped_to_init` retains its legacy diagnostic semantics. The patch changes output only, not filter updates/tuning. Twist uncertainty uses a first-order `2(A+B)` bound accounting for unknown gyro/state-error correlation under the existing configured noise model; it is not empirical calibration or a limit on actual pitch. Held gyro older than two configured IMU periods is withheld. The helper safely upgrades exact reviewed prefixes and rejects partial/unrelated/staged source edits, without resetting the user's checkout.

Read the latest E checkpoint in [`localization_validation.md`](localization_validation.md) and `Rover/config/localization/README.md` for final test counts, failure evidence and commands. Ignored evidence is under `Rover/artifacts/localization/e2/`. Stock/mounted motion, same-domain restart and standalone C&C checks passed. All 25 new localization cases, 60 sensor/startup cases, 11 headless lifecycle cases and 8 failure scenarios passed, alongside the existing C&C suite. Tests include numerical covariance/rigid-body checks, executable invalid/stale/reset behavior and patch preservation. A discovered Point-LIO publisher lifetime crash was fixed and its failed run retained. One mounted-run native estimate was deliberately withheld because its gyro was stale; input completeness is not claimed.

**Operator visual review completed December 4, 2026:** the lead reported “visual verification looks good” for the manual demo. This is qualitative operator verification, not an additional accuracy measurement. The later “go” authorized F verification as recorded above.

D3's time-only-reset continuity failure remains unresolved (E testing also observed no resumed wheel messages): the supported remedy is **Ctrl+C and full bringup restart**. The converter also latches unavailable on any backward clock jump, including while input is stopped. One-shot startup checks are not a continuous driving policy. There is no runtime mission supervisor, automatic stopping/switching/recovery, calibrated hardware uncertainty, on-Pi performance result or mission accuracy acceptance. **F is closed with the latest documented limitations; stop before G or production dependency adoption.** D2's approved deferral remains explicit.

Earlier diagnostic context is retained in [`localization_acceleration_handoff.md`](localization_acceleration_handoff.md): complete native-input replay, confirmed 100 Hz sampling aliasing, and the 120-second paired result (peak aligned pitch 0.555° → 0.474°, 3D position RMSE 0.0561 → 0.0641 m). The lead chose proceeding at 100 Hz with those limitations recorded. B3 was skipped with approval; C's gap/epoch/health limits remain relevant to final validation.

The D1 commit pins Point-LIO in `Rover/rover.repos`, supplies `Rover/scripts/localization/apply_point_lio_patches.sh`, and keeps shared/simulation YAML and reproduction instructions in `Rover/config/localization/`. Production source, patch stack and parameter values were unchanged in D2. The calibration helper in `Rover/launch/localization/` is now wired into the D3 shared launch. Confirm the live checkout in case it has advanced.

The Ubuntu VM storage expansion left 37 GB free at D1 startup. Docker images and containers had been removed; the repository Dev Container was rebuilt and restored as `f3c1455b7984`. It uses system `pcl_ros` 2.6.5, PCL 1.14.0 and Eigen 3.4, with no private overlay. Use the normal `Rover/install` rebuilt for the three-package Component E workspace. Check current disk/container state before rebuilding again. The host still has no ROS installation.

## Read these repository files

1. `docs/rover_docs/localization_mvp_handoff.md` in full. This is the implementation specification, component order and verification protocol. A0 through C are recorded in the validation file. The original A0-first instruction has already been fulfilled.
2. `docs/rover_docs/localization_validation.md`. This is the chronological implementation and test record. Read **“D2 follow-up, controlled replay and IMU dynamic response”**, **“Component D2, output/map/resource verification checkpoint”**, **“Component D1, dependency and configuration”** and the earlier C sections before acting. D2's failed/canceled comparisons must not be treated as passing sweeps.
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

**D2, December 1, PARTIAL.** Both native publication modes produced about **11 Hz** with simultaneous snapshots; no limiter or fabricated intermediate estimates were added. The short finer-voxel candidates did not improve the baseline. A temporary landmark corridor, 100 m cube and retained 0.5 m scan/map voxels completed **903 simulated seconds / 259.839 m actual travel**, with **12 native map shifts**, **170.53 MiB peak estimator RSS** and **37.86% of one CPU core**. However, planar RMSE was **1.776 m** and native pitch reached **−10.674 degrees** while the recorded simulator IMU remained level. Native estimated Z reached **12.611 m** (full vertical truth was not recorded). A slower isolated 120-second replay received **all 12,001 IMU messages and 1,320 clouds**, yet reproduced **2.977 degrees** of orientation error before any map points were deleted. Thus missing input and map eviction do not by themselves explain the early drift. Source inspection also found historical map-deletion boxes retained across shifts; a one-line cleanup draft is under ignored `d2/` artifacts and needs approval before applying/testing. Concurrent full map-size replays lost IMU samples and were canceled; no final 150/200 m sweep or sustained sparse-terrain result is claimed. Fresh output is not proof of usable body odometry. See the D2 record for the next decision.

**D2 follow-up, December 3, PARTIAL.** Four accepted serial 120-second replays (baseline, two traced repeats at requested 0.75x and a traced 0.5x run) received all **12,001 IMUs / 1,320 clouds** and produced exactly identical **1,314** stamped poses. Maximum absolute pitch was **2.97411°** in every run; slower delivery did not improve this controlled result. One earlier traced run missed one IMU and was rejected. State tracing attributed **−2.852011°** cumulative pitch change to prediction and **−0.102638°** net to LiDAR correction. LiDAR updates changed estimated biases; prediction then subtracts learned gyro bias from raw gyro. Independent raw gyro integration stayed level. More significantly, recorded acceleration implied essentially zero speed change when truth went from rest to **0.30 m/s**. A fresh native/ROS start/stop/turn capture confirmed **1,874 exactly matching IMU pairs**, with native acceleration implying approximately zero speed change when truth rose to **0.29324 m/s**. This locates the measured acceleration discrepancy upstream of the bridge, without establishing its exact physics/sensor cause or proving it explains all LIO drift. The earlier inference that correct gyro/gravity cleared the IMU path was too strong. Live and replay also have different startup histories; in the common two-minute window their pitch maxima were **4.02898° / 2.97411°**, so the original 15-minute versus two-minute comparison must not be treated as a timing-only test. **46 sensor tests passed; 11 opt-in lifecycle cases skipped**, and the bounded live C&C motion check passed with clean exits. Production configuration and patch stack remain unchanged. Diagnostics and inspected standalone figure are under ignored `Rover/artifacts/localization/d2-followup/`; next investigate native dynamic acceleration before adopting tuning or a production correction.

## Open checks that D must carry forward

- **IMU gaps.** Point-LIO withheld output while IMU data was absent, then emitted a pose after a sample covered the pending scan even across a permanent gap of roughly 0.36–0.37 sim s. Its buffer gate checks endpoint time rather than continuous coverage. Verify how integrated readiness handles this. A finite pose across a gap does not establish valid motion.
- **Clock epochs.** A separate replay sent earlier-epoch samples after a clock rewind. The running estimator rejected them and emitted no new estimates. Verify integrated restart and reacquisition, and ensure output from an old epoch is never presented as fresh. A single regressing LiDAR frame and a clock-epoch change need distinct tests.
- **Failure containment belongs to the launch manager.** The current shared simulation launch shuts down Gazebo, LiDAR and `/clock` when the IMU bridge exits. The acceptance check is to stop either sensor bridge independently and verify continued healthy sensor data and `/clock`, with localization unavailable while a required stream is lost. Keep this item open until the launch manager path passes it.
- **Native odometry semantics and TF.** E1 verified the native mixed-axis velocity/unpopulated covariance. Component E now supplies canonical body odometry and isolates native TF, with a localization-only wheel TF override; see the latest checkpoint. Preserve standalone C&C behavior and keep independent wheel validation/mission acceptance at F/G.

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

D1 evidence is recorded in `docs/rover_docs/localization_validation.md`; the setup workflow is in `Rover/config/localization/README.md`. The retained C map/filter settings are not accepted final tuning. D2 confirmed that upstream opens/truncates three tracked debug files at startup, but writes are guarded by the logging flag: they stayed empty throughout the long run and no PCD was created. Prioritize December 3's native acceleration finding in D2's orientation diagnosis; keep the proposed map-list correction separate. D3 integrated launch and readiness, E canonical odometry and TF, F independent wheel odometry, and G mission validation retain their own gates.
