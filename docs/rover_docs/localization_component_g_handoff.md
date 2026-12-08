# Component G — localization validation handoff

Updated December 7, 2026. This is the starting document for a new agent working
on **Component G: validation and diagnostics** of the Payload26_27 rover.

## Assignment and current gate

Component F is **CLOSED WITH ACCEPTED STARTUP LIMITATIONS**. G1 is reviewed and
G2's six short scenarios are characterized. After reviewing the sparse-scene
error and imperfect square, the lead said **“we can go back and improve the
algorithms later, continue with G.”** Algorithm improvements remain deferred;
continue baseline validation without tuning or relabeling accuracy failures.
The remaining G2 long baseline has now observed **900 simulated seconds** with
**130.055 m** actual travel. G3 scoring/resource characterization is ready for
review, with map counters/backlog/complete ingestion still unmeasured. Long-run
localization RMSE/final error are **7.035 / 14.124 m**; moving delivery gaps are
also retained, beyond F's accepted startup-only limitation. The lead's next
**“continue”** authorized G4. One selective rosbag smoke and fresh-estimator
replay now verify **1,771 IMU / 201 cloud callbacks**, with no resend/restamp,
**190 canonical estimates / exact body TF matches** and **27 focused checks**.
Replay/live position RMSE over common coverage is **1.992 mm**. Recorded IMU
gaps reach **270 ms**; five post-first-output clouds have no output despite
callback receipt. This proves aggregate replay callback delivery, not complete
live acquisition, per-sample integration or throughput/mission accuracy.
The lead's next **“continue”** authorized G5. Four bounded stationary live input
faults are characterized; raw sensors/wheel feedback continue and on-demand
health returns unavailable. Wrong-frame sensor messages nevertheless leave
fresh canonical output: there is no continuous input-health/output gate.
Accelerated replay receives **1,753 / 1,771 IMU callbacks**, while its observer
receives all inputs; all **201 clouds** and **190 outputs** still arrive. Fresh
output does not prove complete ingestion. **31 focused checks passed**; no
production or dependency changes. The lead's **“cotinue”** then authorized G6.
The [final review report](localization_component_g_report.md), JSON/CSV and
trajectory figures now consolidate G1–G5. The three-package build passes;
additional pytest is **94 passed / 11 opt-in lifecycle skips**. Initial colcon
results report **66 tests / 2 failure entries** for one C&C logging assertion and
its wrapper. One unchanged targeted rerun passes; cause remains unresolved and
the full suite remains failed. **G6 reporting prepared; STOP for final review.**
Do not declare all regressions passed or mission/hardware acceptance. Read the
newest validation section and `Rover/artifacts/localization/g6/README.md`;
G1–G5 evidence is retained.
Preserve subsequent review gates; do not request repeat approval for the recorded
algorithm deferral or continuation. No tuning, dependency adoption or mission
accuracy/resource acceptance occurred.

Work sequentially. Explain the intended change before editing, present measured
evidence at each checkpoint, update `localization_validation.md`, and stop for
review before proceeding to the next agreed stage. Get approval for consequential
choices such as a new converter/node, changed interfaces/defaults, dependency
patches, tuning or mission acceptance thresholds. Read-only inspection and
routine work within the authorized stage do not need repeated permission.

The lead wants this work kept focused: reuse existing checks, start with short
smoke runs, and avoid repeated full suites or open-ended investigations. Repeat
checks when changes, failures or a specific unresolved question justify them.
No commit, push, PR or merge is authorized by this handoff.

## Checkout and runtime

- Host repository: `/home/adi-sath/Payload26_27`; ROS workspace: `Rover/`.
- Container mount: `/workspaces/Payload26_27`.
- At handoff preparation, branch was `localization`, HEAD
  `6c749b8` (`Feat more long term testing and error reporting`) at G4 start.
  The working tree was clean when G4 began. Recheck current
  status/HEAD and applicable `AGENTS.md`; preserve all subsequent user changes.
  G5 began at the same HEAD with the uncommitted G4 additions preserved;
  `g5/before/` and its manifest retain that starting state.
  G6 began clean at `1b39cdf` (`Add testing for localization`), which includes
  preceding G work. Current G6 report/tool/doc additions remain uncommitted.
- The existing container was confirmed running as `f3c1455b7984`
  (`brave_hugle`). Recheck availability; do not recreate/delete it by default.
- ROS 2 Jazzy, Gazebo Harmonic, C++17 rover code, Python test/analysis tooling.
  Previous runtime measurements are from an ARM64 development VM/container;
  deployment target is Raspberry Pi 5. Record the actual platform in new results.
- Use the normal Rover overlay. **Do not source the experimental `f-package/ws`
  overlay or enable diagnostic preload/clock wrappers for the G baseline.**

Inside the container, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
ros2 launch Rover/launch/localization_sim_launch.py
```

This is the normal GUI/keyboard entry point, not a headless benchmark command.
The existing scripted mode adds
`input_mode:=scripted script_path:=/absolute/path/motion.yaml`.
An on-demand health observation is:

```bash
python3 Rover/scripts/checks/check_localization.py --timeout 5
```

`--phase sensors` checks sensor/TF readiness separately. These commands are
references for the new agent, not checks rerun while writing this handoff.
Inspect actual launch arguments before adding world/headless options; do not
invent unsupported public arguments. Run managed scenarios serially with private
ROS/Gazebo domains, monotonic wall deadlines and verified child/temp-file cleanup.

## Read first

1. [Component G specification](localization_mvp_handoff.md), section 8, G1–G6.
   Its original final “Begin now with A0 only” instruction is historical; A–F
   have already progressed. Do not restart A0.
2. [Current overall handoff](complete_localization_handoff.md), especially the
   current F closeout and approved decisions. Older PARTIAL F entries are history.
3. [Validation record](localization_validation.md), especially the final
   “Component F closeout with accepted startup limitations,” the preceding
   complete-package follow-up, and E's implementation/tests.
4. [Runtime configuration and interfaces](../../Rover/config/localization/README.md).
5. [Acceleration/replay history](localization_acceleration_handoff.md) only when
   input completeness, aliasing or historical accuracy matters. Do not reopen D2.

Inspect the existing implementation before proposing additions:

- `Rover/scripts/checks/check_localization.py` and `Rover/launch/localization/`.
- `Rover/tests/localization/README.md`, `verify_localization_truth.py`,
  `localization_scenarios.py` and tracked `fixtures/headless-bin/gz`: G2 removes
  G1's dependency on ignored historical scene/headless helpers.
- `Rover/launch/localization_sim_launch.py`, `Rover/launch/cnc_sim_launch.py`,
  `Rover/launch/simulation/view_rover_launch.py`.
- `Rover/tests/localization/verify_wheel_odometry.py`: existing real Gazebo/C&C
  scenarios, native truth capture, common initial alignment, wheel-feedback
  reconstruction, metrics, failure injection and cleanup. Reuse carefully;
  it is an F reference, not already a general G harness.
- Existing `Rover/tests/localization/`, `Rover/tests/sensors/`,
  `Rover/tests/rover_control/`, and `Rover/scripts/checks/` conventions.

## Decisions and contracts to preserve

**Keep 100 Hz IMU and `mapping.imu_time_inte=0.01`.** The lead explicitly chose
“keep 100 hz and proceed.” 1,000 Hz was diagnostic only. D2 remains partially
verified with approved deferral of further sampling/tuning work. Do not resume
those sweeps, change map/filter defaults, clamp pitch, or apply
`Rover/artifacts/localization/d2/PROPOSED-clear-map-deletion-boxes.patch`.

Point-LIO is pinned in `Rover/rover.repos` to
`a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`. Approved patches are 0001/0002/0003,
applied by `Rover/scripts/localization/apply_point_lio_patches.sh`. Preserve
the pin, helper protections and patched checkout; do not reset user edits or
upgrade dependencies as part of validation. Extrinsics/mount transforms come
from the expanded authoritative robot model, not copied constants.

| Interface | Current contract |
| --- | --- |
| `/imu/data` | Dedicated IMU, `imu_link`, 100 Hz, rad/s gyro and m/s² specific force including gravity. |
| `/lidar/points` | Native PointCloud2, `lidar_link`, 11 Hz default, original acquisition stamps. |
| `/odom` | Canonical full 3D body odometry, `odom` / `base_link`; pose/twist and original estimate stamp. |
| `odom -> base_link` | Sole canonical authority is `rover_localization/body_odometry`; pose/stamp match `/odom`. |
| `/localization/imu_odometry` | Enriched native IMU-frame state used by the body converter. |
| `/aft_mapped_to_init` | Legacy native diagnostic semantics; not the downstream body-odometry interface. |
| `/localization/native_tf` | Native estimator TF isolated from canonical `/tf`. |
| `/diff_drive_controller/odom` | Independent measured-feedback wheel reference, 50 Hz; `wheel_odom` / `base_link`, no wheel TF in localization mode. |
| `/rover/cmd_vel` | Existing scripted/keyboard request into C++ gateway. Gateway alone publishes downstream `/diff_drive_controller/cmd_vel`. |

Standalone C&C retains its original `odom` / `base_link` wheel output and TF.
Preserve the authoritative wheel geometry/configuration and 0.5 s controller
command timeout. Do not substitute commanded motion for measured feedback.

Simulation sensor noise is configured zero; raw covariance does not represent
calibrated physical uncertainty. The raw LiDAR has no per-point `time` field.
The existing missing-field warning/fallback was verified on PCL 1.14; do not
introduce an adapter solely to silence it. A dependency change needs revalidation.

Startup readiness is one-shot: eight valid increasing samples, default 0.5 s
freshness and 60 s monotonic wall timeout, sensor/body TF and canonical output
checks. Those are existing functional startup criteria, not mission accuracy
thresholds or proof of complete estimator ingestion. Real pitch/roll are retained.
Time reset requires **Ctrl+C and full bringup restart**; same-epoch pause/resume
is distinct. There is no continuous mission supervisor, automatic switching,
recovery or permission to continue autonomous motion after sensor loss.

## Accepted limitations and prior evidence

- E is implemented and tested. The lead completed visual review successfully;
  do not ask for another GUI check without a new visual change/question.
- F's final single diagnostic confirmed real publication-side startup stalls:
  up to 240 ms wheel stamp gap and 225.960 ms publication-call duration. Both
  lightweight receivers and the original recorder saw the gaps. They preceded
  the IMU exit and first nonzero command. In that run, wheel updates during
  commanded motion were 50 Hz with 20 ms maximum gaps.
- **F is closed by accepted deferral, not by making its failed tests pass.**
  Startup delivery and strict VM timing remain unresolved. Keep whole captures
  and report startup versus later intervals separately without hiding either.
- The experimental controller-manager 4.50.0 timestamp correction is not adopted.
  It builds, passes seven focused cases and improves a controlled wheel gap
  from 354 to 20 ms, but does not solve all publication stalls. Its full upstream
  suite is 20/22 runners passed; strict timing failures also occur with stock.
  No further upstream ROS timing investigation is part of G by default.
- Wheel turning overestimated Gazebo yaw by about 21% in F; covariance remains
  zero/uncalibrated. Slip/physical calibration are not solved by this closure.
- Flat-world translation is poorly observable. Native/canonical freshness and
  a successful initialization do not establish accurate localization.
- Body covariance is provisional/model-based, not empirically calibrated.
  Stale held gyro can cause an enriched estimate to be withheld; do not fabricate
  output or assume complete live sensor ingestion.
- Historical receipt-paced replay did verify 30,512 IMUs and 335 clouds at the
  estimator callback boundary. The preceding replay lost seven IMUs. Neither
  bag/player counts nor matching subscriber counts prove estimator receipt.
  Use the latest validation/acceleration record rather than older memory notes.
- Last existing broad regression checkpoint: 66 colcon-reported checks with
  zero failures; 69 pytest passes / 17 expected skips. These are prior results,
  not newly rerun G acceptance. Failed/negative controls remain failed.

## G1 — first work and first checkpoint

Start by auditing existing truth and comparison code. F already subscribes to
Gazebo `/world/rover_flat/pose/info` (`Pose_V`), selecting `tracked_rover`, and
scores wheel odometry using measured acquisition times. Verify the world datum,
model-root-to-`base_link` relationship and full 3D pose before calling model pose
body truth. Validate both frames and stamps independently of the estimate.

The original G proposal is a test-only `/ground_truth/odom` at configurable
nominal 50 Hz. First determine whether native Gazebo/bridge functionality can
supply it. If a custom converter or changed interface is needed, present the
smallest proposal for approval before implementation. Reuse native offline truth
where useful during the audit; truth must never enter the estimator or compete
on canonical TF. Test tooling must not become a runtime dependency.

Propose one short stationary/straight/turn smoke case using existing scripted
C&C and a feature-rich scene. Reuse retained headless/landmark fixtures if
available, verify their parameters, and keep the default world unchanged.
Check actual movement, common frame/epoch, finite normalized outputs and the
unique canonical TF authority. Use one common initial rigid-pose alignment;
no trajectory fitting that conceals drift. Timestamp interpolation must reject
unsupported gaps and report unmatched samples/coverage. Interpolation limits
are data-validity checks, not bounds/clamps on actual rover attitude or error.

**First checkpoint:** report the chosen/proposed truth path, existing code being
reused, any approval needed, and short-run evidence when execution is authorized.
Do not launch the full long-duration/scenario matrix before this checkpoint.

## Remaining G stages, in order

1. **G2 scenarios:** stationary, straight, reverse, both turn directions,
   square/closed and combined motion; feature-rich, sparse and featureless scenes.
   Optional uneven terrain is separate scope. Start short, then perform the
   specified 15 simulated minute/resource run when its stage is approved. Record
   exact inputs/seeds/config and actual travel; time-based commands do not prove
   traveled distance. A long run needs sufficient actual travel to assess map
   eviction; report missing coverage rather than repeatedly sweeping settings.
2. **G3 scoring/resources:** independently score canonical LIO and wheel against
   truth. Report position RMSE/max/final, wrapped heading/orientation error,
   relative pose error, stationary drift, closure error, final error/travel,
   valid fraction, gaps/age and unmatched coverage. Measure estimator CPU/RSS,
   map growth/eviction, input/backlog loss and simulation real-time factor.
   Define CPU normalization and separate Gazebo from estimator cost. Historical
   final error/travel around 1% is not an agreed mission acceptance threshold.
   Characterize first; obtain approval for accuracy/resource criteria. VM data
   does not establish Pi feasibility.
3. **G4 recording/replay:** selective rosbag2 inputs, clock, static TF, outputs,
   truth and commands with config/platform/QoS metadata. In replay run a fresh
   estimator without Gazebo/live sources; use one clock and necessary static TF.
   Do not replay recorded estimator outputs or competing dynamic TF into active
   estimator namespaces. Truth is offline scoring only. Prove input delivery
   and comparable outputs at the appropriate boundary; do not silently resend,
   restamp or invent measurements to claim completeness.
   The short G4 checkpoint is now characterized: see the new recording/replay
   helpers and README. GDB reads existing counters in the unchanged installed
   binary after drain; no dependency tracing patch or older D2 binary is used.
   Remaining live capture gaps/output skips are retained for review.
4. **G5 faults:** reuse E/F containment checks; add only missing delay/drop,
   malformed-input, reset and overload characterization needed for G. Distinguish
   process liveness, sensor health, readiness and ongoing valid estimates.
   Preserve independent healthy streams and report staleness honestly. Physical
   encoder stale-feedback handling, automatic fallback/recovery and degraded
   autonomous driving policies remain separate designs.
   The short G5 checkpoint now adds test-only dropped IMU, 0.75 s delayed LiDAR,
   individual wrong-frame sensor cases and accelerated-input stress. All four
   live runs use zero commands. Source/raw independence, health, liveness and
   output freshness are distinct. Wrong-frame output gating and stress IMU
   callback loss remain measured limitations; neither was fixed or accepted as
   mission behavior. Stop before G6.
5. **G6 report/review:** JSON/CSV metrics, plots, exact commands, versions,
   scenarios/config hashes, raw artifacts and genuine outcomes. Record limits
   and coverage, update validation/docs, run relevant checks, and stop for final
   acceptance. Do not label all localization/hardware work complete by inference.
   The final review package is now prepared in the linked report and ignored
   `g6/report-final/`. Hash-verified source data yields 16 scenario/stream rows,
   selective replay/fault evidence and trajectory figures. Required build/test
   commands ran; the initial C&C logging regression is retained despite a passing
   isolated rerun. No acceptance threshold or production fix is inferred.

G's existing-baseline characterization does not reopen the deferred D2 tuning,
sampling or map/rate sweeps. If a G finding requires one of those changes, stop
at that decision with evidence and a concrete proposal.

## Artifacts, checks and preservation

`Rover/artifacts/` is Git-ignored local evidence, not committed runtime logic.
Retain prior evidence; use fresh scenario/output names. Large bags/builds stay
there or in explicitly agreed storage. Do not delete evidence or overwrite
failed runs to obtain a green report. Useful existing locations:

- `localization/e2/`: canonical conversion, covariance, faults and preservation.
- `localization/f/`: original wheel verification and headless scenario records.
- `localization/f-startup/`: timing traces and earlier isolated prototype.
- `localization/f-package/`: complete experimental package, combined draft patch,
  upstream suites and five F motion/fault runs. **Not the G baseline overlay.**
- `localization/f-closeout/`: final publication/receiver evidence and accepted
  closeout, especially `checkpoint-summary.json` and `analysis.json`.
- `localization/a0/headless-bin/gz`, `localization/d2/course-bin/gz`: retained
  headless/landmark helpers used by the F probe. They may be absent in a clean
  clone; inspect rather than treating them as installed production features.
- Historical replay artifacts referenced by the acceleration handoff, including
  `localization/d2-acceleration/` when retained.

Use existing build discovery scoped to `Rover/src`, not the whole repository
with ignored experimental workspaces. Examples from inside `Rover/`:

```bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --base-paths src
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
```

From repository root, choose relevant pytest files under `Rover/tests/sensors/`
and `Rover/tests/localization/`; do not unnecessarily duplicate tests already
run through colcon. The body-odometry executable tests receive their executable
path from CMake; default pytest skips are not evidence of runtime success.
Build/test as required by actual G changes; this handoff is not an instruction
to repeat all prior builds, upstream dependency suites or GUI checks immediately.

At each stage preserve source/dependency hashes and distinguish fresh evidence
from historical results. If the session must stop, leave a concrete restartable
checkpoint with completed work, unresolved choices and the next allowed action.
