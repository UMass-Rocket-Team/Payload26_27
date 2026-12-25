# Navigation D: fresh-agent handoff for the velocity fix proposal

## Current fresh-agent restart

Use the [clock-delivery remediation handoff](navigation_component_d_clock_delivery_handoff.md).
It consolidates the implemented eight-patch candidate, passing static gates,
failed lane, exact clock-path evidence, source/binary identities, runtime commands
and the next bounded assignment. The estimator implementation approval is already
satisfied. The candidate remains default-off and D remains PARTIAL.

The checkpoints below retain history; the linked handoff is the current restart
assignment for an agent with fresh context.

## Previous checkpoint: bounded repair validation

Read the [startup, sparse-scan and executor repair report](navigation_component_d_wheel_repair_report.md)
first. The user approved proceeding with these repairs, disarmed qualification,
and conditional first-lane/isolated-turn checks. Do not request the same approval
again. Reviewed patches 6–8 are implemented; 46 C++ cases and 22 patch/scorer
cases pass. The eight-patch control and both aided complete stationary windows
pass. The first-lane retry fails: a frozen ROS clock produces duplicate Nav2
stamps, followed by a burst overflowing the unchanged IMU intake. A passive
diagnostic then reproduces stopped ROS clock delivery while native clock and
ROS IMUs continue advancing. The clock delivery fault is narrowed but remains
unfixed. No motion is accepted; turns were not run. Earlier failures remain
failures, including 44 estimator-side missing IMUs in the seven-patch attempt.

Current exact source, binary identities, artifacts and remaining gates are in
that report and the artifact root's `WORKING_STATE.md`. The next assignment is
to instrument the existing native-to-ROS clock bridge path, retaining the
150 ms/256-sample limits and the qualified geometry implementation.
Preserve all dirty work
and recordings. D remains PARTIAL, defaults remain off, and full-route testing,
default adoption and E/F/G remain outside this continuation. The checkpoints
below are historical; their initial implementation approval is already satisfied.

## Latest checkpoint: disarmed qualification diagnosis

December 23, 2026, after the user authorized continuation: read the
[disarmed qualification report](navigation_component_d_wheel_qualification_report.md)
first. Three complete serial attempts establish intermittent startup input
failures and repeatable normal-coverage rejection. One instrumented input
window passes; **no geometry or wheel update is qualified**. The first gate's
implementation approval remains satisfied. The next review is the concrete
startup-admission/normal-estimation candidate described in that report, before
any motion. D remains PARTIAL and defaults remain off. The prior checkpoint and
proposal below are historical context, not instructions to repeat old approval.

## Current checkpoint after approval

December 23, 2026: the user explicitly approved the default-off first
implementation gate. It is implemented, but **the candidate disarmed input
qualification failed before motion**. Read the
[wheel-aid implementation report](navigation_component_d_wheel_aid_report.md)
first for the current source, tests, retained failure, binary identities,
preservation limitation and exact next decision. The baseline input check
passes; candidate intake overflows and raw geometry remains unqualified.
No lane, turn or full route was run. Defaults remain off; D remains PARTIAL.

The proposal/approval wording below records the preceding checkpoint. Its
request to obtain the initial architecture approval is satisfied; do not ask
for that same approval again. The present review boundary is whether to
continue the bounded disarmed input/evidence remediation described in the
new report. The original constraints and earlier failed evidence remain valid.

December 23, 2026. Repository `/home/adi-sath/Payload26_27`, branch `navigation`.
Verified HEAD at handoff creation: `6e0f3baa5a75cfb498319a7bc61baa72c1a2052c`
(`localization improvement`); the worktree was clean before this documentation
update. That commit includes the investigation, **not an implemented velocity
fix**. Recheck status and HEAD rather than assuming this snapshot remains current.

**This is the current restart assignment, superseding the geometry-first
assignment in the older [D fix handoff](navigation_component_d_fix_handoff.md).**
Component D remains **PARTIAL / not accepted**. A–C passed only their documented
scopes; E/F/G have not started. This handoff changes no runtime behavior.

## What the next agent is being asked to do

Continue D remediation from the completed velocity investigation. The user
authorized investigation until a cause and concrete proposal could be supported;
that work is complete. The proposed wheel-aided estimator change below has
**not been approved for implementation or default adoption**. The current user
request was to prepare this handoff, not implement that architecture.

First read the evidence, preserve the checkout, and explain the bounded candidate
and its validation plan in plain language. If no later instruction explicitly
approves this estimator proposal, finish read-only design preparation and obtain
that decision before changing localization behavior or feedback sources. If the
user explicitly approves it, implement only the first gate below, report its
results and limitations, and stop for review. Do not ask again for an approval
already given in the fresh conversation.

Read in this order:

1. This handoff and the [velocity cause report](navigation_component_d_velocity_cause_report.md).
2. The [failed distributed full route](navigation_component_d_distributed_route_report.md).
3. The [distributed-contact isolated pivot results](navigation_component_d_distributed_drive_report.md).
4. The [navigation MVP scope and criteria](navigation_mvp_handoff.md), then the
   [original D investigation](navigation_component_d_investigation.md) and
   [package README](../../Rover/src/rover_navigation/README.md).
5. Consult the [failed symmetric-drive experiment](navigation_component_d_symmetric_drive_report.md)
   and [geometry review](navigation_component_d_geometry_review.md) for historical
   model decisions; do not restart their superseded assignments.

## Findings and the remaining failure

The rover reaches the first lane endpoint, but localization reports motion after
the physical rover stops. Navigation consequently cannot confirm its existing
stopped condition. The incorrect velocity originates in Point-LIO's internal
filter state, rather than the body-odometry adapter or an outgoing frame conversion.

Point-LIO propagates velocity using
`R_est * (acceleration_measured - bias_est) + gravity_est`. A small attitude error
projects gravity horizontally, creating fictitious acceleration. LiDAR updates
counteract much of the propagated drift while the velocity state remains biased.
Position and velocity are separate states, so a close endpoint does not establish
correct stopped feedback. This is an observed estimation mechanism, **not an
identified arithmetic typo**. The individual LiDAR correspondences that first
induce the tilt have not been uniquely isolated.

| Checkpoint | Evidence and scope |
| --- | --- |
| Original front-drive / four driven rollers | Body displacement during a 90° pivot remains about 10.7–10.8 cm; endpoint gate fails. |
| Opt-in twelve driven rollers | Isolated left/right pivots pass unchanged guards: actual displacement 0.021508 / 0.021529 m; estimated error 0.018394 / 0.020429 m; heading error 1.653° / 1.788°. One trial per direction; no full-route acceptance. |
| Full distributed route | First FollowPath aborts, status 6 / error 105, “Failed to make progress”; no Spin or later lane. Estimated / physical first-lane errors 0.002545 / 0.005915 m. After commanded zero, canonical speed remains 0.031727–0.032040 m/s while offline actual motion is zero. |
| Output conversion | 362 exact same-stamp enriched/canonical linear vectors match exactly; native-to-enriched rotation also matches to numerical precision. Adapter replacement is unsupported as the remedy. |
| Stock 100 Hz IMU | Acquisition misses native acceleration pulses: actual start/braking changes are about ±0.15 m/s, published acceleration integrals approximately zero. This is an input defect, measured on the twelve-roller model. |
| 1,000 Hz IMU, depth 5 | 1,396 of 22,640 samples missing at filter callback, about 6.17%; maximum gap 25.000001 ms. LiDAR processing shares the callback thread. |
| 1,000 Hz IMU, depth 2,000 | All 25,696 samples accepted; first action still aborts and late false speed is 0.035905–0.040243 m/s. Complete input alone does not fix it. |
| Complete-input state trace | All 29 late stopped samples report 0.043446–0.047717 m/s. Across the entire predefined 37.076–39.674 s window, attitude projection contributes −0.247743 m/s, bias +0.099650, gravity error +0.005992; net propagation −0.142101 versus LiDAR updates +0.146494 m/s. Raw measured acceleration contributes approximately zero. |

The state trace supports gravity leakage through roughly half a degree of tilt.
The prediction-equation residual is at most 2.7e-16 m/s in that window, with no
negative prediction intervals. A smaller braking integration discrepancy remains:
prediction-weighted raw impulse is about −0.154971 m/s versus −0.150000 physically.
Complete receipt is not a claim of exact integration or general SLAM accuracy.

Rejected as complete fixes: increasing IMU rate, native-rate averaging before
100 Hz transport, enlarging the queue, and freezing ideal bias/gravity calibration.
All retain late false velocity. The averaging prototype also has a reported
20 ms recorder gap. The fixed-calibration counterfactual reaches about
0.0618 m/s at rest and its action deadline; it is not recommended for deployment.

The earlier continuous motor-response idea addresses acceleration capture. It
does not explain away the remaining filter error with complete inputs. The
existing front-only motor-response plugin is incompatible with distributed
drive, including zero-tau instrumentation mode; launch rejects that combination.
Do not silently combine or extend these profiles. See the separate
[motor-response closeout](simulation_motor_response_closeout.md) for its accepted
limitations; its acceptance does not qualify navigation or this estimator fix.

## Proposed correction: low-speed measurement inside the filter

Propose a **default-off, covariance-aware wheel-aided velocity observation inside
localization**. Preserve Point-LIO pose and the canonical output contracts.
Constrain the internal velocity and coupled state/covariance using independently
qualified measured motion. An outgoing twist overwrite would hide the bad state.

- Derive measured speed from actual joint/encoder feedback and model geometry.
  Align acquisition and receipt times; account for wheel-odom averaging/delay.
  Compare gyro motion and LiDAR pose change, with slip/quality/degeneracy checks.
  Stale, missing, inconsistent or old-epoch evidence is unavailable.
- Distinguish **measured low speed** from **independently qualified rest**. RPP
  can keep requesting its 0.005 m/s minimum approach speed while biased feedback
  blocks StoppedGoalChecker. Waiting for exactly zero wheels before any update
  can leave that deadlock intact. Use measured nonzero speed during a qualified
  slow approach; permit a zero-velocity observation only with stronger rest evidence.
- Separately qualify IMU acquisition before downsampling and bounded queue/processing
  behavior. A depth of 2,000 established a diagnostic counterexample; it is not
  automatically an acceptable production latency/backlog policy.

Do not infer rest from commands, substitute wheel odometry unconditionally,
inject simulation truth, loosen guards or enable defaults. Wheel slip, blocked
spinning wheels, externally sliding/coasting motion, feature-poor LiDAR,
calibration uncertainty and correlated observations require explicit treatment.

Feasibility evidence is **not a qualified detector**: wheel-odom low-speed forward
error in the failed route has P95 0.000712 m/s but a transient maximum of
0.014793 m/s. Offline wheel/gyro/pose checks identify 42 near-stationary windows
in that route; the same naive classifier falsely qualifies one borderline window
in the separate state trace, at actual speed 0.010219 m/s. Do not ship those
thresholds or label them verified rest.

## First implementation gate, only after approval

1. Define the measurement frame, observation equation/Jacobian, covariance and
   correlation assumptions, evidence requirements, timestamp alignment, bounded
   buffering and rejection/epoch behavior. Resolve input fidelity as an explicit
   opt-in validation profile; keep the original filter for comparison.
2. Implement only the default-off helper, validity checks and filter update.
   Integrate any vendor change through the pinned reviewed patch workflow below.
3. Test moving/slow/rest/reverse transitions, turns, blocked wheel spin,
   zero-wheel body sliding, slip/disagreement, stale/missing messages, clock
   resets, alignment, uncertainty and covariance validity. Verify no false zero
   during motion, stale measurement reuse or unintended default change.
4. Run the original first lane with verified input fidelity and its complete
   stopped window, then isolated turns with slip/gating checks. Retain all
   failures and full recording windows. Separate action success, physical motion,
   estimated feedback and stopped acceptance in the results.
5. Give a substantive brief and stop for review **before another full route**.
   Only after this gate passes and is reviewed should the original whole route
   be attempted. Default adoption and E/F/G remain separate decisions.

The brief must explain what changed, how it addresses the measured mechanism,
tests and quantitative results, failures repaired, unresolved limitations, and
the exact next decision. The user explicitly requested more explanation than
a short status label. Do not claim that this proposal resolves every D blocker.

## Runtime contracts and source map

Localization: LiDAR/IMU → Point-LIO active IMU-input filter (`kf_input`) → enriched
`/localization/imu_odometry` → `rover_body_odometry` → canonical `/odom` and sole
canonical `odom -> base_link`. Native Point-LIO TF is remapped to
`/localization/native_tf`; wheel odometry stays separate. No new canonical TF owner.

Control: distinct manual/scripted/Track/Spin inputs → selector, sole
`/rover/cmd_vel` publisher → existing gateway, sole
`/diff_drive_controller/cmd_vel` publisher → controller / gz_ros2_control / joints.
Keep original `TwistStamped` acquisition stamps and `base_link` frame; never run
another standalone C&C command source in the same domain.

| Contract | Preserve |
| --- | --- |
| Estimated endpoint / heading | 0.05 m / 5° |
| Stationary full linear / angular norms | 0.01 m/s / 0.03 rad/s |
| Advancing acquisition-and-receipt stationary dwell / settle deadline | 0.2 s / 3 s |
| Pose acquisition / receipt maximum age | 0.3 s / 0.3 s |
| Selector/source/heartbeat and gateway freshness / drivetrain timeout | 250 ms / 500 ms downstream |
| Nav2 rate / translation / Spin | 20 Hz / 0.15 m/s / 0.5 rad/s; minimum approach 0.005 m/s |
| Route | Three 2.4 m lanes, 0.8 m spacing; five translations, four Spins; nominal 8.8 m translation |
| Separate provisional physical objectives | Straight cross-track P95 ≤0.10 m; mission endpoint ≤0.10 m / 10° |

Strict freshness, future-stamp, acquisition/receipt ordering and epoch guards
remain in force. Ground truth/native physics/contact traces are recorder/offline
only, never runtime navigation/localization/control inputs. The D fixture uses
synthetic known-free space, not actual perception or free-space qualification.
Perception clearing remains disabled. No hardware-readiness claim is established.

Paths below are relative to `Rover/`:

| Area | Files / precautions |
| --- | --- |
| Vendor output and patch workflow | `patches/point_lio/0003-export-rover-imu-odometry.patch`; `scripts/localization/apply_point_lio_patches.sh`. Vendor is pinned to `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`; script accepts only exact reviewed patch prefixes. Do not bypass it with unrelated vendor edits. |
| Filter inspection | `src/external/point_lio/src/{laserMapping.cpp,Estimator.cpp,Estimator.h}`; `include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp` inside that vendor checkout. |
| Canonical adapter | `src/rover_localization/cpp/body_odometry.cpp`, `src/rover_localization/include/rover_localization/odometry.hpp`. |
| Localization settings | `config/localization/{point_lio.yaml,point_lio_sim.yaml}`, `config/sensors/imu.yaml`, `launch/localization/{point_lio.launch.py,calibration.py}`. |
| Distributed model | `launch/{drivetrain_geometry.py,robot_model.py,localization_sim_launch.py}`, `launch/simulation/view_rover_launch.py`. Twelve driven rollers, six per side; original defaults off. Model tests in `tests/sensors/test_distributed_drive.py`. |
| Runtime fixture | `tests/navigation/{authority_sim.launch.py,run_authority_sim.py,authority_fixture.py,run_authority_pivot.py}`. `PivotRig` supplies recording facilities; full route uses original `SegmentTracker`, never `PivotTracker`. |
| Full-route runner / offline score | `tests/navigation/{run_distributed_authority_route.py,score_authority_sim.py}`; passive observer in `tests/navigation/pivot_observer/`. |

The distributed proxy model preserves configured total mass, COM and locked-joint
aggregate inertia; it does not qualify real belt traction. Actual perception
launch remains baseline; recognizing twelve contacts in its geometry helper is
not integrated candidate-perception acceptance.

## Evidence to preserve and use

All roots below are under `Rover/artifacts/navigation/`, ignored/local and
**unavailable in a clean clone**. Transfer them explicitly before moving machines.

| Root | Purpose |
| --- | --- |
| `component-d-investigation-20261222T223724805813Z/` | Original D failures and preservation snapshot. |
| `d-symmetric-drive-20261223T013656346614Z/` | Retained failed four-driven-roller trials. |
| `d-distributed-drive-20261223T050321138710Z/` | Isolated twelve-roller pivot passes. |
| `d-distributed-route-20261223T053510116917Z/route-1/` | Failed full route: `summary.json`, `offline-score.json`; parent contains `feedback-audit.json` and `audit_feedback.py`. |
| `d-velocity-cause-20261223T062555272560Z/` | All eleven velocity diagnostics, raw recordings, analysis scripts, isolated source/build/install and versioned binaries. |
| `d-fresh-handoff-20261223T162101278084Z/` | This documentation checkpoint's initial status/diff/untracked inventory, tracked-file hashes, prior documents and preservation verification. |

In the velocity root, start with `trial-outcomes.json`, then:

- `stock-100hz-3-analysis-v3.json`: native versus sampled acceleration.
- `traced-1000hz-depth5-1-analysis-v2.json`: **corrected** callback losses.
  The old exact-nanosecond matching output overcounts loss; float timestamp
  conversion produces a bounded 1 ns truncation. This offline normalization
  does not relax runtime timestamp policy.
- `traced-1000hz-depth2000-1-analysis.json`: complete receipt with continued failure.
- `state-1000hz-depth2000-1-analysis.json` and
  `state-1000hz-depth2000-1-receipts.json`: state mechanism and complete-input check.
- `route-1000hz-1-analysis.json`, `averaged-100hz-2-analysis-v2.json`,
  `fixed-calibration-1000hz-1-analysis.json` and its `-receipts.json` counterpart:
  retained alternative/counterfactual results.
- `stationarity-evidence.json`, `wheel-evidence.json`: feasibility and false
  qualification limitations. `preservation-check.json` and `container-final.json`
  record the investigation's preservation and stopped-container state.

All eleven trials remain, including pre-motion discovery/launch/clock failures,
an interrupted stock run, and an incomplete diagnostic-revoke window. The full
trial table is in the velocity report. `COLLECTED` means recording completed,
not a passing navigation or stopped gate. Do not discard failed trials or crop
a later passing interval into a whole-run pass.

**Binary trap:** trial launchers reused `diagnostic-install`; its last executable
is the fixed-calibration counterfactual. For reproduction use `binary-manifest.json`
and the matching archived `receipt-only-pointlio_mapping`,
`state-trace-pointlio_mapping` or `fixed-calibration-pointlio_mapping`, with its
source/instrumentation diff. Do not assume the current overlay is an earlier
trial's binary or source it as the baseline. `baseline-pointlio_mapping` is also
archived. Artifact-local `COLCON_IGNORE` prevents accidental package discovery.

Vendor source was unchanged by the investigation. Baseline-generated
`Log/{mat_out.txt,pos_log.txt,imu_pbp.txt}` files were backed up, each trial's
logs retained and original logs restored. Preserve this distinction in future runs.

## Restart and reproducibility precautions

Inspect applicable `AGENTS.md` files before edits. None was found at this
checkpoint. Snapshot current `git status --short`, HEAD, tracked diff, untracked
paths, and copies/hashes of affected files to a **new ignored artifact folder**.
Do not reset, clean, discard, overwrite, commit or delete existing work/evidence.
Earlier handoffs describe dirty files that are now committed; inventory current
state instead of treating those old lists as current. Check the ignored vendor
checkout separately; a clean outer repository does not prove a clean vendor.

Use the existing ARM64 Jazzy/Gazebo Harmonic container `thirsty_easley`
(`7568f46f9e2f`). The investigation's final audit records it stopped; it was not
started for this documentation update. Verify state before a later runtime gate.
The host repository mounts at `/workspaces/Payload26_27`. Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
source /workspaces/Payload26_27/Rover/install/local_setup.bash
cd /workspaces/Payload26_27/Rover
```

Use `colcon build --base-paths src` with explicitly selected packages, so artifacts
are not discovered. Runtime trials must be serial, isolated with ROS domain 219
and a unique Gazebo partition; fixture seed is 42. Recorded versions include
diff_drive_controller 4.43.1, gz_ros2_control 1.2.20 and Nav2 1.3.14. Recheck the
installed versions if rebuilding or changing the environment.

Existing full-route reproduction command, **for a later authorized gate**, not
an instruction to rerun it before the estimator decision:

```bash
python3 tests/navigation/run_distributed_authority_route.py --output NEW_TRIAL_DIRECTORY
# After cleanup, including a failed runner exit, preserve old scoring:
python3 tests/navigation/score_authority_sim.py NEW_TRIAL_DIRECTORY --output NEW_SCORE_JSON
```

Use new paths every time. `ros2 param dump --no-daemon --spin-time 2 --timeout 5 NODE`
avoids stale CLI graph discovery. Blocking diagnostic calls do not pump the
fixture clock; resume fresh disarmed feedback and pass the existing readiness
checks before arming. Never backdate requests, weaken timestamps or automatically
retry ambiguous lifecycle mutations. Query their outcome and retain failures.

Remaining separate blockers include the 1 ms future-selected-command / clock
callback-order race, intermittent lifecycle response failures, and the original
C&C whole-suite gateway-timeout/logging regression. Do not silently waive them.
Prior 278 direct pytest passes and four-package builds belong to the model
checkpoint, not a newly run velocity-fix regression. No software tests or new
simulation were required for this documentation-only handoff.

## Copy into a fresh chat

> Read `docs/rover_docs/navigation_component_d_velocity_fix_handoff.md` and its
> linked velocity cause report in `/home/adi-sath/Payload26_27`. Continue Component
> D only. Preserve the checkout and all ignored evidence before edits. Geometry
> remediation already reached scoped twelve-roller pivot passes; the full route
> failed on biased upstream velocity. The wheel-aided low-speed filter update is
> proposed, not approved or implemented. First review the evidence and explain
> the concrete bounded design, unresolved choices and first validation gate;
> obtain the architecture decision before implementation unless I explicitly
> approve it in this chat. Preserve frames, timestamps, thresholds, defaults and
> offline-only truth. Give a detailed evidence-based brief after the authorized
> gate and stop for review before the full route or E/F/G.
