# Navigation Component D remediation: fresh-agent handoff

**Current restart, December 23, 2026:** use the
[clock-delivery fresh-agent handoff](navigation_component_d_clock_delivery_handoff.md).
The approved opt-in wheel-aided filter and subsequent repairs are implemented;
static gates pass, but the lane fails on input delivery. D remains PARTIAL / not
accepted. The geometry-first assignment, old approval wording and dirty-file
inventory below are historical; do not restart them as the current task.

December 22, 2026. Repository: `/home/adi-sath/Payload26_27`, branch
`navigation`, HEAD `b78751de36eb99aa70eae23a8438a083112f3d2e`.

**D is a PARTIAL implementation checkpoint; its controlled physical route gate
failed and is not accepted.** A–C passed their documented scoped checks, as the
lead confirmed. E/F/G have not started. This handoff records the completed
investigation and the next bounded remediation work; creating it changed no
runtime behavior or acceptance criteria.

Continuation: [drivetrain/reference decision review](navigation_component_d_geometry_review.md)
audits the current URDF/SDF and roller interfaces, reproduces the retained pivot
failure, and compares concrete remedies. It recommends an opt-in symmetric
roller-drive experiment, pending the lead's model/reference decision; no
candidate runtime change or new physical acceptance is implied.

Previous continuation: [symmetric-drive implementation and failed pivot gate](navigation_component_d_symmetric_drive_report.md).
The user authorized the opt-in candidate. It is implemented, but rear actuation
does not fix the roughly 10.7–10.8 cm body displacement in either direction.
Passive contact traces confirm that all four rollers contact the floor at the
correct positions; measured lateral slip still favors a front-axle pivot.
Keep the candidate/default distinction and failed trials. Review the report's
next contact-model/reference decision before choosing a different remedy.

Previous continuation, December 23: [distributed-contact implementation and isolated pivot gate](navigation_component_d_distributed_drive_report.md).
The user authorized the proposed six-contact-rollers-per-side experiment.
Both isolated directions pass the unchanged endpoint, heading and stopped
guards; recorded body displacement is about **2.15 cm**, versus the retained
four-roller results of about 10.8 cm. The profile is opt-in/default-off;
**D remains PARTIAL / not accepted**. Stop for review before the full route
gate or default adoption. Separate feedback/timestamp/lifecycle blockers remain.

Previous continuation, December 23: [distributed-contact full-route attempt](navigation_component_d_distributed_route_report.md).
The user approved the full controlled-route gate. **FAIL:** the first FollowPath
aborted with “Failed to make progress” before any Spin. At that abort, the
first-lane endpoint error was about 2.55 mm estimated / 5.91 mm physical, but
canonical velocity remained above the 0.01 m/s stopped threshold. After
commanded zero, offline native motion was zero while canonical linear speed
remained 0.0317–0.0320 m/s; same-stamp enriched upstream linear feedback matches
canonical feedback exactly. No guard was loosened and no runtime source changed.
The isolated pivot passes remain scoped passes; D remains PARTIAL / not accepted.
The **next bounded remediation target is upstream stopped-velocity feedback**,
before another full-route attempt. The original geometry assignment below is
historical context; do not rerun it or choose another model/reference remedy
as if the distributed-contact checkpoint had not occurred. Stop for review
before changing localization behavior, feedback sources, defaults or criteria.

Latest continuation, December 23: [velocity cause investigation and fix proposal](navigation_component_d_velocity_cause_report.md).
The user authorized investigation until a cause and concrete proposal could be
supported. Passive filter traces now locate the remaining false velocity in
Point-LIO's gravity projection through erroneous tilt, with LiDAR corrections
counteracting propagation while velocity remains biased. This persists with
complete 1,000 Hz IMU receipt; neither increased rate, interval averaging,
larger queues nor fixed ideal bias/gravity calibration alone is a fix.
Stock 100 Hz acceleration aliasing and five-message IMU queue losses are also
measured, separate input defects. The report preserves all eleven diagnostics,
including setup/clock failures and unsuccessful counterfactuals.

**Proposal only:** an opt-in, covariance-aware wheel-aided low-speed velocity
measurement inside localization, with zero-velocity updates only at independently
qualified rest and explicit LiDAR/IMU/slip/freshness checks. Preserve canonical
frames, timestamps and guards; do not overwrite outgoing twist or infer rest
from commands. No production estimator, output patch, sensor configuration or
default changed. Review this measurement/estimator architecture before implementing
it; the diagnostic artifacts are not an adopted fix. D remains PARTIAL / not accepted.

## Assignment and first action

Continue **Component D fixes only**, preserving the entire uncommitted worktree
and all failed evidence. Explain the next fix's scope before editing, implement
and validate that bounded part, give a component brief with evidence and
limitations, then stop for review. Do not silently proceed through several
architecture decisions or into E/F/G.

Begin with the **drive-axle/body-reference mismatch**. It is a structural
barrier to the existing pivot endpoint guard even with perfect localization.
Inspect the actual geometry and present concrete remedies and their effects
before choosing an unresolved model/reference architecture. Routine inspection,
reproduction and compatible D bug fixes can proceed within the authorized
scope. Obtain lead approval before changing accepted geometry/frame contracts,
strict timestamp policy, feedback sources, defaults or requirements. A request
to fix D does not choose those unresolved designs for the lead.

Read in this order:

1. This handoff and the [completed investigation](navigation_component_d_investigation.md).
2. The [original D implementation/gate report](navigation_component_d_report.md),
   including retained failures. The investigation corrects its earlier
   overly broad uncertainty about the stopped-feedback blocker.
3. The [approved navigation MVP handoff](navigation_mvp_handoff.md), which owns
   scope, parameters and acceptance criteria.
4. The [A](navigation_component_a_report.md),
   [B](navigation_component_b_report.md) and
   [C](navigation_component_c_report.md) reports, then the
   [current package README](../../Rover/src/rover_navigation/README.md).
5. Relevant implementation/configuration and evidence listed below. Consult
   [motor-response closeout](simulation_motor_response_closeout.md) if testing
   actuator/IMU hypotheses; its acceptance does not qualify navigation tracking.

## Preserve the current checkout

Most D implementation files are **untracked**. `git diff` alone misses them.
At handoff creation, tracked modifications are only:

- `Rover/src/rover_navigation/CMakeLists.txt`
- `Rover/src/rover_navigation/README.md`
- `Rover/src/rover_navigation/package.xml`

Existing untracked work includes `Rover/launch/navigation/`; the three Python
authority modules; the authority fixtures, tests, simulation runners and
scorers; five investigation tools; and the D report/investigation documents.
This handoff is another new document. Inventory the exact current list rather
than assuming this description is an exhaustive future status.

Before any edits, capture `git status --short`, tracked diff, untracked paths
and file hashes/copies into a **new** ignored artifact directory. Inspect
applicable `AGENTS.md` files again; none was found during this checkpoint.
Do not reset, clean, discard, overwrite, commit or delete existing work/artifacts.

The investigation's initial snapshot is under
`Rover/artifacts/navigation/component-d-investigation-20261222T223724805813Z/`:
`initial-status.txt`, `initial-tracked.diff`, `initial-manifest.json`, `before/`.
Its `preservation-check.json` verifies all 34 inventoried files: runtime and
tests were unchanged; the original D report alone received an additive
investigation/correction pointer. Final manifests and `after/` retain the
resulting state. Artifacts are ignored local files, **not available in a clean
clone**. Preserve or explicitly arrange their transfer before moving checkout.

## Current implementation and contracts

Paths in this section are relative to the repository root.

| Area | Current files / behavior |
| --- | --- |
| D pure authority | `Rover/src/rover_navigation/python/authority.py` |
| D ROS selector and control client | `Rover/src/rover_navigation/python/authority_ros.py` |
| C action-to-D bridge | `Rover/src/rover_navigation/python/authority_tracking_ros.py` |
| Opt-in integrated launch | `Rover/launch/navigation/authority.launch.py` |
| Existing C tracker/action clients | `Rover/src/rover_navigation/python/tracking.py`, `tracking_ros.py` |
| Tests and diagnostic runners | `Rover/tests/navigation/` |
| Shared approved configuration | `Rover/config/navigation/`, `Rover/config/rover_control/cnc.yaml` |
| Existing gateway | `Rover/src/rover_control/cpp/command_gateway.cpp` |
| Model / drivetrain | `Rover/models/test_diff_drive_xacro.urdf`, `Rover/config/drivetrain/tracked_rover_controllers.yaml` |
| Canonical body odometry | `Rover/src/rover_localization/cpp/body_odometry.cpp`, `include/rover_localization/odometry.hpp` within that package |

The integrated command path is distinct manual/scripted/Track/Spin inputs
(`/navigation/input/manual`, `/scripted`, `/track`, `/spin`) → selector, sole
publisher of `/rover/cmd_vel` → existing gateway, sole publisher of
`/diff_drive_controller/cmd_vel` → existing drivetrain. Do not launch standalone
C&C alongside this boundary in the same domain. No new wheel-command publisher,
controller, smoother or independent TF owner.

Launch is disarmed. Select and arm are separate explicit operations. Revocation
inhibits, issues a deliberate zero target, and cancels/faults active tracking;
gateway ramp-down is distinct from selector zero and physical stopping. New
authority requires terminal action acknowledgment and a new advancing stopped
dwell. Manual additionally requires a post-transition neutral message and
explicit arm. Traffic never causes implicit takeover or automatic resume.

Accepted velocities retain original `TwistStamped` stamps and `base_link`
frame and are forwarded once. Generations/action tokens fence trusted internal
control callbacks. **Velocity messages contain no action ID**: newly stamped
rogue traffic from an old action on a reused source cannot be identified by
token. Keep this limitation visible; terminal server behavior is trusted.

`/navigation/authority` uses `rcl_interfaces/srv/SetParametersAtomically` as an
internal typed request envelope, not parameter mutation or a permanent mission
API. Operations are `status`, `select`, `arm`, `bind`, `terminal`, `heartbeat`,
`revoke`; see README for fields/examples. It is not an authenticated boundary.
D has an independent expiring harness heartbeat guard; F's full health,
reference-reset, progress and recovery integration is still out of scope.

Preserve the shared configuration rather than duplicating constants:

| Contract | Current setting |
| --- | --- |
| Canonical reference | `odom`, `base_link`; existing body-odometry TF ownership |
| Pose acquisition / receipt maximum age | 0.3 s / 0.3 s |
| Stationary full linear / angular norms, advancing dwell | 0.01 m/s / 0.03 rad/s, 0.2 s |
| Estimated endpoint / heading | 0.05 m / 5° |
| Tracker settle deadline | 3 s |
| RPP / Spin | 20 Hz, 0.15 m/s translation, 0.20 m lookahead; 0.5 rad/s Spin |
| Gateway bounds | ±0.30 m/s, ±0.75 rad/s; ±0.30 m/s², ±0.75 rad/s² |
| Gateway source / downstream watchdog | 250 ms / 500 ms; downstream uses simulation time |
| Authorization refresh / expiry | 20 Hz / 250 ms, independent of command freshness |
| Controlled route fixture | Three 2.4 m lanes, 0.8 m spacing; five Tracks, four Spins |

Stock actuator response remains off; IMU remains 100 Hz; LiDAR remains 180×11
at 11 Hz. The accepted opt-in two-stage 50 ms motor response still had
0.700162338 m peak pose disagreement against a failed 0.50 m localization
scorer. Do not enable it as an assumed D fix or claim it already solved accuracy.
Perception clearing stays disabled. Physical D trials use C's synthetic
known-free map, not qualified sensed free space. Truth is strictly offline.

## Confirmed failures and what remains unknown

### 1. Structural pivot/reference-point mismatch — address first

The diagnostic `route-cli-1` completed the first FollowPath and stopped dwell,
then completed its first Spin and stopped dwell, then faulted with
`estimated endpoint outside tolerance`. No connector/later lane ran. Later
verified stopping did not clear FAULT.

The captured model places its driven front axle **0.075 m ahead of `base_link`**;
rear rollers are passive. Fixed chassis transform is identity. Expanded-SDF
audit independently confirms native model pose corresponds to `base_link`.

| Measurement | Result |
| --- | --- |
| Actual rotation | 1.603535 rad, approximately 91.88° |
| Actual `base_link` displacement | **0.107339 m** |
| Maximum front-axle midpoint displacement | **0.000618 m** |
| Final base-position error predicted by a fixed front axle | **0.000604 m** |
| Estimated endpoint error at fault / unchanged limit | **0.096660 m / 0.050000 m** |

This is physical motion around the front axle, not merely estimator drift.
Perfect localization cannot make that body-center pivot satisfy the current
5 cm guard at the original corner.

Inspect roller command interfaces and actual URDF→SDF geometry. Compare a
corrected simulation drivetrain representation with an explicitly designed
kinematic/reference remedy; describe sensor transforms, footprint, route and
hardware-model implications. Hardware intent is not established by this
investigation. Do not assume the rear rollers should be driven, silently move
`base_link`, compensate corners, or relax endpoint tolerance. Prepare a
reviewable proposal and obtain the relevant model/reference decision first.

For an approved candidate, start with an isolated Spin and offline true body/
axle motion, heading, terminal acknowledgment and fresh stopped dwell. Check
estimated endpoint/heading with unchanged criteria before a full route. If
geometry changes, expand Xacro then check with `gz sdf -p` / `gz sdf -k`, and
validate affected drivetrain, sensor/TF, localization, footprint and prior
motor-response contracts. Preserve old and candidate profiles/results.

### 2. Stopped guard receives erroneous forward velocity

Original `component-d-20261222/sim-route-2`: first 2.4 m FollowPath succeeded,
then STOPPING timed out/faulted before Spin. Across its 2.991 s recorded window:

- 33 canonical samples; forward velocity −0.035210 to −0.001848 m/s.
- **32/33** exceed the 0.01 m/s magnitude limit. The single below-limit sample
  yields no consecutive advancing 0.2 s stopped dwell.
- Gateway linear/angular outputs were zero throughout; maximum native physical
  XY speed was **0.005000 m/s**.

The forward component alone proves a blocker, since the full linear norm cannot
be smaller. Earlier statements that missing axes prevented identifying any
offending component were too broad; do not repeat them. This was not evidence
that the gateway kept commanding motion.

Canonical twist comes from Point-LIO's enriched velocity state, not numerical
differentiation of corrected canonical positions. A separate full-vector trial
matched **723** enriched/canonical samples with **0 m/s** projection error.
Inspect the model-derived body projection and upstream publication in
`Rover/src/external/point_lio/src/laserMapping.cpp` (`rover_imu_odometry`), with
`Rover/launch/localization/calibration.py` as appropriate. The exact internal
estimator-bias cause is **unisolated**. Stock-actuator/100 Hz acceleration
aliasing is a hypothesis/background, not a proven cause of this recording.

Trace raw IMU acquisition/delivery, enriched/canonical state and wheel feedback;
use native truth only for offline comparison. Pose finite differences can be a
diagnostic, not an assumed accurate replacement signal. Do not zero estimator
velocity, feed truth, widen stopped thresholds, switch feedback sources or add
a filter merely to pass the gate. If the fix crosses upstream contracts, bring
measured alternatives to review before adopting one.

### 3. Simulation-clock callback ordering causes future rejection

`clock-1` recorded 50 source requests and 8800 clock callbacks. One source
published at its actual current simulation time **7.397 s**. On receipt, the
selector had applied only **7.396 s**, so strict age validation saw **−1 ms**
and revoked. The matching clock callback arrived **0.581250 ms of monotonic
time** later. Source publication, selector receipt and clock callbacks are all
retained in `clock-analysis-v2.json` and the raw trace.

This is a cross-topic/process delivery race, not fabricated source time or NTP
drift. The guard followed its strict rule. Test-only callback instrumentation
called original callbacks and buffered traces; it can perturb scheduling, but
the rejection also occurred without instrumentation. No policy fix was made.

Design and review a bounded clock-aware remedy before changing the strict
future contract. Preserve original stamps, acquisition/receipt age budgets,
generation/phase fencing, independent lease/gateway watchdogs and hardware
clock behavior. One 0.58 ms observation does not justify a broad future
allowance. Do not restamp, cache/replay nonzero commands or stack a new timeout.
Tests must distinguish ordering skew from genuine future timestamps, late/
pre-transition traffic, pause, rewind/epoch invalidation, clock stall and
expiration. Record fault→selector zero→gateway zero→physical stop separately.

### Intermittent lifecycle replies and gateway logging remain unresolved

Old `sim-braking-1`, `sim-braking-3`, `sim-route-3` failed before motion: Nav2
configured, then Fast RTPS reported `client will not receive response`.
Installed `rmw_fastrtps_cpp` / shared version is **8.4.4**, with no middleware
selection/XML override. The response path could not confirm the client reader
match; the exact discovery/load trigger is unisolated. This is not evidence of
rejected RPP parameters. Existing persistent clients and a 0.2 s wait did not
eliminate it. `route-cli-1` passed all 16 transition/readback commands; two
disarmed original-rclpy-client trials passed eight transitions each. These are
diagnostic observations, not reliability qualification or an adopted CLI fix.
After an ambiguous mutation response, inspect actual lifecycle state while
inhibited; do not blindly retry transitions or add sleeps without evidence.

The unchanged C&C `test_gateway_event_logs` originally expected three timeout
warnings and observed four. Three subsequent instrumented targeted executions
each passed with three; the original fourth event was not reproduced. Original
raw process stdout was not fully retained by that test. Keep the whole-suite
failure unresolved until explained. Retain full raw logs/publication times on
new attempts; do not change the expected count to four or disable the test.

## Evidence map and validation already completed

All paths below are local, ignored artifacts under `Rover/artifacts/navigation/`.
Use the latest explicitly named analysis version and retain earlier versions.

| Root / subpath | Evidence |
| --- | --- |
| `component-d-20261222/result-navigation-final-1.log` | 220 pytest cases; 229 including nine suite wrappers, no failures/errors/skips |
| Same root: `regression-c-1/`, `regression-d-1/` | C actual-server and D command/action/handover fixtures |
| Same root: `result-control-final-1.log`, `control-test-results-1/`, `control-LastTest-1.log` | Original C&C logging failure: 33/34 distinct cases pass; colcon 37 tests / two failure entries including wrapper |
| Same root: `commands-2/` | Saturation/clamping; revoke→selector zero 0.000918 s; gateway zero 0.997221 s; selector SIGKILL→gateway zero 0.746599 s from 0.15 m/s request; ideal downstream sink |
| Same root: `actions-3/`, `handovers-1/` | All nine actions with ideal feedback; Track/Spin manual cancellation, stopped verification, neutral/explicit arm |
| Same root: `sim-braking-5/` | Safety-fault physical stops: straight 0.515 s / 0.041841 m; Spin 0.640 s / 0.010067 m; mixed probe invalid because already stopped |
| Same root: `sim-route-2/`, `sim-route-3/` | Original stopped-feedback and lifecycle failures |
| `component-d-investigation-20261222T223724805813Z/original-stop-analysis-v2.json` | Necessary forward-velocity blocker versus native speed and zero gateway output |
| Same investigation root: `pivot-analysis.json`, `route-cli-1/` | Full enriched/IMU/canonical/native data, requests/states/stop checks, lifecycle readbacks, actual model/SDF and `model-body-audit.json` |
| Same investigation root: `clock-analysis-v2.json`, `clock-1/` | Source publication and selector/clock callback ordering; older analysis retained |
| Same investigation root: `startup-rpc-1/`, `startup-rpc-2/` | Original-client, disarmed lifecycle observations |
| Same investigation root: `gateway-1/`, `gateway-2/`, `gateway-3/` | Original logging assertions plus raw gateway output and publication timing |
| Same investigation root: manifests, `preservation-check.json`, `final-process-audit.txt` | Source preservation and cleanup |

The navigation test count includes 150 A/B, 22 C pure, one C actual-server
suite, 36 D pure, 10 D ROS protocol cases and one D integration suite. Integration
uses actual Nav2→selector→gateway with **ideal** downstream feedback. These
are not 229 physical runs. All five C++ limiter tests passed. Receipt-time
jitter is not the exact limiter slope measured by those C++ cases.

No full regression was rerun during investigation because runtime was unchanged;
diagnostic compilation and diff checks passed. The full physical route, mixed
braking, actual crash/watchdog/clock matrix and repeatability remain unvalidated.
Software checks do not clear these gates. Preserve accepted A–C scopes and the
separate upstream accepted limitations.

## Restart environment and reproducible commands

Use the existing ARM64 Jazzy container `thirsty_easley`, ID `7568f46f9e2f`.
Repository bind mount is `/workspaces/Payload26_27`; ROS workspace is `Rover/`.
Recorded Nav2 controller/behaviors version is 1.3.14, gz_ros2_control 1.2.20,
Python 3.12.3. The container was last verified stopped after cleanup with no
test ROS/Gazebo actors. Recheck current state before starting anything and
restore that starting state afterward. Do not rebuild/prune/delete Docker.
Docker access may require the environment's normal escalation mechanism.

Host preflight (also inspect untracked content and capture snapshots):

```bash
cd /home/adi-sath/Payload26_27
git status --short
git diff --stat
git ls-files --others --exclude-standard
docker ps -a --filter name=thirsty_easley
```

When runtime work is needed, start the stopped container and enter it:

```bash
docker start thirsty_easley
docker exec -it thirsty_easley bash
```

Inside the container, source explicitly. Build affected packages after changes;
extend the package set for an approved upstream fix rather than testing a stale
installed executable:

```bash
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select rover_navigation rover_control --executor sequential
source install/local_setup.bash
RUN_ROOT="$PWD/artifacts/navigation/d-remediation-$(date -u +%Y%m%dT%H%M%S%N)"
mkdir "$RUN_ROOT"
```

Run only checks needed for the current fix, serially, using **new leaf output
paths**. The following are a command reference, not an instruction to rerun the
entire matrix before making the first decision:

```bash
# Recompute retained failures without simulator motion.
python3 tests/navigation/analyze_authority_stop.py \
  artifacts/navigation/component-d-20261222/sim-route-2 --output "$RUN_ROOT/old-stop.json"
python3 tests/navigation/analyze_authority_diagnostics.py clock \
  artifacts/navigation/component-d-investigation-20261222T223724805813Z/clock-1 \
  --output "$RUN_ROOT/old-clock.json"
python3 tests/navigation/analyze_authority_diagnostics.py route \
  artifacts/navigation/component-d-investigation-20261222T223724805813Z/route-cli-1 \
  --output "$RUN_ROOT/old-pivot.json"

# Original-client startup only, no arming; or a diagnostic clock run.
python3 tests/navigation/investigate_authority_sim.py --startup-only --output "$RUN_ROOT/startup"
python3 tests/navigation/investigate_authority_sim.py --output "$RUN_ROOT/clock"

# Test-only CLI lifecycle comparison with full-vector physical route recording.
python3 tests/navigation/investigate_authority_sim.py --route --lifecycle-cli \
  --output "$RUN_ROOT/route-diagnostic"

# Unchanged logging assertions with raw output retained.
python3 tests/navigation/trace_gateway_event_logs.py --output "$RUN_ROOT/gateway-logs"

# Registered regression, after appropriate fixes/builds.
export NAVIGATION_C_OUTPUT="$RUN_ROOT/c-regression"
export NAVIGATION_D_OUTPUT="$RUN_ROOT/d-regression"
colcon test --base-paths src --packages-select rover_navigation rover_control \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_navigation --verbose
colcon test-result --test-result-base build/rover_control --verbose

# Standard controlled physical probes and route, when ready for their gates.
python3 tests/navigation/run_authority_sim.py --output "$RUN_ROOT/braking"
python3 tests/navigation/run_authority_sim.py --route --output "$RUN_ROOT/route"
python3 tests/navigation/score_authority_sim.py "$RUN_ROOT/route"
```

Do not run fixtures/simulations concurrently. C/D action fixtures share domain
218, protocol tests 220, physical runs 219 with unique Gazebo partitions, and
the logging test uses 173. Do not run live command sources during replay.
Native truth is recorded separately and analyzed only after runtime.

Tool caveats:

- Diagnostic runs write `diagnostic-summary.json`; ordinary runs write
  `summary.json`. Collection/normal process exit is not a gate pass: inspect
  FAULT/DIAGNOSTIC_FAILURE and state/ack/stop evidence. The ordinary route runner
  returns nonzero on its recorded failed route.
- `analyze_authority_diagnostics.py route` expects a reached Spin and FAULT,
  full recordings and model inputs. It is not a general success scorer or a
  startup-only analyzer. Do not pass diagnostic output to the ordinary scorer
  assuming the schemas are interchangeable.
- `trace_authority_selector.py` is a test-only launch prefix installed by the
  diagnostic rig, not a standalone node. Do not promote it into runtime.
- NumPy/SciPy and PyYAML plus the sourced navigation install are needed for
  offline analysis. Avoid stale overlays or changing RMW profiles to get a pass.
- Preserve failed recordings and original scores. New analysis outputs must
  have new names. Never overwrite or crop a failure into a later passing window.

## Gates, reporting and stopping point

For each bounded fix, retain source/config hashes, exact commands, environment,
full logs, event/stamp/receipt times and both estimated and offline physical
metrics. Demonstrate the triggering failure and the candidate behavior; test
invalid/stale/future traffic, terminal acknowledgment and transition fences as
affected. Do not claim action-token isolation for velocity messages that lack
tokens. For clock changes cover pause/rewind and independently expiring
authorization/source freshness; for model changes validate affected upstream
contracts, not only one successful Spin.

D still needs actual gateway braking and physical tracking qualification:
valid straight/Spin/mixed braking probes; relevant source/selector/gateway/
drivetrain failure and simulation-clock watchdog checks; the complete five-Track,
four-Spin route using canonical runtime feedback; and measured stopped/endpoint
criteria. The approved provisional physical objectives are P95 straight
cross-track ≤0.10 m and endpoint ≤0.10 m / 10°, separate from unchanged
estimated 0.05 m / 5° criteria. Repetition/endurance and integrated E/F/G work
remain their documented later gates; do not convert one D run into acceptance
of those components, hardware safety, Pi performance or sensed free space.

Resolve or explicitly retain the original whole-suite logging failure; targeted
passes alone do not establish a clean regression. A failed gate is a failed
gate even when collection succeeded. Never mark D accepted just because the
three confirmed mechanisms have proposed remedies.

The review brief must state: what changed and why; exact affected contracts;
commands/artifact paths; measured before/after behavior; tests passed/failed;
remaining unknowns and scope limitations; current gate status; and the next
specific decision. Clean up only actors you started, audit for surviving
processes, and restore initial container state. **Then stop for lead review.**

## Fresh-chat starter

> Read `docs/rover_docs/navigation_component_d_fix_handoff.md` and its linked
> investigation, D report, approved MVP handoff and A/B/C reports. Continue
> navigation Component D remediation only. Inspect and preserve all existing
> uncommitted work and failed artifacts. Start with the confirmed front-axle /
> `base_link` pivot mismatch; explain the bounded fix scope before editing and
> present concrete model/reference alternatives for review before making an
> unresolved architecture or safety-contract change. Preserve approved limits,
> defaults and truth-offline policy. Implement and validate only the authorized
> part, report evidence and limitations, then stop for my review. Do not start
> E/F/G or treat previous software passes as physical acceptance.
