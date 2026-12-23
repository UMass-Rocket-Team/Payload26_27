# Navigation Component D implementation and gate brief

December 22, 2026. **PARTIAL — command-authority implementation validated;
controlled physical route gate FAIL. Stop for lead review.** This is not D
acceptance, physical tracking qualification, or permission to start E/F/G.
The [approved handoff](navigation_mvp_handoff.md) remains the authority.

Follow-up: [D failure investigation](navigation_component_d_investigation.md)
identifies the original forward-velocity blocker, confirms the clock callback
race, and measures a 10.7 cm physical body translation during the current
model's pivot. It corrects the earlier overly broad statement that the retained
data could not identify a stopped-guard component. This gate report and its
original failed runs remain preserved; D is still not accepted.

## Baseline and scope

Started on branch `navigation`, HEAD
`b78751de36eb99aa70eae23a8438a083112f3d2e`, with a clean worktree. The initial
tracked diff, untracked-file list and porcelain status were empty; there were
no existing uncommitted changes to overwrite. No applicable `AGENTS.md` was
found at repository/ancestor levels or beneath the workspace. Read the A/B/C
reports and implementation before editing, and explained D's scope first.
A–C remain passed at their documented scopes, as the lead confirmed.

D adds explicit runtime ownership before the existing C++ gateway. It does
not change the gateway, motor/controller limits, downstream watchdog,
standalone C&C, Point-LIO/body odometry, sensors, model, perception or approved
tolerances. The approved opt-in motor-response experiment remains off; stock
100 Hz sensors and stock actuator behavior were used here. The earlier
accepted motor-response component's 0.70016 m localization/truth disagreement
versus its failed 0.50 m scorer remains a separate limitation.

No obstacle avoidance, authoritative perception-map bridge, unknown traversal,
detour planner, mission manager, full F health evaluator/recovery or new TF owner
was added. D's physical runner uses C's synthetic known-free map, not the
marking-only perception costmap. It drives only the controlled corridor; no
physical or sensed free-space qualification follows.

## What changed

Paths below are relative to the repository root.

| File | Purpose |
| --- | --- |
| `Rover/src/rover_navigation/python/authority.py` | ROS-independent source, generation, freshness, action acknowledgment and stopped-dwell guards |
| `Rover/src/rover_navigation/python/authority_ros.py` | Sole integrated `/rover/cmd_vel` publisher, exact odom/TF matching, internal control client/service and transition status |
| `Rover/src/rover_navigation/python/authority_tracking_ros.py` | Trusted harness bridge to existing FollowPath/Spin clients; cancellation/inhibition and actual terminal-result acknowledgment |
| `Rover/launch/navigation/authority.launch.py` | Opt-in disarmed selector/gateway boundary; optional existing keyboard/script source with separate input remapping |
| `Rover/src/rover_navigation/CMakeLists.txt` | Install selector/launch; register D tests; serialize C/D domain-218 fixtures with a CTest resource lock |
| `Rover/src/rover_navigation/package.xml` | Declare existing runtime interfaces/launch/control dependencies and offline SciPy test dependency |
| `Rover/src/rover_navigation/README.md` | Internal protocol, authority semantics, reproducible commands and limits |
| `Rover/tests/navigation/test_authority.py` | 36 deterministic cases |
| `Rover/tests/navigation/test_authority_ros.py` | 10 actual Jazzy node/service cases, including rejection without partial mutation |
| `Rover/tests/navigation/test_authority_integration.py` | Registered serial real-selector/gateway/action/manual-handover gate |
| `Rover/tests/navigation/authority_fixture.py` | Actual selector, gateway and Nav2 processes with an explicitly ideal downstream sink |
| `Rover/tests/navigation/run_authority_fixture.py` | Reproducible manual command/action fixture entry point |
| `Rover/tests/navigation/authority_sim.launch.py` | Test-only canonical localization/simulation/authority composition, without standalone C&C source |
| `Rover/tests/navigation/run_authority_sim.py` | Controlled headless physical characterization, canonical runtime evidence, separate native truth recording and failure retention |
| `Rover/tests/navigation/score_authority_sim.py` | Offline model/body audit, command/stop metrics, estimated-versus-truth and route scoring |
| `docs/rover_docs/navigation_component_d_report.md` | This decision/evidence/limitation record |

All dependencies were already installed; no apt installation, Docker image
change or dependency download was needed. Runtime additions are declarations
for `ament_index_python`, `rcl_interfaces`, `std_msgs`, `tf2_msgs`,
`rover_control`, and `launch_ros`. Offline scoring uses installed NumPy/SciPy.

## Authority and handover behavior

The integrated chain is manual/scripted/Track/Spin on distinct inputs ->
selector -> `/rover/cmd_vel` -> existing gateway ->
`/diff_drive_controller/cmd_vel`. Graph checks verify exactly one publisher at
each command boundary. Standalone C&C is unchanged and must not be launched
alongside this integrated boundary in the same domain.

The selector forwards each accepted `TwistStamped` once, with its original
stamp, supported axes and `base_link` frame. It never refreshes a stale stamp,
replays a cached nonzero command, computes wheel commands or adds a smoother.
Zeros generated on revoke are deliberate new stop targets. Gateway output
remains limited to ±0.30 m/s, ±0.75 rad/s and ±0.30 m/s², ±0.75 rad/s²;
steady output is configured at 20 Hz, source timeout 250 ms and independent
controller watchdog 500 ms of simulation time. These settings come from
existing shared configuration; they were not changed.

Launch defaults disarmed. Source selection and arming are separate explicit
operations. Selection clears authority/cache and advances a control generation.
Arm requires fresh advancing stopped evidence after the transition, with A's
unchanged 0.01 m/s / 0.03 rad/s norm thresholds and 0.2 s acquisition-and-receipt
dwell. Manual mode additionally requires a post-transition neutral input and
then deliberate arm. Incoming traffic or idle zero heartbeats do not select,
arm or resume a source. Fault recovery never automatically resumes navigation.

Track/Spin require an internally bound action token. A mode change or authority
loss inhibits motion immediately when processed and the bridge cancels/faults
the active tracker. It acknowledges terminal state only after an actual action
result or rejection. Pending/unacknowledged actions inhibit every new source;
new stopped dwell is required before the next arm. Tokens fence the trusted
internal control protocol and callbacks, **not** velocity messages.
`TwistStamped` has no action ID: receipt/stamp fences cannot identify a rogue
post-fence, newly stamped old-action command on a reused topic. Correct terminal
behavior of the trusted servers remains part of this integration contract.

The internal `/navigation/authority` service uses the existing
`SetParametersAtomically` message as a typed key/value request envelope, without
changing ROS parameters or defining a permanent mission API. Requests validate
their entire field set before mutation, stamp and expected generation.
Operations/status/examples are documented in the package README. This ROS
protocol is trusted, not authenticated against arbitrary hostile publishers.

D's harness refreshes authorization at a configured 20 Hz; the selector has
its own expiring receipt-time heartbeat guard using the shared 250 ms budget.
Command acquisition age and receipt age do not stack another timeout. The
steady 20 Hz monitor also checks clock progress and feedback age; every
command/control receipt checks guards again. Actual scheduling is measured,
not a hard real-time guarantee. Selector death leaves the independent gateway
watchdog; gateway death still depends on the existing drivetrain watchdog.
F must add the full health evaluator, reference-reset notifications, progress
and recovery policy. Status/readiness is not authority or a lease refresh.

## Requirement-to-evidence mapping

| Requirement | Evidence and result |
| --- | --- |
| Startup zero, explicit runtime source/phase, no implicit takeover | Pure tests and actual `command_validation`: PASS |
| One publisher at each integrated command boundary | Recorded ROS graph ownership in synthetic and actual simulation bringup: PASS for inspected runs |
| Selected source only; conflicting/inactive traffic cannot take control | Four-source pure matrix and real conflicting manual traffic: PASS |
| Correct stamped interface; malformed, unsupported, nonfinite and future input | Pure matrix, actual ROS envelope tests and actual selector/gateway messages: PASS for tested rejection behavior; strict future policy causes a physical availability limitation below |
| Source/heartbeat loss; no stale nonzero replay or timeout stacking | Deterministic clock/acquisition/receipt cases and actual process fixture: PASS |
| Action terminal fencing and stopped dwell | Full nine-action sequence with real Nav2/selector/gateway and ideal feedback: PASS; physical stopped gate FAIL |
| Manual takeover during Track and Spin | Actual action cancellation acknowledgment, stopped feedback, neutral + explicit arm, manual reverse request and no route resume: PASS in ideal sink fixture |
| Selector crash | Actual SIGKILL; existing gateway timed out and ramped to zero: PASS in command-output fixture; physical crash stopping not qualified |
| Clock pause/rewind | Deterministic authority tests: PASS; real Gazebo pause/reset injection not completed |
| Actual braking | Moving straight/Spin authority-fault stops measured offline; mixed probe invalid; characterization only, not complete D stopping matrix |
| Actual path tracking/pivot sequence | Controlled route attempted; first FollowPath succeeded, subsequent stopped guard faulted; full route FAIL |
| Every chain crash / physical watchdog | Gateway crash, controller crash/deactivation and physical 500 ms watchdog matrix remain unvalidated |

## Measured command and synthetic-action results

Early real command run `commands-2/` passed all intended command scenarios.
From saturated mixed requests (0.60 m/s, 1.50 rad/s), the actual gateway clamped
at 0.30 m/s / 0.75 rad/s. Explicit revoke to observed selector zero was
**0.000918 s**; gateway commanded zero followed after **0.997221 s**. This is
a ramp, not instantaneous braking. Selector SIGKILL to gateway commanded zero
was **0.746599 s** from a 0.15 m/s request. Source-loss and lease-loss zero
observations were **0.199608 s** and **0.218263 s** after the test stopped the
stream/heartbeat loop; those loop events occurred after the last actual input,
so they are not exact acquisition-to-expiry bounds.

Raw adjacent subscriber-receipt slopes reached **0.36908 m/s²** and
**0.92271 rad/s²**. Receipt jitter is not the gateway's internal steady tick.
The one-20-Hz-sample receipt envelope excess was **0.002896 m/s** /
**0.007239 rad/s**, within the corresponding one-sample bounds. Exact internal
limiter ramp/reversal/signed-saturation behavior is covered by the unchanged
five passing C++ limiter tests. No subscriber timing number is substituted for
an instrumented internal ramp guarantee.

`actions-3/` completed the approved 3 × 2.4 m / 0.8 m synthetic-feedback route,
with all **5 FollowPath + 4 Spin** actions through the actual selector and
gateway. Final ideal-sink pose was **(2.394137124, 1.599999998) m**, yaw
**−2.97e−8 rad**, about **0.005863 m** from the final reference. This is
synthetic feedback and never physical tracking evidence.

`handovers-1/` passed actual Track and Spin manual takeovers. Each received
terminal acknowledgment and fresh stopped feedback before manual arm; no
autonomous action resumed. Full takeover-and-manual-validation windows were
**1.3928 s** and **1.3343 s**, including cancellation, ramp, dwell, neutral,
explicit arm and the test's manual streaming interval.

## Physical results and failed gate

Physical trials use isolated domain **219**, unique Gazebo partitions, seed
**42**, the existing rich landmark fixture outside the route corridor, stock
sensors/actuator behavior and Ogre2 headless software rendering. C/D ideal
fixtures use domain **218** serially; protocol tests use **220**. Development
environment is the existing ARM64 Jazzy container `thirsty_easley`
(`7568f46f9e2f`), Nav2 ControllerServer/Behaviors **1.3.14**,
`gz_ros2_control` **1.2.20**, Python **3.12.3**. Native scene model poses are
recorded independently and read only offline. No truth is published into
runtime ROS localization, TF, control or navigation. Offline scoring audits
that `base_link` is the identity canonical link of the expanded model.

`sim-braking-5/` confirms a real availability problem under the unchanged
strict timestamp rule: scripted requests sometimes arrived with acquisition
stamp **1,000,000 ns ahead** of the selector's local ROS clock. The selector
rejected them and revoked as required. No future allowance, clock fabrication,
re-stamping or upstream retune was introduced. Continuous valid operation of
this distributed simulation-clock path is therefore not qualified.

At the recorded authority fault, offline scene differentiation found:

| Probe | Motion immediately before fault | True stopped threshold/dwell onset | True displacement until stop | Interpretation |
| --- | --- | --- | --- | --- |
| Straight | 0.1500 m/s | 0.515 s | 0.041841 m | Measured safety-fault stop |
| Spin | 0.42248 rad/s, 0.03162 m/s model translation | 0.640 s | 0.010067 m | Measured safety-fault stop; skid/pivot translation exists |
| Mixed | Already stationary | 0.010 s | 0 m | INVALID_PROBE; not a stopping pass |

Stop onset above requires a following 0.2 s below the unchanged physical
speed/yaw thresholds. Scene sampling and receipt alignment limit timing
precision. These fault-triggered stops are not successful scheduled explicit
revoke probes, repeatability evidence or the full D crash/stop matrix.
`sim-braking-4/` also stopped before its scheduled revoke; its near-zero
scheduled-event timings must not be counted as braking passes.

`sim-route-2/` progressed through the first 2.4 m FollowPath, which returned
**SUCCEEDED / error 0**. The tracker then remained STOPPING and faulted at the
unchanged **3 s** deadline with **“stop or cancellation acknowledgment deadline
exceeded”** and `stop_verified=false`. The terminal action acknowledgment was
already recorded; the stopped dwell was the unmet subsequent guard. No Spin,
connector or later lane was started, and no false COMPLETE was reported.
Full-route estimated endpoint/pivot and physical endpoint objectives therefore
remain unvalidated. Offline scores cover the executed interval separately;
a passing partial interval cannot make this whole run pass.

For this **executed first lane only**, offline truth cross-track P95 was
**0.002963 m**, maximum **0.003174 m** (1032 samples). The 0.10 m provisional
straight-section objective was met for that interval, while the route still
failed. Initial-alignment localization/truth XY disagreement over supported
samples had P95 **0.011456 m**, maximum **0.016432 m** (352 matched estimates).
Native maximum sample gap was **19 ms**. No final route endpoint or physical
pivot accuracy can be scored from this incomplete run.

The diagnostic `sim-route-3/` collected full six-component stationary feedback
but again lost the ControllerServer configure reply before route execution.
It is another retained startup failure, not a repeatability pass. The exact
full-twist samples responsible for the earlier post-Track dwell failure were
not retained in `sim-route-2` (that recorder retained forward speed/yaw rate).
The final runner now records all six components and per-sample stopped checks
for a future authorized investigation. The offending component/noise mechanism
is therefore **not established**; do not infer a fix from the failure label.

## Experiments, failures and reproducibility

Ignored local evidence root:
`Rover/artifacts/navigation/component-d-20261222/`.
Every run has a fresh subdirectory; failures were retained. A clean clone
contains the tests/report, not these ignored recordings. Source/configuration
snapshots and hashes, initial/final repository state, exact process commands,
effective C profiles, requests, original stamps, status transitions, downstream
outputs, canonical poses, native poses, action results and cleanup records
are retained where applicable.

Decision/experiment log:

1. `authority-1`: 32 pass / 3 fail. Two fixture assumptions attempted re-arm
   without acknowledging the old action and refreshed a heartbeat after an
   expected expiry. Queued old-phase traffic also needed to be discarded before
   active-phase age validation. Fixed those issues; no tolerance was relaxed.
2. `authority-2`: 34 pass. `authority-3`: 45 pass / 1 fail because its newly
   added acquisition-age test itself submitted an out-of-order stamp after
   newer data; corrected the fixture to test first-command acquisition expiry.
   `authority-4`: all 46 pure + ROS cases passed.
3. `commands-1`: intended command scenarios ran, but its assertion treated
   jittered subscriber receipts as exact gateway tick intervals and failed.
   Retained raw slopes and corrected the measurement to an explicit sampled
   envelope plus unchanged exact C++ limiter tests. `commands-2` passed.
4. `actions-1`: D adapter reused clocks captured before waiting for a handover;
   A correctly rejected the apparent rewind. Fixed D's adapter to use current
   clocks. `actions-2`: asserted graph ownership before discovery completed.
   Added bounded discovery waiting. `actions-3` completed all nine actions.
5. `sim-braking-1` and `sim-braking-3`: ControllerServer configured but failed
   to deliver its lifecycle reply; no probe motion. A short endpoint discovery
   wait alone did not remove this intermittence. The final harness retains
   lifecycle clients and uses bounded waits; startup reliability is not claimed.
6. `sim-braking-2`: explicit arm correctly refused before enough new stopped
   acquisition samples accumulated. Replaced fixed wall waits with measured
   selector readiness. `sim-route-1` likewise exposed a fixed initial C dwell
   wait; changed the harness to wait for advancing measured dwell.
7. `sim-braking-4`: movement occurred but strict future-stamp rejection stopped
   it before scheduled events. `sim-braking-5` instruments exact rejection
   timing and scores actual fault stops; does not relabel the mixed invalid probe.
8. `sim-route-2`: first Track succeeded, stopped guard failed, route FAULT.
   No threshold, localization, actuator or architecture change followed.
9. `handovers-1`: both actual action/manual handovers passed with ideal feedback.
10. `test-final-1` / `regression-c-1` / `regression-d-1`: final registered
    navigation run passed **220 pytest cases**, **229 tests including nine
    suite wrappers**, zero errors/failures/skips. The count includes 150 A/B,
    22 C pure, one C real-server suite, 36 D pure, 10 D ROS protocol and one D
    integration suite. It is not 229 simulated drives. D's integration suite
    includes commands, the full route and Track/Spin manual handovers. The
    navigation package took about **3 min 55 s**; both selected packages took
    **4 min 37 s**. `result-navigation-final-1.log` is the scoped result.
11. The unchanged `rover_control` regression had **one failed pytest case out
    of 29**, while all **five C++ limiter cases** passed: **33/34 cases pass**.
    `test_gateway_event_logs` expected three `No valid commands received`
    messages and observed four. Colcon counts its failed wrapper as well:
    **37 tests, 2 failures**, not two distinct behavioral-case failures.
    `result-control-final-1.log`, `control-test-results-1/` and
    `control-LastTest-1.log` retain the failure. Its cause was not resolved;
    no gateway/test assertion was changed or failure waived.
12. `sim-route-3` repeated the lifecycle reply failure before route start.
    Its scoring and full pre-start vectors remain available. The corrected
    `sim-route-2/offline-score-v2.json` excludes normal terminal acknowledgment
    from the scorer's fault list; the original scorer output is preserved.

Final source changes after the registered regression are documentation,
the offline scorer's normal-terminal classification, and manual physical
recorder telemetry/nonzero exit on a recorded failed route.
Authority/controller logic remains the tested version. The metadata-only
final package rebuild passed; Python compilation and `git diff --check` passed.
The final process audit found no remaining test/ROS/Gazebo processes, and the
container was restored to its initial stopped state after validation.

From the existing Jazzy container, `Rover/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select rover_navigation rover_control --executor sequential
source install/local_setup.bash
export NAVIGATION_C_OUTPUT="$PWD/artifacts/navigation/NEW-C-OUTPUT"
export NAVIGATION_D_OUTPUT="$PWD/artifacts/navigation/NEW-D-OUTPUT"
colcon test --base-paths src --packages-select rover_navigation rover_control \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_navigation --verbose
colcon test-result --test-result-base build/rover_control --verbose
python3 tests/navigation/run_authority_fixture.py --output artifacts/navigation/NEW-D-COMMANDS
python3 tests/navigation/run_authority_fixture.py --actions --output artifacts/navigation/NEW-D-ACTIONS
python3 tests/navigation/run_authority_sim.py --output artifacts/navigation/NEW-D-BRAKING
python3 tests/navigation/run_authority_sim.py --route --output artifacts/navigation/NEW-D-ROUTE
python3 tests/navigation/score_authority_sim.py artifacts/navigation/NEW-D-ROUTE
```

Do not run concurrent fixtures in the same domain or concurrent physical trials.
The simulator runner handles its unique partition and headless environment.
Use new output paths; do not delete failed evidence to retry.

## Remaining limitations and review decision

The selector/gateway and ideal-feedback action implementation is distinct from
the failed physical gate. Strict future-stamp rejection reduces availability
under observed simulation-clock delivery skew; canonical stopped-feedback
qualification also blocks route progression. Diagnose these with preserved
evidence before proposing a contract, threshold or upstream change. No such
change is approved or made here.

Physical mixed stopping, fault/clock/crash watchdog matrix, full Track/Spin
physical route, true final endpoint, independent repeatability, feedback noise
qualification, target-board performance, physical hardware safety and positive
free-space evidence remain outstanding. F's full supervision and the separate
future mission manager remain out of scope. The existing C&C regression result
must also remain visible rather than being hidden by D's scoped passes.

**Next proposed work is review of D's failed physical/stop evidence and the
unchanged C&C regression, before authorizing remediation. E has not started.**

API reference checked alongside installed Jazzy types and actual messages:
[Nav2 1.3.14 ControllerServer source](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_controller/src/controller_server.cpp).
