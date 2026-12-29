# Navigation D: fresh-agent handoff for clock delivery remediation

[Start here in a fresh session](navigation_component_d_fresh_agent_handoff.md) for the current decision, workspace and read-only checks.

**December 28, 2026.** The [approved goal-entry experiment](navigation_component_d_feedback_report.md#goal-entry-experiment)
loaded in Nav2. Five batches stopped at stationary qualification.
No new lane or turn ran. See the [current handoff](navigation_component_d_fresh_agent_handoff.md)
for the pending CPU placement decision.

## Earlier checkpoint — feedback in time, Nav2 progress fault

December 28, 2026. **Paused for review before a new approach policy.
Component D remains partial.** See the [measurements and trial history](navigation_component_d_feedback_report.md)
and [reproduction commands](navigation_component_d_prototype_report.md#reproduction).
The latest root is `Rover/artifacts/navigation/d-prototype-20261228T205933Z`.
Use its sibling `-lane1` for the full drive. Preserve all earlier evidence.

The disarmed comparison separated Gazebo steps, estimator DDS writes,
body odometry and callback timing. It found both upstream delays and
a recorder pause. Earlier first lanes on two setups passed but neither
confirmation passed. The latest opt-in configuration isolates clock
and control on CPU 2, puts R/v4 on CPU 3 and defers full recorder garbage
collection. It retains the four loopback profiles, 0.65× world, 1 ms
steps, 18 cm approach, two-tick wait below 2 ms and the approved
post-success settling limit. Production defaults remain unchanged.

All 216 navigation and 53 estimator tests passed. Three fresh disarmed
windows passed both scores. Preflight verified 175 identities and
live transports before motion. All 25,234 lane IMUs matched. No early
command arrived. The full validation window peaked at 243.05 ms from
the previous receipt to the next usable pose. No persistent cure is
established. Nav2 aborted with error 105. The rover stopped 42.18 mm
from the goal. All 46 in-tolerance pre-result estimated planar speeds
exceeded 10 mm/s. Three late estimates also exceeded that threshold.
The six-second fault observation and physical rest were recorded.
**Original FAIL, qualified FAIL, prototype FAIL.** No accepted dwell,
confirmation on this setup, turns or full route.

The [pending decision](navigation_component_d_feedback_report.md#decision-for-review)
is whether to command zero upon entering position and heading tolerance
while keeping Nav2's existing stopped check active. This is a new
prototype command policy. No permission to weaken a limit is needed
or requested. After review require new qualification, two complete
same-configuration lane passes, individual left and right tests, then
a separate obstacle-free route. Keep all failed runs.

## Earlier checkpoint — first lane passed, confirmation fault after stop

December 28, 2026. **Paused for review before further driving. Component D
partial.** Read the [final results, recordings and reproduction commands](navigation_component_d_prototype_report.md).
The latest user direction prioritized a working Gazebo demonstration and
allowed poor accuracy. Production defaults and all freshness and authority
limits remain unchanged. The original strict full scores still apply.

Use `Rover/artifacts/navigation/d-prototype-20261228T161058Z` as the
evidence root. Its `-lane1` and `-lane2` siblings used the same qualified
R/v4, four profiles, 0.65× test-world pacing and isolated overlay. The
named lifecycle GetState probes succeeded. The selector now takes one
available clock update before taking a track message. Both preflights
verified 172 identities, three complete disarmed passes and all four
live transports. All 199 navigation and 53 estimator tests passed.

Both 2.4 m translations finished and the rover was physically stationary
throughout both acknowledged dwells. Errors at stop were 14 and 25 mm.
One 1 ms lead per run was held and released unchanged after 0.470 and
0.889 ms respectively. The first run passed both original scorers and
the prototype. The confirmation failed all three. Four seconds after
the verified stop a 438.669 ms odometry receipt gap exceeded the 300 ms
budget. The extra fault revoke failed timing while already disarmed.
The summary's COMPLETE snapshot precedes this FAULT. Do not infer a
full confirmation pass from successful motion. Review `-lane2/stop-review.json`,
`first-lane/states.json`, `controls.json` and `scheduling.csv`.

The first lane and its one confirmation are exhausted. The remaining
problem is feedback delivery during the post-stop observation. The next
proposed check is a disarmed comparison of native step timing, estimator
publication and harness receipt on this exact setup. No further driving,
turns, route expansion or default adoption at this checkpoint.

## Earlier checkpoint — prototype stopped on a seven-tick lead

December 28, 2026. **Paused for review. Goal incomplete. Component D partial.**
Read the [prototype report and reproduction commands](navigation_component_d_prototype_report.md).
The user approved a one-or-two-tick wait with the original strict deadline
below 2 ms and a 15 mm/s estimated limit only during acknowledged
post-success settling on the single lane. Both are implemented, default
off. These approvals supersede the older pending two-tick decision.
Further LiDAR root-cause work is deferred.

The J-based R/v4 overlay passed the three fresh disarmed windows, 168
preflight identities and live transport checks. The original 2.4 m lane
stopped at 0.938 m. One command led local time by 7 ms. It was rejected
without waiting. Local confirmation arrived 4.277 ms after receipt.
Both original scorers and the separate prototype score failed. Cancellation
was acknowledged. Physical and estimated late stops passed. There was
no successful FollowPath dwell and no confirmation drive. All recordings
are preserved. The logs and original stopped container state were restored.

Review the proposed disarmed clock-dispatch investigation before further
changes. No wider timing policy, repeated lane, turns, full route or default
adoption is authorized. Keep prior evidence below as history.

## Previous checkpoint — two-tick selector rejection reproduced

December 28 offline follow-up. The [full filter trace](navigation_component_d_filter_trace.md)
reproduced Y's one high late speed and M's zero high late speeds under
three reconstructions of missing gyro samples. Scan corrections changed
the estimated tilt and pitch gyro bias during travel on level ground.
At 29.091 s in Y, IMU propagation alone had crossed the 10 mm/s limit
before the next scan correction. See the report for the contributions
by point range and the three missing pre-validation Y cloud files.
No live estimator, selector, guard or score changed. The selector
decision below still blocks further motion.

The [stop and restart replay](navigation_component_d_rest_velocity.md)
tested a weighted velocity correction at confirmed stops. With an added
accelerometer offset, late readings above 10 mm/s fell from 224 of 274 to
zero in a simplified model. Removing one confirmation per lane brought
back one late failure on Y. Starting each correction from the real filter's
incoming velocity still left 50 of 147 updates above the limit. The
full tilt and restart test was synthetic because the gyro observer had
gaps. No runtime repair or new qualification is claimed.

The earlier [measured gravity baseline replay](navigation_component_d_gravity_baseline.md)
reproduced the next speed-limit crossing after Y's first post-travel
rest update to within 0.008 mm/s using the logged residual acceleration.
Updating the baseline alone left accumulated speed error after a
simulated pitch change. No runtime change or driving occurred. The
selector policy decision below remains open.

The initial [offline rest experiment](navigation_component_d_rest_evidence.md)
found that 52 of 141 confirmed stationary lane updates still had estimated
speed above 10 mm/s. Acceleration magnitude added no separation to the
existing rest decisions. Heading-only integration helped on level ground
and failed the incline and bias sensitivity checks. All original scores
and review gates stand.

December 26, 2026, Eastern time. **Paused for a policy decision. Goal
incomplete. Component D PARTIAL.** See the
[repair report](navigation_component_d_lane_repair_report.md) for the seven
declared launches, qualification sets, original scores and reproduction
commands. No more driving, turns, route validation, default changes or E/F/G.

**R** is `Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z/`.
**M** and **Y** are its sibling directories ending in `-map-ci` and
`-dispatch`. Both use R/v5, optional patches 0009–0013, all four original
profiles, domain 219 and seed 42. M uses S/v2. Y uses a separately
qualified read-only selector overlay at R/dispatch-overlay/install.
Y/`stationary-control-score.json`, `stationary-aided-1-score.json` and
`stationary-aided-2-score.json` passed. The Y preflight and its offline
recheck matched 163 identities. The four live transport checks passed.

M and Y stopped on two-tick future commands. **Both full scorers failed
both lanes.** In Y a 1 ms lead was held and released unchanged after
1.052004 ms. A later 2 ms lead was rejected immediately. Zero publication
began 53.292 µs after receipt. The selector applied the needed stamp
788.961 µs after receipt. Cancellation was acknowledged. The endpoint
was 342.314 mm short of the target in Euclidean distance. One of 44 late
estimated speeds was 10.845 mm/s. All 4,000 late physical samples were
stopped. No proof of near-goal convergence exists for R/v5.

**Decision requested.** Review an isolated, default-off experiment allowing
exactly one or two 1 ms ticks of lead into the existing pending slot.
Keep the strict elapsed deadline below 2 ms, full release-time checks,
original receipt and command, and all revocation paths. This changes
eligibility and has **not** been implemented. Clock catch-up alone cannot
prove timely release. Test offline and with an isolated sink first. Any
implementation change requires fresh qualification before a new lane.
Retain the independent late-stop failure for investigation. Do not repeat
M or Y unchanged. The original logs and stopped container were restored.

## Earlier checkpoint — isolated lateral scan velocity candidate

December 26, 2026, Eastern time. The initial investigation followed
the [lane repair brief](navigation_component_d_lane_repair_handoff.md).
The user authorized continuous repair through the original first lane
only, with fresh qualification before motion and no unchanged retries.

**R** is `Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z/`.
The installed goal checker rejected all 347 reconstructed L tracking
samples. Independent raw scan replay measured less than 0.000001 m/s
absolute lateral motion at the five qualified forward updates. R/v2
adds signed scan velocity only during qualified straight travel and
confirms executor exit during teardown. See R/`baseline/`,
`changes.json`, `pinned.json` and `stationary-protocol.json`.
R/control and aided-1 passed both numerical scorers, but aided-1 lost
the teardown revoke after a 255 ms callback gap. The status audit failed
and the batch stopped. Neither recording qualifies the new procedure.
The disarmed runner now confirms end status and performs the synchronous
snapshot after the revoke exchange. It fails on teardown errors.

**Q** is `Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-qualified/`.
This fresh qualification uses R/v2, the same S/v2 selector, all four
profiles and a revised audit. See Q/`procedure-changes.json` for the two
runner identity changes. No turn, full route, default adoption or
Components E/F/G.

Q/control passed the original numerical score but lacked a complete
process audit. The corrected audit passed a fresh set in F. Its only
lane launch failed before motion on a controller configure reply timeout.
Both scorers failed. U adds a read-only precondition and requires fresh
qualification. See the [lane repair report](navigation_component_d_lane_repair_report.md)
for artifact paths and failed recordings.

U passed stationary qualification and failed before motion on GetState
response loss. V switched the precondition to an independent lifecycle
query, requalified and reached the goal. Both lane scorers failed when
the tracker exceeded its three-second stop guard. Physical endpoint
error was 3.397 mm. All late estimated speeds exceeded 10 mm/s.
K adds optional patch 0011 to R/v3 to test measured specific-force
balance during independently confirmed rest. Its aid-off control and
both aided windows passed both scorers. Preflight checked 160 files.
The [repair report](navigation_component_d_lane_repair_report.md)
links each artifact root and records the remaining uncertainties.

## Earlier checkpoint — S/v2 released one early command, first lane failed

December 26, 2026, Eastern time. **Paused for review. The single new attempt
is exhausted. No retry or further driving.** Component D remains PARTIAL.
The overall goal is incomplete. Read the
[S/v2 first-lane report](navigation_component_d_selector_lane_report.md)
and [goal brief](navigation_component_d_delivery_goal.md).

**L** is `Rover/artifacts/navigation/d-selector-first-lane-20261226T165144049214056Z/`.
**S** is `Rover/artifacts/navigation/d-selector-timing-20261226T014441699576759Z/`.

- All 63 S identities and three saved estimator copies matched. All
  three stationary reports reproduced. All four live transport checks
  passed before motion on the exact S/v2 overlay with the selector opt-in.
- The selector held **one** track command stamped 11.494 s at 11.493 s.
  Local clock confirmation took 216,250 ns from receipt. Release was
  decided at 683,998 ns and observed after publish at 730,248 ns. The
  selected stamp and payload matched once. No early command was rejected.
- The only FollowPath passed near the goal and then curved away. All 41
  recorded pose samples within tolerance had estimated planar speed above
  0.01 m/s. The lateral estimate disagreed with offline simulator motion.
  The goal-checker inputs and filter cause remain unresolved.
- **Both full-window scores FAIL.** The unchanged 37 s deadline expired.
  Cancellation was acknowledged and the tracker verified stopped in FAULT.
  Endpoint error was 1.488048 m. All 36,930 IMUs matched and both late-stop
  checks passed. No Spin, additional segment, re-arm or retry occurred.
- Preserve L/`first-lane/`, `authority-review.json`, `preflight.json`,
  `first-lane-transport-validation.json`, `original-score.json`,
  `qualified-score.json`, `closeout.json` and `final-changes.json`.
  Candidate logs restored and container stopped.

### Next decision

Review the proposed offline lateral-velocity investigation in the report.
No implementation or numerical changes, further driving, turns, full route,
defaults or Components E/F/G. Relevant changes require fresh stationary
qualification and driving requires separate approval.

## Earlier checkpoint — selector experiment passed stationary qualification

December 26, 2026, Eastern time. **Paused before driving. Goal incomplete.
Component D remains PARTIAL.** Read the
[selector timing report](navigation_component_d_selector_timing_report.md)
and [goal brief](navigation_component_d_delivery_goal.md). The prior first
lane failed and its approval is spent. No new lane attempt ran.

**S** is `Rover/artifacts/navigation/d-selector-timing-20261226T014441699576759Z/`.

- Immediate rejection remains the default. The opt-in allows one eligible
  armed track command exactly 1 ms ahead to wait for local clock confirmation
  for strictly less than 2 ms. A synthetic ROS sink saw one unchanged release
  at a decision age of 718,817 ns. When no update arrived, zero publication
  returned after 2,323,781 ns. A deadline cannot guarantee physical stop time.
- The 98 authority and 20 qualification tests and synthetic command checks
  passed. All three disarmed controller observations completed. None of
  93 moving commands arrived early or had a zero stamp. Real armed release,
  the original lane catch-up delay, the prior startup abort, lifecycle risk
  and disarmed gateway timestamp rejections remain open.
- Fresh control and both aided runs passed both scorers. All 26,366 native
  IMUs matched. Both aided geometry windows and all six transport audits
  passed. Use S/`independent-check.json`, `expected-selector.json`,
  `pinned.json`, `review.json`, `closeout.json` and `final-changes.json`.
  Original logs restored and container stopped. Preserve all earlier evidence.

### Decision before any motion

Review whether to authorize **one new original first-lane attempt only**.
Use the exact S/v2 overlay and S/`stationary-aided-2-command.json` settings,
including `--experimental-track-clock-wait`, the same estimator and four
profiles. Use S/`stationary-aided-2-score.json` with the companions
S/`stationary-control-score.json` and S/`stationary-aided-1-score.json`.
Revalidate all identities and actual transports before motion. Preserve the
original route, geometry, limits and guards. Stop on readiness, freshness
or authority failure and preserve the entire attempt. No automatic retry.
Any relevant implementation change requires fresh stationary qualification.
No turns, full route, default adoption or Components E/F/G.

## Earlier checkpoint — Phase 3 first lane failed on command authority

December 25, 2026, Eastern time. **Stopped for review. The one approved
attempt has been used. No retry.** The goal remains incomplete and Component D
remains PARTIAL. Read the [first-lane report](navigation_component_d_phase3_first_lane_report.md)
and the [goal brief](navigation_component_d_delivery_goal.md).

**P3** is `Rover/artifacts/navigation/d-first-lane-phase3-20261226T002112739702416Z/`.

- All three E2 stationary scores reproduced exactly. Preflight verified 59
  file identities. The four live participant checks passed before motion.
  Lifecycle readiness passed. No implementation, profile, model, route,
  timestamp, threshold or safety guard changed.
- One FollowPath attempt targeted the original 2.4 m first lane. The
  selector saw track stamp 16.024 s at local ROS 16.023 s. Age **−1 ms**
  triggered revocation. The rejected command was never forwarded. Cancellation
  was acknowledged, outputs went to zero and the tracker verified stopped at
  ROS 17.119 s while still in FAULT. No re-arm, spin or further action ran.
- Full-window input fidelity PASS, 13,561 IMUs with zero missing, duplicate
  or future callbacks. Both late-stop measurements are within limits.
  Endpoint error 1.280246 m exceeds 0.10 m. **Original lane score FAIL**.
  The original and qualified score functions agreed. Both CLI JSON writers
  failed on NumPy int64, so P3/`export-scores.py` performed lossless integer
  serialization offline. Both original error logs remain.
- Read P3/`original-score.json`, `qualified-score.json`,
  `authority-review.json`, `preflight.json` and the full `first-lane/`
  recording. Logs restored, original container stopped. Earlier checkpoints
  below are history. Never reuse a trial directory or clean the dirty tree.

### Restart only after review

> Preserve the failed attempt. The selector's negative age is established,
> but the ordering of clock updates and command delivery inside the selector
> remains unresolved. Review the proposed disarmed timing investigation
> before further experiments. No new motion is authorized. Preserve the
> negative-age guard. Any relevant implementation change requires fresh
> stationary qualification. No turns, full route, defaults or E/F/G.

## Earlier checkpoint — fresh Phase 2 stationary set passed

December 25, 2026, Eastern time. **Paused for review before Phase 3 or
driving. Overall goal incomplete. Component D remains PARTIAL.** Read the
[estimator comparison and qualification report](navigation_component_d_phase2_estimator_report.md)
and [goal brief](navigation_component_d_delivery_goal.md). The user approved
the estimator-only change. Earlier approval requests below are historical.

**E2** is `Rover/artifacts/navigation/d-estimator-phase2-20261226T000031307104450Z/`.

- Both aided estimator loopback diagnostics held intake waits below 14 ms.
  The first failed during controller lifecycle configuration. The client
  timed out after 15 s and a later query showed inactive. The second collected
  its full window. Stationary tests omit action servers, so this risk remains.
- Original estimator LOCALHOST reversal reproduced 333.658 ms in
  `rcl_wait` spanning a processing-age latch. Ten queued IMUs exceeded 150 ms
  while the main thread also stalled. Clock, IMU and LiDAR bridges kept
  publishing. The internal cause and lock owner remain unresolved.
- The strict opt-in uses the same three bridge profiles plus the Point-LIO
  loopback XML. All six actual transport audits and 19 targeted tests passed.
  Control and both aided windows PASS on the final setup. Both scorers agree
  on all 26,759 IMUs, with no missing, duplicate or future callbacks. Both
  geometry gates passed. No lane or driving attempt ran.
- E2 contains the complete recordings, protocols, source diff, actual audits,
  `review.json`, `verified-batch-review.json`, `independent-check.json` and
  closeout records. Original logs are restored and the container is stopped.

### Restart after Phase 3 review

> Keep the goal paused until the user reviews the original first lane. Do
> not repeat completed batches or earlier approvals. Use E2's exact tested
> configuration and three current scores as detailed in the latest report.
> Revalidate identities, preserve all failures and stop on unresolved startup
> or authority faults. Any relevant change invalidates the stationary set.
> No isolated turns, full route, defaults or E/F/G.

## Earlier checkpoint — Phase 2 stationary set failed

December 25, 2026. **Paused for review. Phase 2 and the overall goal are
incomplete. Component D remains PARTIAL. No Phase 3 or driving.** Read the
[LiDAR comparison and stationary report](navigation_component_d_phase2_lidar_report.md)
and [goal brief](navigation_component_d_delivery_goal.md). Earlier scope decisions
below are historical. The user approved the LiDAR-only comparison and passive
estimator intake tracing. Both are complete. Do not repeat those approvals or
the earlier wheel, clock, IMU or Phase 2 approval questions.

The new artifact root **L2** is
`Rover/artifacts/navigation/d-lidar-phase2-20261225T200923195078690Z/`.
Preserve all six runs and every prior recording. Do not reset the dirty tree.

- The XML passed schema validation before wiring. All six effective transport
  audits passed. Clock and IMU profiles stayed fixed, LiDAR used isolated
  loopback except on reversal, and Point-LIO retained LOCALHOST and SHM.
  Original timestamps, QoS, age and queue limits remain in force.
- Aided loopback 1 failed before readiness. LiDAR publication peaked at
  2.235 ms. The identified estimator intake thread spent 333.963 and
  213.328 ms inside `rcl_wait`. The later jump over 453 IMU stamps was
  already visible at take return. Independent ROS saw them all before latch.
  Loopback 2 and the original-policy reversal collected 15 seconds each.
  The earlier LiDAR publication block and this intake failure are distinct.
  The reason the participant did not deliver in time is unresolved.
- The opt-in strict runner and scorer now bind both sensor bridge identities
  and the complete stationary set. Without the diagnostic interposers,
  control PASS, aided 1 PASS, aided 2 FAIL before window. A 333.581 ms
  receipt gap preceded a jump over 228 stamps. All 228 appear in native and
  independent ROS journals. The original scorer agreed. **No lane readiness.**
- 16 targeted tests passed. L2 contains `phase2-source.diff`, the two declared
  protocols, full command arrays, transport audits, `batch-review.json`,
  original and current scores, source snapshots and restoration records.
  Original candidate logs are restored and `thirsty_easley` is stopped.

### Next scope decision

Review the [concrete proposal](navigation_component_d_phase2_lidar_report.md#decision-for-review)
before any further experiment. It would apply explicit loopback UDP **only
to the estimator participant** with the three tested bridge profiles held
fixed, for two disarmed aided diagnostics and one estimator-policy reversal.
This extension is unapproved and unimplemented. It could affect every endpoint
on that participant. No further run, motion, production change or E/F/G work
is authorized by this checkpoint.

### Restart after review

> Read the latest LiDAR report and L2 final checkpoint. Honor the user's
> decision on estimator participant scope. Do not repeat the completed batches
> to select a passing subset. Preserve all evidence, dirty source and guards.
> A supported repair and fresh complete control plus two aided passes on one
> exact configuration are still required. Pause before Phase 3 or driving.

## Earlier checkpoint: Phase 2 diagnosis; LiDAR publication wait located

December 25, 2026. **Phase 2 incomplete; overall goal incomplete; Component D
PARTIAL / not accepted.** The user approved Phase 2 and required fixed tested
clock/IMU profiles, unchanged LiDAR transport/QoS/timestamps/limits, and a pause
before Phase 3 or driving. That approval is satisfied for the work below; do not
ask for it again. Read the [Phase 2 report](navigation_component_d_phase2_delivery_report.md).

New artifact root, abbreviated **P2**:

`Rover/artifacts/navigation/d-delivery-phase2-20261225T193647570211Z/`

Read-only LiDAR publication timing, native cloud receipts and steady ROS cloud
receipts are implemented and correlated with unchanged estimator journals.
The original one-aid-off/one-aided 15-second disarmed pair both COLLECTED. A
predeclared bounded follow-up pair requested 60-second observations; both fail
before their collection windows. All four full recordings remain preserved.

- Aid-off reproduction: LiDAR stamp 7.182 s blocks **332.406074 ms** inside
  publication, with 0.043875 ms CPU and 58 sleeping futex samples. Native clouds,
  IMUs and ROS clock advance. Publication and observer receipt return **after**
  latch 16346116433847 ns / ROS 7.348 s. Last estimator scan is 7.091 s; all
  5,072 admitted IMUs drain in order. Intake peak 39, distinct filter peak 257.
  This locates the earliest missing stage inside LiDAR publication for this run;
  the mutex owner/internal library stack is unproven.
- Aided reproduction: an earlier 317.283110 ms LiDAR publication wait is retained,
  but the later latch is **IMU gap/ordering**. Estimator receipts pause
  **334.099493 ms** while native/independent ROS inputs advance and clock/IMU
  publications stay short. Receipt jumps 3.531 -> 3.752 s, skipping 220 stamps.
  Intake peak 94, filter peak 100. Delivery/dispatch at the estimator participant
  remains unlocated; the concurrent main phase-7 label does not prove filter work.

All four effective transport audits PASS: clock/IMU remain tested loopback with
no observed SHM and loopback DDS receive sockets; LiDAR keeps original LOCALHOST,
SHM and wildcard DDS. Installed estimator/bridge identities and original limits
are unchanged. The six-cloud semantic/trace smoke and all 13 targeted tests PASS.

**No evidence-supported repair within the fixed LiDAR-policy constraint was
selected. No fresh stationary qualification, Phase 3 or driving ran.** These
diagnostics cannot substitute for the original full-window qualification set.
The strict runner still needs explicit IMU identity support after a selected
repair; old passing reports cannot authorize motion.

### New scope decision for review

P2/{`proposed-lidar-loopback.xml`,`proposed-next-review.json`} is a concrete
**unexecuted** proposal: apply the same Fast DDS loopback policy only to LiDAR
for two aided disarmed 15-second diagnostics and an original-policy reversal,
with clock/IMU fixed. Add read-only identified estimator intake-thread tracing
for the separate receipt gap. No estimator transport extension is proposed.
The XML is not wired into any launcher and has not been runtime/schema-qualified.

**Do not execute the LiDAR policy extension without approval:** the user's
explicit unchanged-LiDAR-policy instruction is this new boundary. Do not repeat
satisfied wheel/clock/IMU/Phase 2 approval questions. Keep goal paused for review,
Phase 2 incomplete, and stop before Phase 3 or any driving.

P2 contains original source/vendor/log snapshots, all attempt analyses, actual
process/socket audits, test logs and final preservation/closeout records. All
25,886 prior artifact entries remain unchanged; original candidate logs are
restored and `thirsty_easley` is stopped (PID 0, exit 0). Never overwrite a trial
or reset/clean the dirty checkout.

### Restart after the new review

> Continue from the Phase 2 report and P2 final checkpoint. Four diagnostic
> attempts are complete, including both failures; do not repeat them to select
> passing windows. LiDAR publication is measured blocking while upstream inputs
> advance, and a separate estimator receipt gap remains. Check the user's new
> scope decision before the prepared LiDAR-only transport comparison. Preserve
> the installed candidate, all recordings, original logs and every guard.
> A supported repair and fresh aid-off/two-aided stationary qualification remain
> unmet. No driving or Phase 3 without its review. No defaults/full route/E/F/G.

## Earlier checkpoint: Phase 1 executed; pause for review before Phase 2

December 25, 2026. **Overall goal incomplete; Component D PARTIAL / not accepted.**
The user's explicit Phase 1 approval was exercised in full. Read the
[Phase 1 IMU profile report](navigation_component_d_imu_profile_phase1_report.md)
and [goal brief](navigation_component_d_delivery_goal.md). Earlier pending-IMU
approval wording below is historical; do not ask for that approval again.

The prepared unchanged script in
`Rover/artifacts/navigation/d-clock-profile-20261225T184553167611Z/`
ran both disarmed IMU loopback attempts and the original-IMU-policy reversal.
The first and reversal complete their 15-second collections. The second fails
2.814155 s into collection with **filter IMU buffer overflow**, phase 3. All
startups, failures and generated logs are retained; no qualification or motion ran.

Effective transport passes: intervened clock/IMU processes have no observed SHM
threads and only 127.0.0.1 DDS receive endpoints; reversal IMU restores SHM and
wildcard DDS. Maximum IMU publications are 3.676743 / 2.141371 / 3.017495 ms;
clock maxima are 4.857032 / 3.554619 / 3.528161 ms. No pre-boundary publication
returns after latch/cutoff. Original-policy reversal is also clean, so this
comparison does not establish a cure for the earlier 332–334 ms wait.

At the failure, all 7,984 admitted IMUs reach estimator callbacks in exact stamp
order through 9.986 s. Intake maximum is 45; the distinct filter buffer reaches
257. Last estimator scan receipt is 9.728 s, 277.215273 ms steady time before
latch; subsequent scan receipt/consumption is the next stage to locate. The
complete independent cloud stream contains 9.819/9.910 s acquisitions but has no
steady cloud receipt timestamps, so pre-latch observer arrival is unproven.
Separate startup/aid-off failures remain unresolved.

New closeout evidence, abbreviated **PHASE1**, is:

`Rover/artifacts/navigation/d-imu-profile-phase1-20261225T191835327482Z/`

Read `phase1-review.json`, `failure-stage-review.json`, each `*-analysis.json`,
`WORKING_STATE.md`, and final preservation/closeout records. Prepared source and
binary assertions match; 11 targeted tests pass. Source/vendor state, original
candidate logs and all 24,195 prior artifact entries are preserved. Container
`thirsty_easley` is restored stopped. Runtime implementation/defaults unchanged.

**Stop here for user review. Phase 2 is not approved.** The concrete recommended
next batch is one disarmed aid-off and one aided attempt with read-only LiDAR
publication timing and steady observer cloud receipt timing, holding tested
clock/IMU profiles fixed and preserving installed LiDAR policy/QoS. Locate scan
publication/delivery/subscription before selecting a bounded repair; also retain
and investigate the aid-off startup-age failure. See the report for exact scope
and limits. No new backend or LiDAR transport-policy extension is proposed.

The current strict runner still cannot qualify an IMU-profile motion setup.
After any selected repair, freshly pass aid-off plus two aided full stationary
windows with exact identities, then pause before original-lane validation.
Phase 1 is a review checkpoint, not goal completion or motion authorization.

### Restart after review

> Continue from the Phase 1 report and PHASE1 final checkpoint. The full prepared
> three-attempt comparison is already executed; never rerun or overwrite its
> outputs. Goal is paused and incomplete; check the user's new Phase 2 scope
> before runtime or implementation. Preserve the dirty checkout, every failed
> recording and original logs. The profile is effective but did not cure the
> filter-buffer failure. Next locate the missing estimator scan stage, with
> failure-aligned acquisition/publication/receipt timing and original guards.
> Strict qualification and first lane remain unmet. No defaults/full route/E/F/G.

## Earlier checkpoint: clock profile exercised; IMU publication also blocks

For a fresh goal-driven session, use the
[goal brief and starting prompt](navigation_component_d_delivery_goal.md).
It defines the repair phases and review checkpoints; the IMU trial remains
pending until the user sends its approval prompt.

December 25, 2026. **Component D remains PARTIAL / not accepted.** Read the
[clock profile and IMU report](navigation_component_d_clock_profile_report.md)
first. The user approved continuing the prepared clock fix with “continue with
a fix.” The clock-only profile review below is now historical and satisfied.

The latest artifact root, abbreviated **PROFILE**, is:

`Rover/artifacts/navigation/d-clock-profile-20261225T184553167611Z/`

- Both 15-second clock-profile diagnostics complete with effective loopback UDP,
  no clock SHM threads, and maximum clock publication spans 3.578/4.440 ms.
  Original-policy reversal also completes; do not claim a universal cure.
- Full stationary qualification is **incomplete**: the aid-off control fails
  raw-scan age; two aided full windows pass (8.952/8.905 s). No lane or turn ran.
- New read-only IMU instrumentation catches 332–334 ms **inside IMU publication**
  while native IMU and ROS clock advance. The identified IMU publisher sleeps
  at a futex; no debugger is attached. The detailed mutex owner is unproven.
- A separate aid-off probe diagnostic fails estimator processing age without a
  long IMU/clock publication span. Further causes remain possible.
- Production defaults, global backend, estimator binaries and original limits
  are unchanged. The final isolated-helper source differs from the passing
  static runs, so those reports cannot authorize motion.

### Next decision: extend the same isolated profile to the IMU bridge

The existing clock-only transport scope does not authorize a new process's
transport/discovery policy. **Do not run the IMU profile until the user approves
that extension.** This is the specific pending review; earlier estimator and
clock approvals must not be requested again.

The concrete candidate is `Rover/tests/navigation/fixtures/imu_loopback_udp.xml`.
It uses the same Fast DDS backend and explicit UDPv4 loopback/unicast policy;
only the IMU process gets SYSTEM_DEFAULT discovery and this XML. Installed IMU
bridge binary, original QoS/stamps/limits and the tested clock profile remain.
Schema validation and 11 targeted tests pass; this IMU XML has never run.

PROFILE/{proposed-imu-profile-protocol.json,run-proposed-imu-profile.py} prepare
two serial disarmed 15-second IMU-profile attempts plus an original-IMU-policy
reversal, with both process/socket audits and exact hash assertions. After
approval, inspect effective transport and every full result, then stop for
review before further qualification. No full route/default/E/F/G work.

Before any eventual motion, freshly pass the full aid-off control and two aided
static windows on the final exact configuration. The wheel runner deliberately
has no IMU-profile motion option yet; probe/profile diagnostics cannot satisfy
its configuration guard. First-lane PASS remains required before turns.

### Restart and preservation

Use the same checkout, branch, container, original estimator and isolated
clock-v2 install recorded below. Container `thirsty_easley` was originally
stopped and is restored stopped at closeout. Runtime remains serial in Jazzy,
domain 219, unique Gazebo partitions, original seed/scan/1,000 Hz test profile.
Never run a build/test suite/replay concurrently with Gazebo.

PROFILE contains `before/`, initial source/artifact inventories, unchanged
original failed evidence, per-trial generated logs, probe source/build identities,
final preservation checks, and `WORKING_STATE.md`. Read its FINAL CHECKPOINT.
Never reset/clean the dirty checkout or overwrite a trial directory.

### Current starter prompt

> Continue from the latest checkpoint and clock profile report. Preserve the
> dirty tracked/untracked implementation and every failed recording. The
> clock-only loopback profile has run; do not redo its initial review. Static
> prerequisites are incomplete, and read-only instrumentation now locates a
> 332–334 ms IMU publication wait while ROS clock advances. Check the latest
> user approval before running the concrete IMU-only discovery/profile extension
> in PROFILE/run-proposed-imu-profile.py. Keep the same backend, all original
> guards and disarmed authority. Audit effective transports and full recordings;
> stop for review before fresh qualification/motion. Do not start E/F/G or adopt
> defaults. Restore original candidate logs and stopped-container state.

## Earlier checkpoint: publication mutex wait located (historical)


**Component D remains PARTIAL / not accepted.** The native-callback/publication
diagnostic is implemented and a blocking publication path is located. Read the
[clock publication report](navigation_component_d_clock_publish_report.md)
first. Earlier wheel implementation approvals remain satisfied; do not ask for
them again. No estimator/default/model/command change or new motion test occurred.

The latest artifact root, abbreviated **CLOCK**, is:

`Rover/artifacts/navigation/d-clock-delivery-20261224T045251393916Z/`

The earlier **REPAIR** root and all its failed recordings remain required
evidence. Everything under “Previous checkpoint” below records the preceding
handoff; its instruction to begin bridge instrumentation is now completed.

### Findings and limits

- `trace-default-2` measures 202.451998 ms inside publication, with only
  0.173835 ms callback-thread CPU; native observers receive 200 advancing clock
  updates while the ROS clock observer receives none. Another attempt has a
  331.865403 ms publication span. These are startup observations, not cropped
  passing diagnostic windows.
- `thread-default-3` identifies the callback PID/TID and repeatedly samples it
  sleeping at `futex_do_wait` during a 185.701813 ms publication span, with
  unchanged scheduling counters. It later fails intake overflow. The clock
  wait is not established as the unique cause of the IMU burst.
- `stack-sync-2` captures that callback in `pthread_mutex_lock` through Fast
  DDS `RTPSWriter::send_nts`. A discovery thread in the same snapshot is inside
  `SharedMemTransport::find_port`. The lock-owner chain remains unproven.
  Debugger attachment changes timing; use this recording only for stack
  diagnosis, never as an undisturbed freshness/qualification result.
- Best-effort reliability still has a 334.107 ms publication span; asynchronous
  publication still has 100–125 ms waits and an IMU ordering failure. Neither
  candidate is accepted. Service-reply failures also remain retained.
- The requested `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` counterfactual was **not an
  effective UDP-only intervention**: actual clock-process SHM threads remain.
  Matching RMW 8.4.4 source explicitly adds SHM/UDP and disables built-in
  transports under `LOCALHOST` discovery. Do not report these trials as a
  successful or failed genuine UDP-only comparison.
- `stack-sync-1` fails IMU ordering with only a 3.104 ms maximum clock publish
  span and no debugger trigger. Other input delivery failures remain unresolved.

### Exact next decision: discovery profile review

The previous authority boundary below explicitly reserves **“unresolved
backend/architecture choices”** for separate review. Effective transport control
here requires changing the clock process's discovery policy from `LOCALHOST`
to `SYSTEM_DEFAULT`, with an explicit XML loopback/unicast profile. That is the
new review decision; it is separate from the already approved wheel estimator
work. **Do not execute this profile until the user approves this diagnostic.**

The concrete review candidate is
`Rover/tests/navigation/fixtures/clock_loopback_udp.xml`. It selects custom
UDPv4 on interface 127.0.0.1, explicit unicast discovery/initial peers, 32 initial
peer slots and no built-in transports. Other processes retain their current
policy. Writer-QoS-from-XML stays off; synchronous reliable depth-10 publication,
original stamps, all estimator/command limits and disarmed authority remain.
The installed Fast DDS XSD accepts it. **Only schema validation has run**;
effective transport, host isolation, discovery and interoperability are untested.

`CLOCK/proposed-discovery-profile-protocol.json` and
`CLOCK/run-proposed-clock-profile.sh` prepare two serial 15-second disarmed
profile attempts followed by the original-policy reversal. No participant has
been launched with this XML. After approval, first verify actual XML/env hashes,
absence of SHM transport and loopback-only endpoints; reject the intervention
as invalid if SHM remains. Preserve every failure and complete recording.
Stop for review of those results before static requalification or motion.

Do not silently replace this proposal with a different RMW backend, global
discovery change, project-wide transport policy or default adoption. Do not
delete shared-memory runtime files to conceal the reproduced state.

### Restart locations and identities

The checkout/branch/HEAD, existing container and estimator are unchanged from
the earlier checkpoint. Runtime work uses `thirsty_easley` and
`/workspaces/Payload26_27/Rover`; restore its originally stopped state at closeout.
This continuation's closeout verifies the container stopped (`exited`, PID 0,
exit 0), all 14,872 pre-existing navigation artifact hashes matching, all 300
initial outer files present, and all 78 vendor files/four original text logs
unchanged. Only the diagnostic runner and the two declared existing documents
changed among the initial files. Approximately 17 GiB remain available.
Source Jazzy and the main workspace only. Trials remain serial, domain 219,
unique Gazebo partitions, seed 42, original 1,000 Hz opt-in profile and 180x11
scans. No compiler, replay or test suite may run concurrently with a simulation.

| Under CLOCK | Purpose |
| --- | --- |
| `all-attempts-summary.json`, `*-final-audit.json` | Complete results, failure-aligned publication spans and neighboring observers |
| `thread-default-3/clock-thread-samples.jsonl` | Passive identified-thread waiting evidence, before any debugger work |
| `stack-sync-2/{clock-stack-trigger.json,clock-blocked-stack.log,clock-stack-capture.json}` | Pre-attach state, callback/discovery stacks and perturbation timestamps |
| `clock-udp-{1,2}/clock-process-audit.json` | Requested UDP env plus still-active SHM threads; invalid intervention |
| `bridge-v1-source/`, `bridge-v2-source/`, `upstream/` | Tested source snapshots and matching upstream archive/source |
| `bridge-install/ros_gz_bridge/`, `bridge-v2-install/ros_gz_bridge/` | Separate isolated installations; global package untouched |
| `verified-bridge-identities.json` | Verified restored v1 and separate v2 executable/library hashes |
| `source-reproduction-checks.json`, `sampler-smoke.json`, `trace-calibration.json` | Source parity and diagnostic checks |
| `proposed-profile-schema-check.json` | Review-only XML/schema hashes; no runtime approval or acceptance |
| `initial-source-manifest.json`, `initial-navigation-artifacts.json`, `before/` | Initial dirty state, hashes and preserved source |
| `final-source-preservation.json`, `final-navigation-artifact-preservation.json`, `runtime-closeout.json` | Closeout preservation and container/process evidence |
| `WORKING_STATE.md` | Working notes; read through FINAL CHECKPOINT |

Both bridge versions have executable SHA
`e5b1a25052e5d112f7e32cfc62109611c5eff1ef151add85ff4a332fe6b604e1`.
Their loaded libraries differ: v1 is `af618e4d…`; v2 is `3a43df29…` (full hashes
in the report/manifest). **Executable identity alone does not identify this
bridge implementation.** All callback-thread/stack work uses v2. The estimator
still uses exact installed SHA `a24e974b…`; main baseline remains `f640049f…`.
Verify host `/workspaces` symlinks inside the container.

Trackable diagnostic source is
`Rover/tests/navigation/{prepare_clock_trace.py,clock_trace.hpp,analyze_clock_delivery.py,sample_clock_thread.py,diagnose_wheel_delivery.py}`.
The source preparation helper reproduces all 113 non-cache files of each tested
bridge snapshot. Rebuilds must be isolated, serial and explicitly set
`CMAKE_INSTALL_PREFIX`; colcon can otherwise reuse a cached prefix despite a
different `--install-base`. Keep all failed build/setup logs. Preserve the tested
v1 and v2 installations rather than overwriting either.

The full original limits, command ownership, offline-truth rules and wheel
qualification protocol remain in force below. A surviving repair still needs
fresh complete disarmed control and two aided static windows on its exact
binary/configuration before the original first lane. Lane PASS is required
before either isolated turn. Full-route/default adoption and E/F/G stay outside
this continuation.

### Earlier starter prompt (historical)

> Continue from this handoff and the clock publication report. Preserve the
> dirty source, original estimator/vendor logs and every prior failed recording.
> Clock publication has been located blocking through Fast DDS send locking;
> do not redo initial bridge instrumentation or call QoS/async changes a fix.
> The environment-only UDP comparison was invalid because LOCALHOST discovery
> added SHM back. The explicit clock-only loopback XML/discovery diagnostic is
> prepared and schema-checked but requires the recorded separate review before
> execution. Check the user's latest approval, then stay within that scope.
> Do not alter numerical guards, adopt defaults, run motion without fresh
> prerequisites, start E/F/G, or replace the middleware backend without review.

## Previous checkpoint (historical evidence and unchanged guard details)

December 23, 2026. **Component D remains PARTIAL / not accepted.** The current
wheel-aid candidate passes stationary qualification but fails its first moving
lane. Continue from this checkpoint; earlier geometry-first and initial
implementation assignments are historical.

## Assignment and authority

The user approved the default-off wheel-aided estimator implementation, startup
and sparse-scan repairs, disarmed qualification, and conditional first-lane and
isolated-turn checks. Those approvals remain satisfied; do not ask for them again.
This handoff was requested to transfer the work, and its creation ran no new
simulation or tests.

**Next: locate the stopped updates in the existing native-to-ROS clock path,
then develop and validate a bounded repair supported by that evidence.** Preserve
the candidate and failed recordings. Keep implementation opt-in and use isolated
builds. After any relevant implementation or procedure change, repeat the
disarmed prerequisites before retrying the original first lane. A lane PASS is
required before isolated left/right turns. Full-route testing, default adoption,
E/F/G and unresolved backend/architecture choices require separate review.

Read the [repair report](navigation_component_d_wheel_repair_report.md), then the
key evidence listed below. Consult the
[velocity cause report](navigation_component_d_velocity_cause_report.md) for the
original estimator failure and the
[wheel-aid implementation report](navigation_component_d_wheel_aid_report.md)
for measurement design. The older
[velocity handoff](navigation_component_d_velocity_fix_handoff.md) and
[D fix handoff](navigation_component_d_fix_handoff.md) retain history; their
unimplemented-proposal wording does not describe the current checkout.

## Environment and preservation

| Item | Current checkpoint |
| --- | --- |
| Host | Linux ARM64 VM inside the user's MacBook |
| Checkout | `/home/adi-sath/Payload26_27` |
| Branch / HEAD | `navigation` / `6e0f3baa5a75cfb498319a7bc61baa72c1a2052c` |
| Container | `thirsty_easley`, ID `7568f46f9e2fe536f0930129a4c98a199ad41cb9f468e114098f3c2e92789a9c` |
| Container state | Verified stopped (`exited`) when writing this handoff |
| Container checkout | `/workspaces/Payload26_27`; ROS workspace is `Rover/` |
| Stack | ROS 2 Jazzy, Gazebo Harmonic, Point-LIO, Nav2 |
| Git state | Dirty, with important tracked modifications and untracked patches, tests and docs; no remediation changes committed |

Before editing, capture both outer and vendor Git status/diffs, untracked file
lists and content hashes. `git diff` alone misses much of this implementation.
Do not reset, clean, checkout-overwrite, commit or delete prior work as a startup
step. Do not overwrite an existing trial directory or score. Keep original vendor
`Log/{mat_out,pos_log,imu_pbp}.txt` files intact.

Source, binary hashes, branch and stopped container were rechecked for this
handoff. `fresh-agent-handoff-state.json` under REPAIR records this handoff's
outer tracked/untracked file hashes and status. At the preceding repair closeout,
all 21,234 retained artifact files
matched the cleanup inventory; all 289 initial outer files and 77 initial vendor
files remained present, and original vendor logs were unchanged. See
`final-artifact-preservation.json` and `final-source-preservation.json` below.

Approximately 19 GiB were available at closeout. Earlier storage cleanup was
explicitly authorized and completed: some older regenerable recordings were
removed while reports and current navigation evidence were retained. Do not
rerun that cleanup or assume every historical raw-data path still exists.

## Architecture and current implementation

Original problem: Point-LIO's internal filter reports velocity after physical
stopping. A frame conversion or outgoing twist overwrite does not fix that
internal state. The candidate adds qualified wheel measurements to the filter.

The flow remains measured joint velocities plus reviewed model transforms ->
bounded wheel/scan evidence -> internal Point-LIO state/covariance update ->
`/localization/imu_odometry` -> `rover_body_odometry` -> canonical `/odom` and
`odom -> base_link`. The body adapter remains the canonical owner. The command
selector remains the sole `/rover/cmd_vel` publisher; the gateway remains the
sole downstream command publisher. Truth/physics observations are offline only.

The vendor checkout is `Rover/src/external/point_lio`, pinned to upstream
`a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`. It is ignored by outer Git; reviewed
patches are the reproducible source of the changes. All eight patches are
applied. Its 64 candidate source files were checked against the isolated source
and manifest when writing this handoff.

| Patch | Purpose |
| --- | --- |
| 1–3 | Reviewed sensor ingestion, regressing-LiDAR rejection and enriched IMU odometry output |
| 4 | Default-off internal wheel-velocity/rest measurement and evidence qualification |
| 5 | Bound validation LiDAR buffering after failure |
| 6 | Explicit clock/scan/IMU startup admission; bounded causal input holding; sparse normal support at 8/16/32 neighbors |
| 7 | Processing-phase and thread-CPU diagnostic journal; instrumentation alone is not a scheduling repair |
| 8 | Persistent main executor/node association in the opt-in profile; legacy default executor lifetime retained |

Use `Rover/scripts/localization/apply_point_lio_patches.sh`; it accepts only exact
reviewed prefixes and preserves generated logs. If it refuses a checkout,
inspect the discrepancy rather than resetting it. Preserve the tested patches;
prefer a subsequent explicit patch for a new reviewed vendor change.

Main vendor files: `src/rover_wheel_runtime.cpp`,
`include/rover_wheel_runtime.hpp`, `include/rover_input_admission.hpp`,
`include/rover_scan_motion.hpp`, `include/rover_wheel_measurement.hpp`,
`src/Estimator.{h,cpp}` and `src/laserMapping.cpp`.

Both `rover_wheel_aid.enabled` and `rover_wheel_aid.qualified_imu_profile` default
false. Tests explicitly enable the 1,000 Hz, 0.001 s IMU profile and instantaneous,
noiseless simulation scans with the original sparse 180x11 LiDAR. Production
defaults remain 100 Hz with 0.01 s IMU interval. Do not enable defaults.

## Exact source, binary and evidence locations

Host-relative artifact root, abbreviated **REPAIR** below:

`Rover/artifacts/navigation/d-wheel-repair-20261224T023218551282Z/`

| Under REPAIR | Contents |
| --- | --- |
| `candidate-src/point_lio/` | Current eight-patch isolated source |
| `candidate-build/`, `candidate-install/point_lio/` | Isolated build and installed candidate; main installation untouched |
| `before/`, `outer-initial-*`, `vendor-initial-*` | Original source/state snapshots and inventories |
| `v1-source/`, `seven-patch-source/` | Earlier tested source snapshots |
| `eight-source-manifest.json`, `eight-patch-manifest.json` | Current source/patch hashes |
| `eight-installed-binary-audit.json` | Correct installed binary identity and matching actual trial copies |
| `qualification-protocol-v3.json` | Predeclared exact-binary static and conditional motion gates |
| `delivery-diagnostic-protocol.json` | Predeclared pair of passive delivery attempts |
| `WORKING_STATE.md` | Chronological working notes; read through the FINAL CHECKPOINT, not just its older opening |

**Installed candidate and actual current trial executable SHA-256:**

`a24e974b6703eb0cb13380f1c792222d047bbe23c9b73334c85c672bbd146406`

**Unchanged main baseline** (`Rover/build/point_lio/pointlio_mapping`) SHA-256:

`f640049fcdba84effad590898686e4694a747501b01941f99173c28edc63a695`

Do not use the earlier `eight-binary-manifest.json` as installed-binary identity:
it mistakenly records the build executable's `cd25…` hash. Installation removes
the build RPATH, changing the hash. The correction is explicit and the original
manifest is retained. All current control/aided/lane trial copies match `a24e…`;
the motion runner enforces exact installed-binary prerequisites. A host installed
symlink can also refer to an absolute `/workspaces` path; verify it inside the
container rather than assuming a broken host symlink means missing installation.

## Results: retain passes and failures together

| Attempt under REPAIR | Result |
| --- | --- |
| `baseline-stable-1` | PASS: entire 9.190 s static window; 9,190 native IMUs; max receipt age 35.157 ms |
| `candidate-stable-1` | PASS: entire 9.151 s static window; 9,152 native IMUs; 34/34 valid registrations and matching applied rest updates; max age 56.106 ms |
| `candidate-stable-2` | PASS: entire 8.691 s static window; 8,691 native IMUs; 32/32 valid registrations and applied rest updates; max age 66.151 ms |
| `lane-stable-1` | FAIL after brief FollowPath motion: frozen ROS time, repeated Nav2 source stamp, selector revocation, then IMU intake overflow; validation window incomplete |
| `delivery-loaded-1` | Complete 15 s disarmed diagnostic with Nav2 active; no availability failure; one observed ROS `/clock` publisher |
| `delivery-loaded-2` | FAIL before Nav2 startup or diagnostic window: ROS clock stops while native clock and native/ROS IMUs advance |

The three static gates have no missing/duplicate/future IMU callbacks in their
complete predefined windows. Candidate maximum full canonical linear norms are
8.515e-7 and 3.923e-6 m/s. These establish stationary evidence availability in
this scene, not successful moving/stopping behavior or a general rest detector.

Earlier failures remain unresolved evidence: six-patch intake overflow;
seven-patch ROS clock/IMU delivery stalls; and `lane-1`, which missed 44 estimator
receipts while native and independent ROS observers had those acquisitions.
That lane attempt failed before arming. Patch 8 has not established the unique
cause or universal repair of all these failures. The report catalogs them.

### The lane failure

Read `lane-stable-1/{summary.json,commands.json,statuses.json,requests.json,
imu-fidelity.csv,scheduling.csv}` and
`lane-stable-1-delivery-audit.json`, plus its failed score.

Nav2 emits stamp 9.671 s twice, about 50 ms apart, while ROS time is frozen.
The selector correctly rejects the duplicate and cancels the action. Estimator
IMU receipts pause 334.465 ms, then a burst fills the unchanged 256-sample intake:
257 samples arrive within 8.662 ms of the last drain. Failure is recorded in
phase 4, whose current span is only about 8.6 ms. **Do not infer a long filter
computation from the phase label.** No completed stopped window or lane PASS
exists. Neither turn was run.

### The strongest clock-path evidence

Read `delivery-loaded-2-failure-aligned.json` first, alongside the attempt's
`summary.json`, `native_clocks.json`, `ros_clocks.json`, `native_imu.json`,
`imu.json`, `imu-fidelity.csv` and `scheduling.csv`.

At the latched failure, steady timestamp 562850411095 ns (compare steady
timestamps within this recording, not across VM restarts):

- Estimator ROS time and the independent ROS observer stop at 1.862 s.
- Native clock continues through 2.008 s before failure.
- Native and independent ROS IMUs continue through 2.007 s before failure.
- Estimator receives the same advancing IMUs, but cannot admit them to the
  filter while its clock is behind. Queue high water is 144, below 256.
- The 1.863 s IMU waits 150.016 ms and correctly fails `future IMU expired`
  in phase 3. Main-loop processing continues; Nav2 has not started.

This reproduction rules out stopped physics, absent native clock, a general ROS
IMU outage and long filter work for this particular clock failure. It narrows
the defect to the native-clock-to-ROS-clock path shared by both readers.
**Bridge callback, ROS publication and clock-topic middleware delivery are not
yet distinguished.** Do not call this a proven bridge implementation bug or
claim this uniquely explains every earlier failure.

The successful diagnostic cannot erase the failed one. Python observer counts
are not lossless filter receipts. Failed diagnostic summaries can have no start
phase; a whole-recording maximum may include cleanup. Use the failure-aligned
audit for causal timing, and never crop a failure into a gate PASS.

## First work for the new agent

1. Inventory current state and verify identities. Read the failure-aligned
   evidence before starting another trial. Keep all source and failed recordings.
2. Inspect `Rover/launch/simulation/view_rover_launch.py`: `rover_clock_bridge`
   is an existing one-way `/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock` bridge.
   Inspect the installed ros_gz_bridge version, effective publisher/subscriber
   QoS and middleware configuration. Do not assume current upstream APIs exist
   in this installed Jazzy version or that a QoS change fixes the defect.
3. Add narrowly scoped diagnostic timing at native clock callback entry and
   immediately before/after ROS publication. Keep original simulation stamps
   and record steady timestamps, executable/source identities and endpoint
   ownership alongside both external observers. Use an isolated bridge candidate
   if instrumenting compiled code; do not replace the global/default package.
4. Predeclare a bounded serial reproduction and keep authority disarmed. Locate
   the first missing stage: native callback, blocked publication, or continued
   publication without ROS delivery. Record timing overhead. A clean attempt
   alone does not resolve this intermittent defect.
5. Once evidence supports a minimal repair, implement it opt-in, run appropriate
   targeted checks, and repeat exact-binary full static qualification. Review
   complete results before retrying the original first lane. Only a passing
   lane enables isolated left/right turns; stop before full route/default adoption.

Do not start with more normal tuning, queue growth, longer deadlines, altered
physics pacing, lower-rate validation, timestamp replacement, command-based
rest inference, output-twist suppression, wheel-odom substitution or injected
truth. These would bypass the current failure or change the qualification task.
Do not suppress the selector's duplicate/regressing-stamp rejection.

## Limits and runtime procedure

Preserve IMU intake/filter cap 256, acquisition/receipt age 150 ms, raw scan cap 8,
wheel evidence cap 128, and pre-admission deadline 5 s. Pre-admission samples are
logged but never forwarded; no future data reach the filter. Retain original
wheel uncertainty/alignment/slip, scan rank/planarity, >=80 matches and >=35%
coverage, condition>=1e-5, RMS<0.01 m, motion and boundary-coverage guards.

Keep estimated endpoint 5 cm/5 degrees; full linear norm 0.01 m/s and angular
norm 0.03 rad/s; advancing acquisition and receipt dwell 200 ms; settle deadline 3 s;
pose age 0.3 s; selector/gateway watchdogs 250/500 ms. Physical offline scoring and
the entire predefined late-stop window also remain required for motion PASS.

Run ROS/Gazebo checks in the existing container. Start it when resuming runtime
work, and restore its stopped state when finished. Source only Jazzy and the main
workspace before invoking the isolated candidate; do not source the old
fixed-calibration counterfactual overlay. Host Python lacks pytest/numpy.

Inside the container, the existing passive reproducer is:

```bash
source /opt/ros/jazzy/setup.bash
source /workspaces/Payload26_27/Rover/install/local_setup.bash
cd /workspaces/Payload26_27/Rover
repair=artifacts/navigation/d-wheel-repair-20261224T023218551282Z
trial_name="delivery-next-$(date -u +%Y%m%dT%H%M%S)"
python3 tests/navigation/diagnose_wheel_delivery.py \
  --output "$repair/$trial_name" \
  --estimator-prefix "$repair/candidate-install/point_lio" \
  --estimator-source "$repair/candidate-src/point_lio" \
  --observer artifacts/navigation/d-velocity-cause-20261223T062555272560Z/observer-build/libmotor_response_observer.so
```

This is a disarmed diagnostic, not a motion gate. It tries to activate Nav2 after
initial estimator readiness and aborts on the existing availability latch. It
records native/ROS acquisition and steady receipt times but **does not yet
instrument bridge callback/publication**. Its ROS clock subscription matches the
installed Jazzy TimeSource (depth 1, best effort); the initially attempted
`rclpy.qos.qos_profile_clock` import does not exist here. That prelaunch failure
log is retained in `delivery-loaded-1.log`; actual first collection uses
`delivery-loaded-1-run.log`.

`run_wheel_aid_gate.py` supports `--stage fidelity|lane|left|right`; it has no
full-route mode. For static control omit `--candidate`; aided runs include it.
The lane requires `--fidelity-report` with overall PASS, qualified geometry and
the exact installed binary hash. Turns additionally require `--lane-report` PASS.
Score each complete or failed attempt separately with:

```bash
python3 tests/navigation/score_wheel_aid_gate.py \
  "$repair/UNIQUE_TRIAL" --output "$repair/UNIQUE_TRIAL-score.json"
```

The scorer refuses existing outputs and returns nonzero for FAIL. Preserve that
result. Diagnostic collection status is not a substitute for this scorer.

Runtime trials are serial: ROS domain 219, unique Gazebo partition and seed 42 are
supplied by the runner. No compiler, test suite or replay may run concurrently
with a simulation trial. Use `MAKEFLAGS=-j1`, `CMAKE_BUILD_PARALLEL_LEVEL=1` and
colcon `--executor sequential` for isolated builds; package-level sequential
alone does not prevent parallel compiler jobs. Use explicit `--base-paths src`
for normal localized workspace discovery, or the isolated candidate source root.
Never rebuild the main estimator merely to run a candidate.

## Existing checks and closeout requirements

Recorded targeted checks pass: 46 C++ cases (including nine runtime cases and
all 600 real ROS subscription deliveries in its paced 1 ms regression), plus 22
Python patch-upgrade/preservation and scoring cases. See
`eight-unit-results.json`, `eight-runtime-tests.{xml,log}`, `pytest-eight.log`
and `eight-build.log`. The Python regression took 225.26 s; its CTest timeout 240 s
is a test-suite timeout, not a runtime freshness change. Synthetic patch-test
clones were deleted only after logs were retained. Do not rerun all tests without
a relevant source change or unresolved check.

Key outer source/test files are:

- `Rover/scripts/localization/apply_point_lio_patches.sh` and `Rover/patches/point_lio/`.
- `Rover/src/rover_localization/{CMakeLists.txt,package.xml}`.
- `Rover/tests/localization/test_{input_admission,scan_motion,wheel_runtime,wheel_measurement}.cpp`.
- `Rover/tests/localization/test_patch_helper.py` and `fixtures/wheel_scan_sparse.{xyz,json}`.
- `Rover/tests/navigation/{run_wheel_aid_gate,score_wheel_aid_gate,test_wheel_aid_scoring,diagnose_wheel_delivery}.py`.

At the next checkpoint, report changed architecture/source, exact installed
executables and configurations, complete pass/fail windows, quantitative timing,
remaining uncertainty and the next decision. Preserve prior failures, document
any new candidate in a report and update this handoff's latest pointer. Verify
unrelated source, vendor logs and prior artifacts remain intact; leave no runtime
process behind and restore the original container state. Do not equate input
availability, stationary evidence or synthetic tests with moving/stopped,
full-route, hardware or autonomous-navigation acceptance.

## Ready-to-paste starter prompt

> Continue Component D from
> `/home/adi-sath/Payload26_27/docs/rover_docs/navigation_component_d_clock_delivery_handoff.md`.
> Read the current repair report and failure-aligned clock evidence, inventory
> the dirty tracked/untracked state, and preserve all source and failed recordings.
> The approved opt-in wheel aid and startup/sparse-scan/executor repairs are
> implemented. Static gates pass, but the lane fails. Start with the existing
> native-to-ROS clock bridge callback/publication path; identify where updates
> stop before choosing a bounded repair. Keep 150 ms/256-sample limits and every
> original motion/safety guard. Do not repeat satisfied approval questions,
> adopt defaults, start E/F/G or run a full route. Requalify static prerequisites
> after relevant changes before any authorized lane retry; turns require lane
> PASS. Report measured results and preserve a restartable checkpoint if needed.
