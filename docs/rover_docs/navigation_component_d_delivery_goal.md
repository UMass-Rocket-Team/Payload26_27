# Navigation D: goal brief for a fresh Codex session

[Start here in a fresh session](navigation_component_d_fresh_agent_handoff.md) for the current decision, workspace and read-only checks.

**December 28, 2026.** The [approved goal-entry experiment](navigation_component_d_feedback_report.md#goal-entry-experiment)
loaded in Nav2. Five batches stopped at stationary qualification.
No new lane or turn ran. See the [current handoff](navigation_component_d_fresh_agent_handoff.md)
for the pending CPU placement decision.

**Earlier checkpoint, December 28, 2026.** The [feedback and repeatability report](navigation_component_d_feedback_report.md)
records the disarmed timing comparison and fresh qualifications. The
latest lane stayed inside the feedback limit but Nav2 aborted near the
goal. All three full scores failed. Component D remains partial. See
the [current handoff](navigation_component_d_clock_delivery_handoff.md)
for the proposed controller change. Paused before further driving.

**Earlier checkpoint, December 28, 2026.** The
[paced prototype](navigation_component_d_prototype_report.md) passed
three fresh disarmed windows and the full first lane. Its same-configuration
confirmation reached the target, stopped and then faulted on stale
feedback. The physical demonstration worked twice. Repeatability of the
complete gate remains open. Pause before further driving. See the
[current handoff](navigation_component_d_clock_delivery_handoff.md).

**Earlier checkpoint, December 26, 2026, Eastern time.** The
[continuous first-lane repair](navigation_component_d_lane_repair_report.md)
is paused for a selector policy decision. The latest isolated R/v5
and read-only dispatch overlay passed all three stationary windows.
Both lane scores failed. A two-tick future command caused immediate
revocation and one late estimated speed exceeded the original bound.
Review the [handoff](navigation_component_d_clock_delivery_handoff.md)
before resuming. No change to eligibility or further driving is authorized.
Component D remains PARTIAL and the overall goal is incomplete.

**Earlier checkpoint, December 26, 2026, Eastern time.** The
[S/v2 first-lane attempt](navigation_component_d_selector_lane_report.md)
failed on the original tracking deadline after passing near the target
and curving away. The selector successfully held and released one early
command. Input fidelity and late-stop checks passed. Both complete lane
scores failed. The single attempt is exhausted. Component D remains PARTIAL
and the goal is incomplete and paused before any further driving. See
the [handoff](navigation_component_d_clock_delivery_handoff.md).

**Earlier checkpoint, December 26, 2026, Eastern time.** The default-off
[selector experiment](navigation_component_d_selector_timing_report.md)
passed isolated tests, three disarmed timing observations and fresh
stationary qualification on all four profiles. The only armed wait and
release evidence comes from a synthetic fixture. The original lane remains
failed. The goal is incomplete and paused for review. No new driving is
authorized. See the [handoff](navigation_component_d_clock_delivery_handoff.md)
for the exact three reports and next decision.

**Earlier checkpoint, December 25, 2026, Eastern time.** The single approved
Phase 3 first-lane attempt failed. See the
[first-lane report](navigation_component_d_phase3_first_lane_report.md)
and [handoff](navigation_component_d_clock_delivery_handoff.md). All three
stationary reports reproduced on the unchanged qualified configuration.
Lane input fidelity passed. A track command 1 ms ahead of the selector's
local clock caused authority revocation. The rover stopped short of the
target. The overall goal is incomplete and paused for review. No automatic
retry, guard change or further motion is authorized. The original brief
follows for scope and history.

December 25, 2026. This document defines a proposed goal and its review
checkpoints. Writing or reading it does not authorize runtime work. The user's
new-session goal prompt specifies which phase is approved. The prepared IMU
profile trial is still awaiting that approval at the time of writing.

## Outcome and completion

Resolve the native-to-ROS clock/IMU delivery failures that block Navigation
Component D, using an isolated, default-off repair and measured evidence.
Complete the existing stationary prerequisites, then validate the original
first lane with the same final implementation and configuration.

The goal is complete only when:

1. The selected repair has valid process/library/profile/transport audits and
   a documented comparison against the original policy. Remaining failure
   mechanisms are addressed or explicitly prevent claiming completion.
2. A fresh complete aid-off control and two aided stationary runs pass the
   existing full-window scorer on the final exact configuration.
3. The original first-lane gate passes on that configuration, including its
   existing stopping, command-authority and estimator/input checks.
4. Relevant tests pass and the handoff records the implementation, full results,
   limitations, exact reproduction commands and preserved evidence.

Passing a diagnostic collection, reaching a review checkpoint, or observing one
clean run does not complete this goal. This scope does not establish full-route,
hardware or production acceptance. Keep Component D PARTIAL until its required
evidence supports a narrower, explicitly stated acceptance decision.

## Read first

Work from `/home/adi-sath/Payload26_27`, using the existing dirty checkout.
Read applicable AGENTS.md instructions, then these files in order:

1. `docs/rover_docs/navigation_component_d_clock_delivery_handoff.md`: latest
   checkpoint first; earlier sections are historical evidence and guard details.
2. `docs/rover_docs/navigation_component_d_clock_profile_report.md`.
3. `Rover/artifacts/navigation/d-clock-profile-20261225T184553167611Z/WORKING_STATE.md`:
   read through FINAL CHECKPOINT.
4. In that artifact directory, `proposed-imu-profile-protocol.json`,
   `run-proposed-imu-profile.py`, `prepared-protocol-check.json`,
   `imu-diagnostic-review.json`, and final preservation/closeout records.

Use the older clock publication and wheel repair reports when needed for
specific evidence. Do not restart superseded geometry-first or initial
instrumentation assignments.

## Current evidence

- Clock-only explicit loopback UDP is an effective intervention: two disarmed
  diagnostic windows complete, with no clock SHM transport threads and
  loopback-only DDS endpoints. The original-policy reversal also completes,
  so the comparison does not establish a universal cure.
- The latest aid-off stationary control fails before its window. Two aided
  windows pass, but that incomplete set and their older helper identities
  cannot authorize motion.
- A read-only probe locates 332–334 ms inside installed IMU bridge publication
  while native IMU and ROS clock advance. The identified publishing thread
  sleeps at a futex. Its mutex owner is unproven.
- A separate aid-off diagnostic fails estimator processing age without a long
  clock/IMU publication span. The IMU transport proposal may not fix every cause.
- The IMU loopback XML is schema-checked and prepared, but has never run.
  Final targeted checks reported 11 passing tests. Verify source identities
  before reusing those results.

## Phase 1: evaluate the prepared IMU transport intervention

Begin only when the user approves Phase 1. This approval extends the selected
same-backend loopback UDP policy to the IMU process for disarmed diagnostics.
It is not a backend replacement or production-policy change.

Before runtime, snapshot current dirty tracked/untracked source, vendor state,
relevant original estimator logs and prior artifact identities. Verify the
prepared script's hashes and that none of its proposed trial outputs already
exist. Investigate drift instead of bypassing an assertion or overwriting files.

Run the prepared two serial 15-second disarmed IMU-profile attempts and the
original-IMU-policy reversal. Keep clock on its existing tested profile. Use the
prepared script after inspecting it; do not rebuild the protocol from memory.

Verify actual clock and IMU executable/library/XML/environment identities.
For intervened participants require no SHM transport threads and DDS sockets
bound only to 127.0.0.1. An ineffective intervention is not a valid comparison.
Audit native acquisition, publication spans, ROS receipts and estimator latches
against the first failure. Mark spans returning after latch explicitly.
Preserve complete startup and failed recordings as well as collection windows.

Deliver: all attempt results, transport validity, before/after measurements,
remaining failure stages, and a concrete Phase 2 recommendation. Update the
handoff and restore original logs/container state. **Pause the goal for user
review after this phase; do not mark it complete.**

## Phase 2: repair and qualify stationary delivery

Resume after the user reviews Phase 1 and approves the stated Phase 2 scope.
If the comparison is inconclusive or still fails, identify the earliest failing
stage and test a bounded hypothesis. A different backend, global transport
policy, model/estimator architecture or broader participant scope requires a
concrete proposal and separate approval. Previously approved wheel/clock work
does not need approval again.

Implement the selected repair as a test-only opt-in. If IMU participant setup is
needed in the strict wheel runner, add explicit support and bind its executable,
library, XML and procedure identity into scoring and motion prerequisites.
The runner currently has no IMU-profile motion option; do not bypass its guard
or substitute a diagnostic report for qualification.

Declare each trial batch and its evaluation rules before running it. Preserve
failures; do not repeat runs merely to obtain a passing subset. Reproduce and
investigate the separate aid-off receipt/startup failure as needed.

Run relevant code/configuration checks, then fresh full stationary prerequisites:
one aid-off control and two aided runs on the exact final configuration, using
the original scorer and all original limits. Report repeatability coverage and
its limits. A subsequent relevant source/configuration change requires fresh
qualification; old passes cannot be carried forward.

Deliver: a concrete repair diff, all complete qualification results, configuration
identities, remaining limitations and a first-lane readiness decision. **Pause
for review before Phase 3.** If prerequisites fail, report that plainly and keep
the goal incomplete.

## Phase 3: validate the original first lane and close out

After review, use the existing conditional first-lane authorization only when
all fresh prerequisites pass. Run the original first lane with unchanged route,
geometry, selector/gateway contracts and scorer. Investigate failures within
approved scope; a relevant change requires repeating its prerequisites.

No isolated turns, full route, default adoption or Components E/F/G are part of
this goal. A first-lane PASS supports only its documented scope.

On success, record the exact supported acceptance and remaining limits. On a
remaining blocker, leave a restartable handoff with the first failing stage,
all evidence, concrete next decision and goal status. Do not call a blocker
a completed repair.

## Execution and preservation rules

- Use the existing Jazzy/Harmonic container `thirsty_easley`; verify its identity
  against the handoff. The last closeout restored it stopped. Record its actual
  entry state and restore that state at each review/closeout.
- Container checkout is `/workspaces/Payload26_27`; ROS workspace is `Rover/`.
  Source `/opt/ros/jazzy/setup.bash` and the main workspace setup. Do not source
  the isolated bridge overlay globally.
- Trials are serial: domain 219, unique Gazebo partitions and original seed,
  scans and opt-in 1,000 Hz validation profile. No compiler, replay or test suite
  runs concurrently with Gazebo. Use one agent for runtime and shared writes.
- Preserve the 150 ms age limit, 256-sample cap, timestamps, ordering checks,
  existing queue depths, IMU QoS, estimator/selector guards and stopping limits.
  Do not restamp, pace sensors, inject truth or substitute output velocity.
- Preserve dirty tracked/untracked files, vendor modifications and every prior
  failed recording. Never reset/clean the checkout, overwrite a trial directory,
  or silently reuse superseded binaries. Use isolated builds where needed.
- Save each trial's generated estimator logs before restoring the original
  candidate logs. At closeout verify original vendor logs and prior artifact
  hashes, plus only declared source changes.
- Use bounded experiments, not an open-ended search for a passing window. Agree
  on an additional investigation batch when the approved scope is exhausted.
- Give concise progress updates and measured milestone reports. Keep repository
  state and the handoff current across context compaction or a usage limit.

## Starting prompt for a new session

Paste this into a fresh Codex session with this repository open. Sending this
prompt is the approval for Phase 1; it does not approve later phases:

```text
/goal Resolve Navigation Component D clock/IMU delivery failures and validate
the original first lane, following
docs/rover_docs/navigation_component_d_delivery_goal.md.

Read that goal brief and its referenced handoff/evidence first. I approve
Phase 1 only: the prepared disarmed IMU-only loopback UDP profile comparison,
with the same backend and the existing clock profile. Do not ask again for
this approval or the earlier wheel/clock approvals.

Execute the full Phase 1 batch, audit actual transports and failure-aligned
measurements, preserve all evidence, and update the handoff. Then explicitly
pause the goal for my review before Phase 2. Keep the overall goal incomplete
until its stated completion criteria pass. Proceed with authorized work;
ask only for a new scope decision or a genuinely missing prerequisite.
```
