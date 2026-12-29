# Component D — continue until the first lane passes

**Current checkpoint, December 28, 2026.** The [feedback and repeatability report](navigation_component_d_feedback_report.md)
records the disarmed timing comparison and fresh qualifications. The
latest lane stayed inside the feedback limit but Nav2 aborted near the
goal. All three full scores failed. Component D remains partial. See
the [current handoff](navigation_component_d_clock_delivery_handoff.md)
for the proposed controller change. Paused before further driving.

**Earlier checkpoint, December 28.** The [first lane passed all scores](navigation_component_d_prototype_report.md)
and the confirmation reached the target and stopped. Its subsequent
feedback gap tripped the freshness guard and failed all three full scores.
See the [current handoff](navigation_component_d_clock_delivery_handoff.md)
before resuming. Pause before further driving. D remains partial.

**Earlier prototype checkpoint.** The approved
J-based R/v4 prototype passed fresh stationary qualification but the
first lane stopped at 0.938 m after a 7 ms lead. All three scores failed.
The second drive was conditional on a pass and did not run. The
[prototype report](navigation_component_d_prototype_report.md) contains
the measurements, exact commands and pending decision. The earlier
resume message below is historical. Defer further LiDAR investigation.

**Earlier December 28 checkpoint.** The continuous repair
authorization below reached a selector policy boundary. Read the
[current handoff](navigation_component_d_clock_delivery_handoff.md)
and [full repair report](navigation_component_d_lane_repair_report.md)
before any new work. The historical resume message below does not
authorize wider timing eligibility or another unchanged lane.

The [full filter trace](navigation_component_d_filter_trace.md) now
separates prediction, scan and rest corrections for M and Y. The scan
updates changed tilt and pitch gyro bias even while the physical rover
remained level. In Y the next prediction after the first post-travel
rest update crossed the speed limit. All three gyro gap reconstructions
reproduced the late outcome on both recordings. See the report for
point-level evidence and reconstruction limits.

The earlier [stop and restart replay](navigation_component_d_rest_velocity.md)
reduced drift in a simplified model. A separate check starting from actual
incoming velocities left 50 above-limit results across 147 rest updates.
Keep tilt compensation. Missing gyro samples limit the saved-data evidence.

The [offline gravity and rest experiment](navigation_component_d_rest_evidence.md)
compares acceleration magnitude, raw scan repeats, the recorded rest
decisions and heading-only integration. Magnitude alone mistook every
steady cruise window for quiet motion. A local measured gravity vector
was then tested in the [measured baseline replay](navigation_component_d_gravity_baseline.md).
Relearning stopped drift from a changed constant tilt but left the
accumulated velocity error. The remaining acceleration logged after
Y's rest correction predicted the next speed-limit crossing. Neither
experiment changed runtime behavior or approval boundaries.

Use this in the existing paused goal chat. The user's message at the end
authorizes the work when sent. It supersedes the earlier single-attempt
and offline-only boundaries for this repair. The goal is a working fix
verified on the original first lane. Component D still needs turn and route
validation after that.

## Start from the failed lane

Read the [latest handoff](navigation_component_d_clock_delivery_handoff.md),
[lane report](navigation_component_d_selector_lane_report.md),
[stationary qualification](navigation_component_d_selector_timing_report.md)
and [goal brief](navigation_component_d_delivery_goal.md). Use the latest
recording and its exact configuration as the baseline.

- Failed lane: `Rover/artifacts/navigation/d-selector-first-lane-20261226T165144049214056Z/`.
  Inspect `first-lane/`, `review-lane.py`, `preflight.json`, `first-lane-command.json`
  and both full scores. The selector released one early command correctly.
  All 36,930 IMUs matched. The controller continued beyond the target
  until the 37 s deadline. Both late-stop checks passed.
- Qualified setup: `Rover/artifacts/navigation/d-selector-timing-20261226T014441699576759Z/`.
  Use the v2 selector overlay, `--experimental-track-clock-wait`, the four
  participant profiles and original estimator as the starting configuration.
- At 27.728 s the estimated position was 3.128 mm from the target. Estimated
  lateral speed was 13.236 mm/s while physical lateral speed was below
  0.001 mm/s. All 41 pose samples within tolerance exceeded the 10 mm/s
  planar speed limit. The exact controller inputs are unknown.
- In `wheel-aid.csv` all five updates in the pose window were qualified
  forward observations. The first changed filter y velocity from
  0.013237 to 0.013246 m/s. The error already existed. The forward update
  directly observes one axis, while qualified rest observes three.
  Inspect the actual candidate source and
  `Rover/patches/point_lio/0004-add-opt-in-wheel-velocity-measurement.patch`.
  The three generated estimator text logs are empty. Use the available
  journals and identify missing internal state explicitly.

## Diagnose, repair and verify

1. Reconstruct the velocity buildup against matched odometry, attitude,
   IMU, scan registration, wheel evidence and physical motion. Check
   coordinate frames, lever arms, timestamps and the exact stop predicate.
   Reconstruct the controller's view where possible. Distinguish the first
   source of the discrepancy from the reason it persisted near the goal.
2. Where evidence is missing, add minimal read-only instrumentation in an
   isolated build or fixture. Prefer offline replay and synthetic tests.
   If needed, trace the exact pose, twist, thresholds and return value at
   the goal checker, plus estimator propagation and correction states.
   Keep diagnostic identities separate from qualification. Use the original
   first lane for moving diagnostics only after the prerequisites below.
3. Implement the smallest evidence-supported, default-off repair within
   the existing estimator or tracking design. Test it against the failed
   condition and independent cases including actual lateral motion, slip,
   turning, stale or missing evidence, and transition into and out of rest.
   A forward measurement alone cannot establish zero lateral velocity.
   Preserve the original stopped-speed and pose checks. Avoid clamping
   output, inventing rest, using command intent as a measurement or feeding
   simulator truth into runtime. Keep the existing gateway and selector
   safety contracts, profiles, geometry, timestamps and numerical limits.
4. Run relevant regressions and bind the exact new binary, source,
   configuration, overlay and procedure into the qualification checks.
   After any relevant change, freshly pass one full aid-off control and
   two aided stationary windows on the exact setup before motion. Recheck
   the current identities, live transport, lifecycle, freshness and authority
   before each lane. Use the previous preflight and runner as templates,
   with new paths and explicit verification of any changed identities.
5. Run the original first lane and score the entire recording with both
   scorers. Stop motion on any guard or readiness failure. Preserve the
   failure, investigate its earliest cause and continue with a targeted
   correction or a distinct diagnostic. Declare each attempt and its
   hypothesis in advance. Avoid unchanged retries to find a passing run.
   Requalify after relevant changes. Continue through these steps without
   pausing for routine progress reviews.

The repair is verified when the original 2.4 m lane completes within its
37 s deadline, both full scorers pass, and the evidence shows the rover
reached the goal and stopped with valid feedback and command authority.
Report the before/after velocity and goal evidence, all attempts and
remaining uncertainty. Pause for review before turns. Ask for a decision
only for a concrete blocker or a change outside the approved scope, such
as new architecture, safety policy, transport changes or production defaults.

Use the existing Jazzy container `thirsty_easley` and
`/workspaces/Payload26_27/Rover`. Follow the latest handoff for the
container identity and setup. Keep trials serial, domain 219, seed 42,
unique Gazebo partitions and the original sensor settings. Preserve the
dirty checkout, vendor state, original logs and every prior recording.
Use fresh artifact roots, capture generated logs per trial, restore the
original logs and container entry state, and update the handoff as work
progresses. Keep the goal incomplete while any required gate is unmet.

## Message for the paused agent

```text
Resume the existing goal and follow
docs/rover_docs/navigation_component_d_lane_repair_handoff.md.

I authorize continuous work through diagnosis, isolated instrumentation,
an evidence-supported opt-in fix, regression tests, fresh stationary
qualification and original first-lane attempts as needed to verify the fix.
This supersedes my previous single-attempt and offline-only limits.

Keep working through failures. Stop each failed run, preserve it, identify
the cause and make a targeted correction or run a distinct diagnostic.
Do not repeat unchanged attempts to get a pass. Requalify after relevant
changes and enforce all original guards before and during motion.

Report progress without pausing at routine checkpoints. Pause when both
full lane scorers pass or when a concrete blocker or scope change needs
my decision. No turns, full route, default changes or E/F/G in this scope.
```
