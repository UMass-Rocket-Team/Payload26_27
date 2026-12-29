# Component D — simulated navigation prototype

**Current checkpoint, December 28, 2026.** The [feedback and repeatability report](navigation_component_d_feedback_report.md)
records the disarmed timing comparison and fresh qualifications. The
latest lane stayed inside the feedback limit but Nav2 aborted near the
goal. All three full scores failed. Component D remains partial. See
the [current handoff](navigation_component_d_clock_delivery_handoff.md)
for the proposed controller change. Paused before further driving.

**Earlier checkpoint, December 28.** The [execution report](navigation_component_d_prototype_report.md)
records a first lane passing all three scores and a confirmation that
finished and stopped, then failed the feedback freshness guard. Both
drives used the same paced Gazebo setup. Paused for review.

**Earlier execution checkpoint, December 28.** The two changes below were approved
and tested. The three stationary runs passed. The first lane stopped on
a 7 ms lead and did not qualify for a confirmation. See the
[execution report](navigation_component_d_prototype_report.md) before
using this historical plan. Paused for review.

December 28, 2026. Prioritize a working, repeatable prototype in the flat
Gazebo fixture. Keep D partial against the original criteria. Defer the
point-by-point LiDAR investigation and retain its findings for later.
This is a proposed test plan for the existing goal chat. The message at
the end specifies the new scope when sent.

## Start with the closest working configuration

Read the [lane repair report](navigation_component_d_lane_repair_report.md),
[current checkpoint](navigation_component_d_clock_delivery_handoff.md)
and [filter investigation](navigation_component_d_filter_trace.md).
Use the **J** run from the lane report as the baseline. Its original
FollowPath succeeded, the physical endpoint error was 38.827 mm and
both late-stop checks passed. Its tracker timed out waiting for continuous
stopped feedback. Both full scores failed. The later M and Y runs stopped
on a two-tick command lead before they reached the target.

J is `Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-repeat-scan/`.
Use its `first-lane-command.json` as a template, the existing R/v4 estimator,
distributed drive, four participant profiles and the selector experiment.
Use fresh output paths and a new isolated overlay for any new changes.

## Why try 15 mm/s

I screened J's saved `first-lane/stop_checks.json` for the first continuous
200 ms dwell using both ROS and monotonic receipt time, the original angular
limit and a candidate **15 mm/s** estimated 3D speed limit. The first
qualifying interval spans 34.000–34.273 s. Its four estimated speeds were
8.170, 10.297, 13.837 and 7.007 mm/s. The original 10 mm/s check reset
the dwell. The 274 matching physics positions were identical, and the
last nonzero downstream command preceded the interval at 32.838 s.
The estimated endpoint error at 34.273 s was 31.525 mm with 1.99° heading
error, within the original 50 mm and 5° bounds. The original tracker
fault came later at 35.340 s.

This is a screen of recorded samples, with no simulated change to the
controller or claim of a passing lane. A larger threshold applied to
Nav2 itself could make it declare success while still moving. Leave the
Nav2 goal checker, initial readiness, handover, authority, cancellation
and fault checks at their original settings.

## Prototype changes and acceptance

1. Implement the [two-tick selector proposal](navigation_component_d_lane_repair_report.md#review-decision)
   as an isolated opt-in. Only otherwise eligible, armed, bound nonzero
   track commands exactly 1 or 2 ms ahead may wait. Preserve the single
   pending slot, original receipt and payload, actual local confirmation,
   strict elapsed time below 2 ms, full release checks and stop paths.
   Replay M and Y and test the isolated sink, including late or missing
   clock updates, three ticks, revocation and conflicts.
2. Add a separate **15 mm/s estimated speed limit only for the tracker's
   post-success final FollowPath settling check** in the single-lane
   prototype. Require successful action and acknowledged terminal stop,
   fresh feedback, original 200 ms dwell on both clocks, original angular
   and pose checks and original deadlines. Require the dwell to start
   after the stop request. Keep the original 10 mm/s threshold for all
   other paths. Test that a speed excursion, missing evidence or fault
   cannot result in completion. Keep the prototype disabled by default.
3. Bind the exact settings, overlay, source, binary and procedure into
   the qualification identity. Run regressions and the fresh full aid-off
   control and two aided stationary windows. Verify live identities,
   transports, lifecycle and authority before the original 2.4 m lane.
   Keep the existing 37 s action and 3 s settling deadlines.
4. Score the entire new recording with both original scorers. Also report
   a separate prototype result. Require successful tracking, verified stop,
   input fidelity and authority, the original physical endpoint, heading
   and path limits, and the original physical late-stop checks. Check
   physical rest offline over the actual accepted dwell using the original
   10 mm/s and 0.03 rad/s bounds. Require zero selected and downstream
   commands during the dwell and the full original estimated late-stop
   gate. Retain any original failure and state exactly which check differs.
   Use simulator truth only for offline scoring.
5. After a passing prototype lane, run a second fresh trial on the same
   configuration to check repeatability. Record every outcome. If either
   fails, investigate that failure before trying another change. Report
   the exact launch and test commands for reuse. A repeatable lane is a
   straight-line prototype. Turns and the obstacle-free route still need
   their own validation before claiming route navigation.

Use the existing container and preservation procedure from the current
handoff. Keep the dirty checkout and every recording. Run serially with
fresh partitions. Stop each failed attempt on the original guards. Restore
candidate logs and container state. Keep the project moving by reporting
the first concrete blocker that would require a wider change.

## Message for the existing goal chat

```text
Resume the goal with the prototype plan in
docs/rover_docs/navigation_component_d_prototype.md.

I authorize the two-tick selector experiment and the isolated 15 mm/s
post-success final settling experiment described there. Prioritize a
working, repeatable simulated lane. Defer further LiDAR root-cause work.
Use J and R/v4 as the starting point. Preserve the original scores.

Proceed through tests, fresh stationary qualification and the original
first lane, then one confirmation run if it passes. Stop on guard faults.
Keep the original physical accuracy and stopping checks. Report the
prototype result and any remaining limitations separately.

Pause for review before turns or if another policy change is needed.
Keep production defaults and the other authority paths unchanged.
```
