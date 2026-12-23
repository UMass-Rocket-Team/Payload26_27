# Navigation D: distributed-contact full-route gate

December 23, 2026. **FAIL. D remains PARTIAL / not accepted.** The first
FollowPath aborted with “Failed to make progress” before any Spin. The rover
reached the first lane's endpoint, but canonical stopped-velocity feedback
remained above the existing threshold. The [isolated left/right pivot passes](navigation_component_d_distributed_drive_report.md)
remain valid at their limited scope.

Subsequent [velocity cause investigation](navigation_component_d_velocity_cause_report.md)
traces the persistent bias to filter gravity projection through erroneous tilt,
including a complete-input counterexample. It proposes an opt-in wheel-aided
low-speed filter update; that update is not implemented or accepted. This
report and the failed full-route recording remain unchanged as historical evidence.

The user authorized this route gate after reviewing the proposed next step.
This checkpoint runs that gate, diagnoses its retained failure offline, and
stops for review. It changes no localization, navigation implementation,
thresholds, limits, defaults, perception behavior or model parameters.

## Execution and result

New test-only entrypoint `Rover/tests/navigation/run_distributed_authority_route.py`
reuses the pivot fixture's profile selection, recording, twelve-interface
inspection and bounded disarmed startup dwell. It calls the original
`SimRig.prepare()` and asserts the tracker is exactly `SegmentTracker`;
`PivotTracker` is never instantiated. It runs the original approved three-lane
route through actual Nav2, the selector, gateway, drivetrain and canonical
localization. The route budget remains 150 wall seconds; individual action
deadlines, the 3 s settle bound and all guards are unchanged. There are no
automatic retries or rearming after a fault.

One serial trial, `route-1`, ran with:

- `experimental_distributed_drive:=true`, symmetric drive false and motor
  response off; stock sensor settings, including the 100 Hz IMU.
- ROS domain 219, a unique Gazebo partition, seed 42 and the existing headless
  flat-floor fixture. The map is synthetic known-free space, not perception.
- Original rclpy lifecycle clients with acknowledged transitions and clean
  shutdown. All twelve wheel velocity interfaces were claimed. Ownership
  checks verified one selector publisher, one downstream gateway publisher,
  and canonical `/odom` owned by `rover_body_odometry`.

Only the first FollowPath was dispatched. Nav2's log says “Failed to make
progress”; its result is ABORTED (status 6), error code 105. The original
tracker latches FAULT with “action rejected, aborted or unsuccessful.” No
FollowPath succeeded, no Spin ran, and no later route segment began. The
authority scorer records no armed authority fault; action termination/revoke
disarmed the selector. Stopped confirmation remained false.

The reference-to-fault interval is 20.155 simulation seconds. Complete startup,
motion, fault and teardown recordings are retained. The failure is not
relabelled as a passing first-lane test or a passing partial route.

## Measurements and stopped-feedback diagnosis

| Measurement | Result |
| --- | --- |
| Estimated first-lane endpoint error near fault | 0.002545 m |
| Offline actual first-lane endpoint error at fault | 0.005915 m |
| Estimated heading error near fault | 0.006987 rad, about 0.400° |
| Executed straight cross-track P95 / max | 0.000780 / 0.000858 m |
| Whole-recording localization XY disagreement P95 / max | 0.009092 / 0.016049 m |
| Offline final **mission** endpoint | Not evaluated: route incomplete |

The localization comparison uses the existing scorer's one initial SE(2)
alignment and interpolation across native gaps no larger than 100 ms. Its
362 paired samples cover this recording only. Executed straight cross-track
uses 1,262 native samples; it is not evidence for the unexecuted route.

Both estimated first-lane position and heading are inside the unchanged
5 cm / 5° bounds. The configured Nav2 StoppedGoalChecker also requires
translation <=0.01 m/s and rotation <=0.03 rad/s. The unchanged progress
checker requires 5 cm of movement within 3 s.

During 30.5–32.9 s, before the abort, all 26 canonical samples have linear
norm above 0.01 m/s (range 0.020622–0.038221 m/s); even their minimum planar
speed is 0.014963 m/s. Actual full linear speed peaks at 0.012327 m/s in that
window, so the audit does **not** call the entire approach interval stopped.
The endpoint and erroneous velocity evidence are consistent with the stopped
goal check preventing success while progress near the goal expires. No
goal-checker return trace or estimator-internal cause is claimed.

The gateway first commands sustained zero at 32.994 s after the abort.
During **33.244–34.4 s**, all 13 canonical samples still report linear speed
**0.031727–0.032040 m/s**. Across all 73 native intervals in that same window,
actual full linear and angular speeds are **zero**. This observation lasts
longer than the unchanged 0.2 s dwell and reproduces the stopped-feedback
disagreement without using truth as runtime input. It does not turn the
already latched FAULT into a success.

All 362 same-stamp enriched upstream and canonical linear vectors match
exactly for this identity-mounted model. That places the observed bias
upstream of D's command selector and guards; it does not identify why the
estimator velocity state disagrees with physical motion. This is consistent
with the [earlier stopped-feedback investigation](navigation_component_d_investigation.md),
now reproduced after the contact-model change. The first lane did not test
whether the distributed model's pivot improvement survives a route transition.

No stopped threshold or progress-checker setting was relaxed. No wheel/truth
feedback substitution, covariance/IMU tuning, clock-policy change, acceleration
smoother or runtime contact observer was added. Startup timestamp warnings
remain in the logs; no armed future-stamp rejection was recorded in this run.
That separate availability issue and lifecycle intermittency remain unresolved.

## Verification, evidence and restart

The new wrapper compiles, `git diff --check` passes, and the actual route gate
above fails. Existing runtime sources/configuration are unchanged in this
checkpoint. The prior 278-case regression and four-package build belong to
the preceding model checkpoint; they were not rerun or counted as new tests.
No dependencies or container images were installed/modified.

Ignored local artifact root (not present in a clean clone):
`Rover/artifacts/navigation/d-distributed-route-20261223T053510116917Z/`.
Initial branch `navigation`, HEAD `dc5df0b`. `initial-*`, `before/` and
`initial-manifest.json` retain the existing dirty work and 27 affected files.
Only the two existing handoff/pivot reports receive continuation notes; all
other initially inventoried files remain unchanged. No commits, resets,
cleanup or deletion of previous artifacts were performed.

`route-1/` retains its source/configuration manifest and copies, actual model
and effective controller YAML, interface/ownership/lifecycle records, original
command lines, every canonical/upstream/IMU/joint/native sample, action results,
state changes, requests, stop checks and process cleanup. Additional evidence:
`route-1.log`, `route-1/offline-score.json`, `route-1-score.log`,
`audit_feedback.py`, `feedback-audit.json`, `feedback-audit.log`, `versions.txt`,
final source hashes/copies, preservation check and process/container audit.
Truth is recorder-only; both scorers run after trial cleanup. The initially
stopped container is restored to stopped, with no surviving trial actors.

Reproduce serially in the sourced Jazzy container from `Rover/`, with a new
output path and no concurrent command sources:

```bash
python3 tests/navigation/run_distributed_authority_route.py --output NEW-ROUTE
# Score after the runner exits, including when it exits nonzero:
python3 tests/navigation/score_authority_sim.py NEW-ROUTE
```

This attempt is expected to fail under the measured feedback conditions;
repetition cannot guarantee the same estimator/timing trajectory. Preserve
each complete failed run. The artifact-local `audit_feedback.py` records the
specific diagnostic windows above, not a replacement whole-route scorer.

The next bounded remediation target is **upstream stopped-velocity feedback**:
trace its estimator state/publication against native motion offline and the
canonical adapter, then propose a source-level correction with regression
evidence. Changing localization behavior or a feedback contract still needs
review under the handoff. Do not bypass it by loosening the stopped threshold
or replacing canonical feedback. Default adoption, full D acceptance, physical
fault/crash stopping, repeatability, perception integration and E/F/G remain
outside this checkpoint.
