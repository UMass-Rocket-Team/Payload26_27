# Navigation D lateral velocity repair and first-lane validation

December 26, 2026, Eastern time. See the
[repair scope](navigation_component_d_lane_repair_handoff.md) and the
[previous failed lane](navigation_component_d_selector_lane_report.md).

**Incomplete and paused.** Seven declared launches produced two
pre-motion failures, three Nav2 successes with failed tracker stops and
two authority stops. Neither complete scorer passed any lane. The latest
decision concerns selector eligibility. R/v5 also has an unresolved
late-speed excursion. No turns or subsequent components were attempted.

| Key | Evidence |
| --- | --- |
| [L](../../Rover/artifacts/navigation/d-selector-first-lane-20261226T165144049214056Z/) | Original failed lane, full traces, pinned command and both scores |
| [S](../../Rover/artifacts/navigation/d-selector-timing-20261226T014441699576759Z/) | Qualified v2 selector overlay and four participant profiles |
| [R](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z/) | Reconstruction, candidate source and builds, tests, interrupted stationary batch |
| [Q](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-qualified/) | Revised teardown, retained control with incomplete process audit |
| [F](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-audit/) | Revised process audit and controller configuration timeout |
| [U](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-readiness/) | Read-only lifecycle precondition and fresh qualification |
| [V](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-query/) | Independent lifecycle query and fresh qualification |
| [K](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-balance/) | Qualified-rest force balance on R/v3 |
| [J](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-repeat-scan/) | Exact registration and quiet IMU on R/v4 |
| [M](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-map-ci/) | Correlated static scan update on R/v5 |
| [Y](../../Rover/artifacts/navigation/d-lane-repair-20261226T174457871537613Z-dispatch/) | R/v5 and read-only selector clock dispatch diagnostic |

## Reconstructing the failure

The previous selector released its only early track command correctly.
All 36,930 native IMUs matched the estimator reception and filter callback
journals. The action exceeded 37 steady seconds after the rover passed the
target and curved away. Both late-stop checks passed. Neither scorer
accepted the lane.

R/`reconstruct.py` aligns the IMU, wheel, matched TF and odometry, upstream
twist, attitude and simulator journals by acquisition time. The fixed
IMU-to-body transform is identity with zero lever arm. LiDAR translation
in IMU coordinates is (0.075, 0, 0.0825) m with identity rotation. The
registration transforms the LiDAR displacement to the body origin and
projects it into the end body frame. Physical velocity uses a centered
difference of simulator positions over 2 ms at the closest 1 ms tick
(within 1 ns). Truth is used exclusively offline.

| ROS interval in L | Estimated body y velocity change | Approximate roll contribution | Integrated native IMU y acceleration |
| --- | ---: | ---: | ---: |
| 26.182–26.546 s | +1.843 mm/s | +0.501 mm/s | +0.027 mm/s |
| 26.546–26.910 s | +7.564 mm/s | +6.256 mm/s | <0.001 mm/s |
| 26.910–27.728 s | +3.854 mm/s | +17.331 mm/s | <0.001 mm/s |

Estimated roll reached about −0.00236 rad at 26.819 s while physical roll
was near zero. The table estimates gravity leakage by trapezoidal integration
of −9.81 times the published roll error. It is a first-order diagnostic.
The increasing roll discrepancy was visible during deceleration, before
any qualified forward correction. Roll error can explain much of the
early growth. Later the projection alone overpredicts the change. Bias,
gravity, scan corrections and the full internal propagation history cannot
be separated from these journals. The three generated estimator text logs
are empty. The independent harness IMU topic capture also has gaps. We used
native acceleration and counted missing gyro samples separately.

The evidence for persistence is stronger. The five qualified forward
updates constrained body x alone. At 27.728 s the filter y velocity
changed from 13.237 to 13.246 mm/s. The canonical and upstream linear
vectors matched. Physical lateral velocity was effectively zero.
R/`clouds.py` and `scans.cpp` replayed the original independent registration
on the saved raw clouds. All 116 registration events during tracking matched
the logged validity and speed norm. At the five forward updates the largest
absolute signed lateral observation was below 0.000001 m/s. The last
teardown pair ended at 48.728 s after the final recorded cloud at 48.546 s
and could not be replayed. No missing cloud was synthesized.

The installed Jazzy StoppedGoalChecker was initialized offline with the
recorded controller YAML. It checked the original non-stateful 5 cm and
5° pose bounds, 0.01 m/s planar speed and 0.03 rad/s yaw rate. All 347
reconstructed tracking samples failed, including 41 in the pose bounds.
An offline sensitivity test changing only the lateral input to zero
changed 20 results to success. This isolates the effect of lateral speed
on these samples. Controller-cycle transforms, internal velocity history
and exact live predicate calls were not logged. See R/`baseline/` for input,
thresholds and decisions. No synthetic velocity enters runtime.

## Isolated candidate

The [optional patches](../../Rover/patches/point_lio/optional/README.md)
apply to a fresh copy of the previous eight-patch source. The normal patch
helper and vendor checkout are unchanged. R/`changes.json` and
R/`v2/source.json` record the exact delta. A separate application of both
patches reproduced the source tree. The new Point-LIO executable SHA-256 is
`a65206cfd443b67ae26eeee71e7ea6711a9b1c98e5e04c7c1baa338c21a5fee5`.

- 0009 adds the **signed scan-derived y velocity** as the second row of
  the existing covariance intersection update when built with
  `ROVER_SCAN_LATERAL=ON` and wheel aid enabled. The x observation remains
  the wheel speed. Existing geometry, dwell, age, alignment, slip, speed
  and transition vetoes all apply. Both gyro and wheel yaw rates must
  also be within the existing quiet-rotation bound. Rest still requires
  its original independent evidence. Vertical motion is never inferred
  from a forward observation. No output clamp or command-derived motion
  is used.
- The scan measures interval-average displacement in the end body frame.
  This approximates endpoint velocity for qualified slow travel. It can
  miss changes within the interval. The existing uncertainty floor and
  covariance treatment have only been exercised in this simulation.
- The first unit build exposed an unsupported test vector accessor. The
  corrected test uses `std::hypot`. In the first runtime suite a short-lived
  fixture hung until SIGINT and the 25-iteration stress test exceeded its
  timeout. Cancellation can race executor startup. 0010 waits for exit and
  renews cancellation during teardown only. The operating spin loop stays
  unchanged. R/v1 is retained and never drove.
- R/v2 passed 49 C++ tests across six suites and 25 immediate teardown
  iterations. Cases include the L approach with synthetic covariance,
  signed nonzero lateral motion, slipping, turning, stale and missing
  evidence, and rest transitions. Navigation tests passed 140 cases
  before the harness correction and 143 afterward. The latter logged
  three dependency deprecation warnings.

## Interrupted batch and procedure correction

Both complete R stationary windows passed both numerical scores. The
control also passed its audit. Aided-1 had a failed teardown revoke
(`expired or future control request`), no received status publication
and a failed audit. No arm or action request occurred. The batch stopped
before aided-2. R is excluded from the new qualification.

The recorder saved synchronously before revoke. After the window, the
first selected callback came 255.45 ms later, while selector zero output
continued. The request budget is 250 ms. The log lacks the exact rejected
request stamp, so the stale-clock explanation remains an inference.
The disarmed fixture now explicitly checks status again at the window end
and completes the revoke exchange before its blocking snapshot. The
launcher treats lifecycle or revoke cleanup failures as collection failures.
The selector, gateway, timestamps, thresholds and motion sequence are
unchanged. Q additionally requires the two disarmed status replies, a
successful revoke, clean cleanup and zero outputs. Q/`procedure-changes.json`
identifies the two runner changes.

Q/control confirmed disarmed status twice and acknowledged revoke. The
original scorer passed, but the qualified scorer correctly failed because
`intake-process-audit.json` was empty. There were 18 external Point-LIO
network snapshots. A missing thread file could previously discard the
whole process record silently. The original exception was not recorded,
so its exact cause is unknown. No further trial ran in Q.

The revised collector reads names and wait channels from one task list,
retains transient disappearance errors, and requires a complete snapshot
within three enumerations of that process. Other matched-process errors
now fail explicitly. The end status query follows the process audits,
before revoke. No changes affect estimator operation, readiness, stamp
creation or the original numerical scorer. All 144 navigation tests passed,
including transient and persistent thread disappearance. F records the
complete procedure hash history and starts again with an aid-off control.

## First declared lane launch, F

F passed the control and both aided stationary windows with both scorers.
All 27,298 native samples matched. The aided runs applied 34/34 and 33/33
rest observations. All three teardown revokes were acknowledged. The
independent scorer check and preflight passed. The new lane hypothesis
was that measured lateral velocity could resolve the approach discrepancy.

All four live transport checks passed. The controller logged successful
plugin configuration, then reported that its change_state response could
not be sent and the client would receive no reply. The unchanged 15 s
guard expired. A read-only query found the controller inactive. This
matches the [prior intermittent reply failure](navigation_component_d_investigation.md).
The physical cause of the failed reply handshake is unknown. Cleanup
also failed to deactivate the unconfigured behavior server. Revoke
succeeded. No transition was retried, no arm or action was requested,
and all 674 selected and 698 downstream commands were zero.
Both scorers returned FAIL on the preserved trial without a validation
window. See F/`first-lane/lifecycle_trace.json`, `controller_server.log`,
`cleanup.json`, `original-score.json` and `qualified-score.json`.

U adds a read-only GetState round trip while disarmed immediately before
each initial configuration. It requires unconfigured state and a ready
ChangeState service within the original 10 s discovery budget. The same
0.2 s discovery interval, one mutation and 15 s acknowledgment guard
remain. GetState cannot prove the other service's reply path or authorize
progress after a lost reply. The fixture tests cover unexpected state and
negative mutation acknowledgment. All 147 navigation tests passed.

## Second declared lane launch, U

The U stationary set passed both scorers, with 26,634 matched IMUs
and 32/32 and 33/33 applied rest observations. All four transports passed.
The controller's read-only GetState request was sent 1.014 ms after
the probe started. The server logged the same response-send timeout for
GetState. The guard stopped the trial before the configure mutation.
The independent query returned unconfigured for both servers. Cleanup
could not deactivate the unconfigured behavior server. No authority
was armed, no path was requested, and both lane scores failed without a
validation window. See U/`first-lane/lifecycle-readiness.jsonl` and
U/`first-lane/lifecycle_trace.json`.

V uses the existing independent `ros2 lifecycle get` diagnostic as a
precondition, retaining the same ROS domain and discovery policy. A
successful exit, unconfigured state, service readiness and the original
one-shot ChangeState acknowledgment are all required. The read consumes
the existing discovery budget. No extra sleep or retry was introduced.
All 148 navigation tests passed, including a nonzero query exit with
otherwise correct text.

## Third declared lane launch, V

The fresh stationary set passed. All 26,393 native IMUs matched and the
aided windows each applied 32/32 rest observations. The largest observed
ROS and steady callback ages were 58 and 57.429 ms, with peak queue 57.
The four live transport checks passed. Both independent lifecycle reads
returned unconfigured within budget and all mutations were acknowledged.

Nav2 reached the goal in about 20.05 steady seconds. The tracker failed its
separate 3 s stop guard. **Both full scores failed.** There were 393 track
receipts, 392 forwards and no early command. All 24,849 native IMUs matched.
Physical endpoint error was 3.397 mm and heading error 0.02566 rad. The
4,168 late physical samples were stopped. All 46 late estimator samples
exceeded 10 mm/s in 3D, ranging from 10.401 to 22.271 mm/s.

V/`predicate.txt` has two successes among 213 reconstructed poses. Near
30.091 s the planar estimate was about 9.3 mm/s with vertical velocity
−19.2 mm/s. The last moving selected command was 64.0 mm/s. At 30.182 s
the physical rover was still moving at 49.0 mm/s while the reported
planar speed was 7.86 mm/s. The different predicates explain how action
success and a failed stop can coexist. The reconstruction extends to the
tracker zero request and cannot identify the exact Nav2 evaluation.
There was no qualified forward update in V, so this run offers no live
test of the lateral row.

At 30.728 s a qualified rest update reduced world x velocity from
−55.46 to −20.03 mm/s. After the next correction it grew in magnitude
again, from about 16 to 21 to 26 mm/s across two 91 ms scan steps.
Estimated pitch had shifted from roughly −1.7 to −8.2 mrad during travel.
The 273 IMUs in the braking interval ending 30.455 s had a 9.80 m/s² x
range. Over the next 273 samples that range fell below 4×10⁻⁹ m/s².
Their mean was effectively (0, 0, 9.8) m/s². The velocity trend is
consistent with a persistent force imbalance. Internal contributions of
tilt, gravity, accelerometer bias and scan corrections cannot be separated
from V's output.

## Independent rest evidence in R/v3

Optional patch 0011 uses only intervals that already qualify as rest.
It requires a complete, quiet, non-overlapping 1 kHz IMU window with
zero IMU lever arm. Force range times dwell must fit the existing rest
speed uncertainty. The estimator jointly observes rest velocity and
`dt * (mean_specific_force - bias + Rᵀ gravity)` in the same covariance
intersection step. This second residual tests the velocity change
predicted at rest. It cannot resolve each state independently. The
noise model uses twice the endpoint standard deviation with observed
variation added in quadrature. Its calibration remains experimental.
The profile's input acceleration scale is unity. The update journal adds
duration, spread, mean acceleration and estimated imbalance before and
after correction. No command, physical truth, forced zero or modified
stop threshold enters the filter.

R/v3 SHA-256 is
`632af54d22e20766c1c0b0b50ae11a3acbb2d4bc91a349fddf1aad4f6f159d65`.
Applying 0011 separately to R/patch-check reproduced the source. All
51 C++ tests passed, including a manifold finite-difference check and
a V-like synthetic state with synthetic covariance, plus 25 executor
teardown repeats and 148 navigation cases with three dependency warnings.
K binds the new estimator, patch and measurement tests alongside the
existing overlay, four profiles, runners and original scorers.

## Fourth declared lane launch, K

All three fresh stationary windows passed both scores. The sample counts
were 8,633, 8,662 and 8,710 with maximum ROS/steady ages of 44/49.272 ms
and a peak queue of 46. Each aided window applied 32 of 32 rest observations.
Preflight verified 160 files. All four live transports passed.

The single FollowPath returned success after 23.404 s. The tracker faulted
on its stop deadline. **Both full scores failed.** All 26,859 IMUs matched,
with peaks of 75/93.011 ms and queue 75. The selector forwarded 459 of
460 receipts with no early command. Physical endpoint error was 26.519 mm,
heading error 0.04712 rad and cross-track p95 3.105 mm. The late physical
window had 4,066 stopped samples. Estimated speed ranged from 9.382 to
20.513 mm/s with 40 of 44 samples over the limit.

At 29.182 and 29.728 s the two signed lateral measurements were +0.00634
and +0.00211 mm/s. World y velocity changed from +13.99 to +8.49 and
from +10.93 to +6.48 mm/s. One of 236 reconstructed poses passed the
installed checker. At 29.819 s the reported planar speed was 9.10 mm/s
and physical speed 29.27 mm/s. A valid Nav2 result alone cannot certify
physical rest.

The first post-travel balance update at 30.273 s changed estimated IMU x
imbalance from −60.49 to −55.67 mm/s² and world x velocity from −46.63 to
−17.57 mm/s. Before the next update the latter had grown to −30.64 mm/s.
The new log confirms the residual persisted. It does not identify which
earlier scan or propagation step caused the state error.

## R/v4 simulation-specific noise model

R/`static-evidence.py` compares accelerations against offline physics
over 266 complete rest intervals across L, V, K and both K aided windows.
The largest norm of integrated physical acceleration was below 5×10⁻¹⁰
m/s. Force range times dwell was below 1.5×10⁻⁹ m/s. The script lists
36 additional intervals extending beyond recorded input coverage. All
had zero registration residual and speed, as did the fully covered set.

0012 distinguishes the uncertainty in absolute velocity from uncertainty
in velocity **change**. For a valid exact identity fit with zero RMS,
zero measured displacement and force variation plus estimated gravity
sweep within the existing 0.1 mm/s rest threshold, it uses that threshold
as the per-endpoint uncertainty for the balance row. All other qualified
quiet intervals retain the R/v3 balance model. The original absolute
velocity noise, prior weight, numerical guards and motion checks are
unchanged. This assumption is specific to a noise-free simulated IMU and
repeatable scene. Unresolved sliding or motion within the interval can
still invalidate it. K's measurement test snapshot is preserved at
R/v3/test_wheel_measurement.cpp with the original pinned hash.

## Fifth declared lane launch, J

R/v4 SHA-256 is
`6bcdd8bc9ba747203036059b07955503b4e3b2d2f2b705e7fae3bc58095016af`.
The patch reproduced independently. All 53 C++ cases, 25 teardown repeats
and 148 navigation cases passed. The stationary set passed both scorers
with 8,825, 8,468 and 8,549 samples, peaks of 48/52.392 ms and queue 47.
31/31 and 32/32 rest updates applied. Preflight verified 161 files. All
four live transports passed. R/v4/test_wheel_measurement.cpp preserves
the pinned test source.

The Nav2 action succeeded after 23.094 s. The tracker failed the
three-second stop guard at 35.340 s ROS. **Both full scores failed.**
Of 454 selector receipts, one was 1 ms early. It entered pending, saw the
clock advance and was released at 0.452125 ms from receipt. The release
event logged at 0.602875 ms. Source and selected fields matched. There
were 452 ordinary forwards. All 27,115 IMUs matched with 48/62.574 ms
peak ages and queue 49. Physical endpoint error was 38.827 mm, heading
error 0.03549 rad, cross-track p95 4.180 mm. Both late-stop checks passed
with 4,085 stationary physical samples and 45 estimated samples peaking
at 8.492 mm/s. Ten of 238 offline predicate samples passed, some after
the Nav2 result.

At 34.000 s reported speed fell to 8.17 mm/s, then rose to 10.30 and
13.84 mm/s. The last excursion before the deadline was 10.15 mm/s at
35.273 s. These crossings reset the original 200 ms dwell. The first
post-travel rest update at 33.455 s reduced x imbalance from −62.48 to
−15.22 mm/s². Just before the next update it was −53.13 mm/s².

R/`adjacent.py` checks the raw cloud hashes, deserializes each message
and compares ordered finite XYZ returns within the registration range.
In J/`adjacent.txt` all 101 matched scans from 33.455 s onward repeated
the previous geometry exactly. Pitch still moved from −3.399 to −5.407
to −6.679 mrad in two scans, with pitch rates under 0.31 mrad/s.
Integrating that rate for 182 ms could account for only about 0.06 mrad.
The two intervening scans had no wheel correction. This implicates
scan-to-map correction in the recurring tilt excursion. It does not
explain the original moving map error.

## R/v5 repeated static geometry

0013 treats the usual scan posterior and predicted prior as correlated
when a scan repeats exactly after an applied, independently confirmed
static observation. Covariance intersection combines the prior once
with `1 - prior_weight` of the scan information. Here the existing prior
weight is 0.98. The same linearized update processes every scan. No
additional wheel or force observation is made. This is a simulation
experiment about repeated information, with no change to configured
LiDAR covariance, input policy, timestamps, normal scan processing
during travel, navigation or safety thresholds.

The exact ordered XYZ match, linked scan times, wheel coverage,
1 kHz IMU continuity, gyro and force quietness must continue. An
interrupted chain, changed points, stale observations or expiry restores
the ordinary map update. The existing disjoint qualification windows
remain in place. `map_ci` events log each selection in wheel-aid.csv.

## Sixth declared lane launch, M

R/v5 SHA-256 is
`972642bcb9ab51d44f358f508dc46eebd69be8e635b6d58be233c7f24431094f`.
Independent patch application reproduced R/v5. All 55 C++ tests, 25
teardown iterations and 148 navigation tests passed. The three stationary
windows passed both scorers with 9,163, 9,163 and 9,105 IMUs, peaks of
49/67.860 ms and queue 49. Both aided windows applied 33 of 33 updates.
All 200 in-window map CI selections repeated the previous cloud's XYZ
values exactly. Preflight checked 162 files. All four live transports
passed. This set uses the original S/v2 overlay.

The selector revoked authority while tracking. **Both scores failed.**
The rover stopped at 1.25987 m, 1.14013 m short. The tracker requested
cancellation, received acknowledgment and recorded action status 5.
All 14,733 IMUs matched, peak callback ages were 38/51.147 ms and peak
queue 53. Late physical speed was zero across 4,537 samples and estimated
speed peaked at 2.749 mm/s over 50 samples. All 59 map CI selections
during validation had identical adjacent XYZ returns. The five during
FollowPath occurred while the geometry still repeated. The near-goal
condition was never exercised. Zero of 97 reconstructed samples passed
the checker. The reconstruction script's minimum over the empty
pose-tolerance set raised ValueError after writing the samples.

Of 191 receipts, two arrived early. The first was 1 ms ahead at 20.619 s.
It was held and released unchanged after 1.018428 ms. The second was
stamped 20.871 s when the selector read 20.869 s. The existing policy
allows waiting **only for a one-tick lead**. The separate strict 2 ms
steady deadline only applies once a command qualifies. This second
command was rejected immediately and never forwarded. Zero publication
began 75,168 ns after receipt. The 20.871 s clock bridge publish returned
2.397485 ms before receipt. The 20.873 s publish also returned before
receipt. The original trace records jumps only with a pending command.
It cannot separate DDS delivery from local executor delay or establish
the catch-up time of the rejected command. See M/`clock-dispatch.json`,
`authority-review.json`, `first-lane/actions.json` and `selector-timing.json`.

## Read-only dispatch diagnostic

Y separately binds R/dispatch-overlay. Its only selector change records
steady time and the applied jump delta in the existing opt-in trace while
no command is pending. The hook never reads the clock recursively.
Authority core, eligibility, timers and handling of pending commands
are unchanged. R/dispatch-overlay/authority_ros.py preserves the original
S/v2 source for M. The new installed executable SHA-256 is
`bdf77d05330d6b01a86fbe614ab9b47f52d4321f4dcb72f8688393cfd0385909`.
149 navigation tests passed, including rejection followed by clock
catch-up with no release. Additional logging can affect scheduling.
The diagnostic cannot reconstruct the missing M callbacks.

## Seventh declared launch, Y

The exact Y stationary set passed both scorers. See the three
`stationary-*-score.json` reports and `independent-check.json`.

| Window | Matched IMUs | Peak ROS / steady age (ms) | Queue peak | Applied rest |
| --- | ---: | ---: | ---: | ---: |
| Control | 8,474 | 40 / 55.985 | 39 | Aid off |
| Aided 1 | 8,806 | 40 / 44.925 | 52 | 32/32 |
| Aided 2 | 8,741 | 31 / 33.982 | 38 | 32/32 |

All 163 file identities and three reports were verified again before
motion. The clock, IMU, LiDAR and estimator process checks completed
15.088 s before validation, with the expected libraries, loopback DDS
receive endpoints and no observed shared-memory receive threads. The
selector executable and core matched. Lifecycle transitions and control
exchanges succeeded. The sole FollowPath request retained the 37 s
deadline. No Spin was requested.

R/`clock-dispatch.py` sums 31,191 applied jump deltas. The offset is
zero and the reconstructed time agrees with the selector's clock at all
351 track receipts. There were 347 ordinary forwards. The two early
commands have the following outcomes in Y/`clock-dispatch.json`.
Times are relative to the first steady timestamp inside the selector's
command callback. A negative publish-return time means that the bridge
returned before command receipt.

| Stamp / local (s) | Bridge return (ms) | Clock applied (ms) | Outcome |
| --- | ---: | ---: | --- |
| 17.557 / 17.556 | −0.735961 | +0.389001 | Held, released once at +1.052004 ms. Post-publish trace at +1.278505 ms. Payload and stamp matched. |
| 28.106 / 28.104 | −0.866587 | +0.788961 | Immediate rejection. Zero publication began at +0.053292 ms. No pending state or late release. |

The selector had last updated its clock 2.294050 ms before the rejected
receipt. The next observed jump advanced by 2 ms. The bridge had already
published the needed stamp. The evidence localizes the ordering failure
to the interval after publication and before local clock application.
DDS delivery and executor scheduling are still indistinguishable here.
The clock update was inside 2 ms but there was no pending release callback
to measure. Its decision time cannot be inferred.

The tracker cancelled after 17.896 s and received acknowledgment and
status 5. Selected output stayed zero from the fault onward. Downstream
output reached sustained zero at 28.496 s. All 19,522 native IMUs matched,
with peaks of 45/52.199 ms and queue 45. The rover stopped at
(2.057688, −0.001323) m. The endpoint error was 342.314 mm, heading
error 0.001575 rad and cross-track p95 1.323 mm. Zero of 156 reconstructed
samples passed the checker. Y/`early-stop-reconstruct.py` allows an empty
pose-tolerance set in the offline minimum summary.

The 4,000 physical samples in the complete late-stop window were stopped.
At 29.182 s the first of 44 estimated samples was **10.845 mm/s**.
The remaining 43 were below 10 mm/s. The full window fails. No cropping
or threshold change is applied. **Both scores failed** and matched on
every numerical field. Rechecking after collection reproduced both scores.

At 29.000 s the first rest correction reduced x imbalance from −32.85
to −7.71 mm/s². The next pre-correction value was −9.70 mm/s².
Between those corrections pitch moved from −2.585 to −2.698 mrad across
two scans, versus a 3.28 mrad excursion in J. This is a different stop
at a different location. R/v5 has no successful near-goal test. The
54 in-window CI selections all had identical adjacent XYZ. The two
stationary windows had 97 and 96 such selections. Six additional Y lane
selections and two per aided run lacked an offline odometry/cloud pair
outside the validation windows. See Y/`*-adjacent.txt`.

## Review decision

The existing rule correctly rejects a command two ticks ahead.
**Proposed for separate review only.** Allow an otherwise eligible
armed, bound nonzero track command exactly one or two 1 ms ticks ahead
to enter the existing single pending slot in the isolated experiment.
Retain strict elapsed time below 2 ms, no forwarding until local time
reaches the stamp, original payload and receipt, all authority and age
rechecks, and immediate zero on expiry or invalidation. All other leads
and all other sources retain existing handling. The default stays strict.
First replay M and Y timing cases offline and test a synthetic sink,
including three ticks, exact deadline, lost clock, conflict and revoke.
Require fresh qualification and a newly declared original lane before
claiming a repair. The Y late-speed excursion remains a separate gate.
There is no authorization here to change eligibility or drive again.

## Reproduction and preservation

The simulation used the existing Jazzy container, domain 219, seed 42,
unique Gazebo partitions and serial trials. No transport, QoS, profile,
route, geometry, command timestamp or numerical acceptance limit changed.
R/`archive-check.json` identifies 31 recordings across 31 partitions,
24 stationary and seven lane launches, plus all 6,851 verified raw
clouds and the three generated text logs per recording. J/control has
a truncated trailing physics row at 15.056 s after a complete row at
15.055 s. Its scored window ended at 13.729 s. The original file is
preserved. No command assertion is made for that partial row.

For read-only reproduction in the same mounted container, run the
following from the Rover workspace after starting the container.

```bash
set -eo pipefail
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source "$PWD/install/local_setup.bash"
b="$PWD/artifacts/navigation/d-lane-repair-20261226T174457871537613Z"
y="$b-dispatch"
source "$b/dispatch-overlay/install/local_setup.bash"
python3 -B "$b/verify-recording.py" "$y"
python3 -B "$b/verify-repeats.py" "$y/first-lane" "$y/first-lane-adjacent.txt"
```

The exact build source is R/v5/src/point_lio. Apply the optional patches
in README order to a fresh copy of the eight-patch candidate for an
independent comparison. For a new isolated build only, use an empty
directory and keep the original installation intact.

```bash
v=$(mktemp -d)
cp -a "$b/v5/src" "$v/src"
export CMAKE_BUILD_PARALLEL_LEVEL=1
colcon --log-base "$v/build-log" build --base-paths "$v/src" --packages-select point_lio \
  --build-base "$v/build" --install-base "$v/install" --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DROVER_SCAN_LATERAL=ON
colcon --log-base "$v/log" build --base-paths src --packages-select rover_navigation \
  --build-base "$v/nav-build" --install-base "$v/nav-install" --cmake-args -DBUILD_TESTING=OFF
colcon --log-base "$v/unit-log" build --base-paths src --packages-select rover_localization \
  --build-base "$v/unit-build" --install-base "$v/unit-install" --cmake-args \
  -DBUILD_TESTING=ON -DROVER_TEST_SCAN_LATERAL=ON -DROVER_POINTLIO_TEST_SOURCE="$v/src/point_lio"
source "$v/nav-install/local_setup.bash"
export WHEEL_RUNTIME_TEST_ROOT="$v" ROS_DOMAIN_ID=219 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for t in test_odometry test_native_output test_wheel_measurement test_input_admission test_scan_motion test_wheel_runtime
do
  "$v/unit-build/rover_localization/$t"
done
python3 -B -m pytest -q tests/navigation/test_{authority,authority_ros,selector_clock_wait,clock_bridge_trial,wheel_aid_scoring,delivery_input_analysis,tracking,disarmed_teardown}.py
```

The original invocations are preserved in Y/`*-command.json`. The
single-use sequence was `run-stationary.py`, `independent.py`,
`preflight.py`, a recorded hypothesis in `protocol.json`,
`run-once.py`, `audit_lane.py first-lane` and `export-scores.py`, each
under `python3 -B`. Never overwrite these outputs. Any approved change
requires new roots, updated pins, fresh reports and live checks. The
read-only overlay is distinct from S/v2. Original logs were restored
and the container returned to its original stopped state.
