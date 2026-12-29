# Navigation D — feedback delivery and repeated lane

[Start here in a fresh session](navigation_component_d_fresh_agent_handoff.md) for the current decision, workspace and read-only checks.

The separate [wheel-only Gazebo demo](navigation_component_d_wheel_report.md)
completed the three-lane action sequence on December 29. It missed the
physical accuracy targets. The results below cover sensor integration only.

**Component D remains partial.** The [approved controller experiment](#goal-entry-experiment)
passed isolated tests and Nav2 loading. None of five disarmed batches
qualified for a drive. The last drive remains the earlier controller's
[progress fault](#fresh-qualification-with-matched-pose-timing).
See the [current handoff](navigation_component_d_fresh_agent_handoff.md)
before any further qualification or motion.

December 28, 2026. This follows the [previous confirmation fault](navigation_component_d_prototype_report.md).
All trials use Gazebo, the R/v4 estimator and the four previously tested
participant profiles. The world runs at a requested 0.65× with 1 ms steps.
All recordings, including startup failures, are retained locally.

## Disarmed timing comparison

The earlier failure had 438.669 and 486.604 ms between navigation receipts.
For the same acquisition stamps the prior bridge trace shows 264.930
and 303.744 ms between clock publications starting at 30.819, 30.910 and
31.000 s. The first clock interval was already much longer than the usual
140 ms wall time. The delay from that clock event to the harness seeing
the raw estimator output grew from 34.393 to 203.183 to 391.608 ms.
The old recording has no native steady clock or DDS publication timestamp.

The [new diagnostic](../../Rover/artifacts/navigation/d-prototype-20261228T195625Z/)
records Gazebo PostUpdate clocks on each step in a copy of the passive
observer. The [probe](../../Rover/tests/navigation/probe_feedback_delivery.py)
reads the DDS source and receive timestamps on the two existing subscriptions.
Source time denotes the middleware write, not a call inside Point-LIO.
The [analysis](../../Rover/tests/navigation/analyze_feedback_delivery.py)
matches the original pose stamps to physics within 1 ns, then follows the
estimator write, body odometry write, middleware receive, callback and
matched pose receipt. No simulation truth enters the control loop.

Each completed disarmed observation lasted 40 s steady. The values below
are maxima in ms over the full acquisition window. Columns can peak on
different samples. The step column measures time between the two physics
ticks corresponding to consecutive poses.

| Trial | Poses | Step gap | Estimator write gap | Navigation gap | Step to write | Write to pose | Both scores |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| timing | 267 | 199.88 | 232.85 | 231.87 | 90.17 | 5.32 | PASS |
| render2 | 271 | 198.30 | 237.38 | 237.03 | 101.56 | 6.10 | FAIL |
| split | 281 | 175.17 | 182.32 | 180.22 | 27.01 | 5.06 | PASS |

The initial `disarmed` probe failed before the window. Jazzy provided a
dictionary for message metadata, and the attribute lookup also interrupted
the revoke exchange. The corrected reader used dictionary keys. No drive
was requested. The two-worker software renderer trial missed one wheel
alignment at 23.182 s (89 of 90 updates). It was discarded as a candidate.
All 1,045 cloud hashes and three estimator logs per diagnostic were checked.

The split trial had a realtime step of about 1,737.83 s between physics
ticks, at 27.877 s simulation time. No matched step-to-receipt pair crossed
that discontinuity. The analysis converts each DDS timestamp using its
local wall-to-steady offset, rejects any pair spanning an offset jump or
misordered timestamps, and computes gaps on the steady clock.

The earliest measured delay was upstream of navigation receipt. No disarmed
run reproduced the 300 ms violation. This leaves the cause of the earlier
incident uncertain. CPU isolation reduced both peak step-to-publication
delay and peak IMU callback receipt age (70.889 to 11.716 ms). The prototype
therefore assigns Point-LIO to CPU 3, with simulator launch, bridges,
selector and harness on CPUs 0–2. This only affects children of the
four-CPU test fixture. No host scheduling settings are changed.

The fixture checks live CPU masks before motion. Snapshot writes are
deferred until after teardown revoke. The prior 406.835 ms interval
straddled teardown, and the diagnostic measured snapshot writes up to
262.24 ms. This change addresses a separate recording hazard. It cannot
explain the earlier in-window fault. The runner and offline prototype
review now require all six seconds after stopping, no tracker fault, and
no gap over 300 ms in the observation. The recorded terminal tracking
state is updated even if a later control call raises.

## CPU split with the original controller

The [qualified setup](../../Rover/artifacts/navigation/d-prototype-20261228T203218Z/)
passed 205 navigation and 53 estimator tests and both stationary scores
on 6,381 / 6,306 / 6,426 IMUs. The
[lane attempt](../../Rover/artifacts/navigation/d-prototype-20261228T203218Z-lane1/)
passed 175 preflight identities and four transport checks. One 1 ms
early command was confirmed and released unchanged after 0.501 ms.

All three lane scores failed. The rover passed close to the target and
continued driving. Of 41 matched pose samples inside the 50 mm and 5°
goal tolerances, two met the 10 mm/s planar threshold. Their absolute
yaw rates were 0.0758 and 0.0669 rad/s, above 0.03 rad/s. None met both
stop conditions. This is consistent with Nav2 missing the goal. The exact
samples the controller tested are unknown. The 37 s deadline triggered
cancellation, which Nav2 acknowledged. The endpoint error was 283.06 mm.
The six-second fault observation contained 43 poses with maximum gap
151.14 ms. All 2,870 late physical samples were at rest. There was no
successful settling dwell.

The recording contained 27,581 matching IMUs. The first revision marked
the collection failed for a tracker fault even with complete boundaries,
so the full input score also reported FAIL. Preserve that result. The
subsequent revision distinguishes collection from action status while
requiring both to pass. It starts reducing forward speed at 0.18 m from
the endpoint instead of 0.10 m in the prototype only. The cruise speed,
speed floor, pose, stop, authority, freshness and deadline limits remain
unchanged. All relevant changes require a new qualification.

## Earlier slowdown and selector scheduling

The [18 cm approach setup](../../Rover/artifacts/navigation/d-prototype-20261228T203638Z/)
passed both scorers on 6,462 / 6,408 / 6,446 stationary IMUs. The
[drive](../../Rover/artifacts/navigation/d-prototype-20261228T203638Z-lane1/)
stopped before entering the approach zone. Two 1 ms leads were confirmed
and released after 1.043 and 1.898 ms. A third 1 ms lead at 16.743 s
expired. Local clock confirmation came 3.829 ms after receipt. The selector
revoked and Nav2 acknowledged cancellation. The rover stopped at 0.798 m.
All three full scores failed. The six-second observation had 42 samples
and a 170.969 ms maximum receipt gap.

The deferred snapshot change also made the teardown audit check for
source `disarmed` after a drive. The selector retains the selected source
`track` after revoke. Its status showed armed false and no pending action.
The corrected audit checks both of these and still requires source
`disarmed` on every stationary run. The next overlay moves the selector
onto CPU 3 alongside Point-LIO, away from Gazebo and the three bridges.
It preserves the one-or-two-tick eligibility and strict 2 ms deadline.

The [shared CPU setup](../../Rover/artifacts/navigation/d-prototype-20261228T204009Z/)
passed 210 navigation and 53 estimator checks, 175 identities and three
fresh disarmed windows (6,427 / 6,451 / 6,436 IMUs). Its
[first lane](../../Rover/artifacts/navigation/d-prototype-20261228T204009Z-lane1/)
passed all scores. The physical endpoint error was 22.27 mm. All 275
physics samples during the 273 ms dwell and 2,825 late samples were still.
Estimated speed peaked at 13.589 mm/s in the dwell and 8.740 mm/s late.
The full 6.001 s post-stop observation had 42 poses with a maximum gap
of 158.578 ms. One 1 ms lead was released unchanged after 1.013 ms.

The [confirmation](../../Rover/artifacts/navigation/d-prototype-20261228T204009Z-lane2/)
failed all scores at 0.177 m. One 1 ms lead was held at 11.793 s.
The selector applied the confirming tick at +0.443 ms, but the separate
release check missed the deadline. Zero publication began at +2.313 ms.
Nav2 acknowledged cancellation. The fault stop was physically still for
all 2,870 late samples. All four transports and all 5,838 IMUs matched.

## Confirmation in the same executor callback

The [selector](../../Rover/src/rover_navigation/python/authority_ros.py)
now calls the existing confirmation method immediately after the matching
TimeSource callback returns and releases the clock lock. The same pending
slot must still be current. The usual clock, freshness, lease, action,
fence and deadline checks run before publication. A later guard callback
cannot forward the command again. In the isolated sink the two-tick
release decision took 0.603 ms from receipt. Missing and late ticks,
conflicts and revocations still stopped.

The [same-callback setup](../../Rover/artifacts/navigation/d-prototype-20261228T204417Z/)
passed 210 navigation and 53 estimator checks and both stationary scores
on 6,426 / 6,433 / 6,461 IMUs. The
[first lane](../../Rover/artifacts/navigation/d-prototype-20261228T204417Z-lane1/)
passed preflight and live transport checks. All three full scores failed.

* None of the 439 track receipts led the selector clock. Two carried
  stamp 22.998 s, 9.148 ms apart on the steady clock. The selector
  started publishing zero 0.252 ms after receiving the duplicate. It
  never issued another nonzero command. The gateway ramped down.
* Around the rejection, successive clock bridge publication starts were
  separated by 24.02 and 38.29 ms before it, then 56.50 and 129.37 ms
  shortly afterward. This affected several processes. The record cannot
  distinguish a host stall from guest scheduling or simulator delay.
* IMU 23.003 s took 269.723 ms from estimator receipt to callback. A
  123.78 ms stage consumed just 2.37 ms of thread CPU. The next 106.17 ms
  stage consumed 82.30 ms of CPU. The estimator flagged processing age
  326.36 ms after the selector's stop decision. Both guards stayed active.
* The harness requested cancellation. The action ended aborted (status 6)
  with no cancellation acknowledgement in actions.json. Explicit revoke
  succeeded, 45 final downstream messages were zero and the last 201
  consecutive 1 ms physics intervals had zero speed and rotation. Final
  x was 1.94546 m. The failed recording has no accepted stop or full
  observation. All three child processes exited cleanly.

## Separate clock and control CPU

The next prototype assigns the clock bridge, selector and Nav2 servers
to CPU 2. Gazebo, the sensor bridges and harness use CPUs 0–1.
Point-LIO keeps CPU 3. This separates clock delivery from simulator
work and from the expensive estimator stage. It cannot eliminate a stall
of the entire VM. The live audit checks the control processes and bridges
before arming. The approach, estimator, participant profiles, timestamps,
limits and 0.65× target are unchanged.

The [dedicated control setup](../../Rover/artifacts/navigation/d-prototype-20261228T205003Z/)
passed 210 navigation and 53 estimator tests. The control and both aided
runs passed both scores on 6,270 / 6,150 / 6,084 IMUs. Both lane
preflights matched 175 identities and the live process and transport
checks. No early command reached the selector on either run.

| Lane | Original | Qualified | Prototype | IMUs | Endpoint error | Observation |
| --- | --- | --- | --- | ---: | ---: | --- |
| [First](../../Rover/artifacts/navigation/d-prototype-20261228T205003Z-lane1/) | PASS | PASS | PASS | 22,385 | 20.49 mm | 6.001 s, 41 poses, max gap 164.96 ms |
| [Confirmation](../../Rover/artifacts/navigation/d-prototype-20261228T205003Z-lane2/) | FAIL | FAIL | FAIL | 18,937 | 202.69 mm | 6.000 s after fault, 39 poses, max gap 191.86 ms |

The first run had zero physical motion for all 274 dwell samples and
2,771 late samples. Peak estimated dwell speed was 14.023 mm/s. The
confirmation cancelled for stale monotonic receipt during tracking.
Nav2 acknowledged cancellation and all 2,517 late physics samples
showed rest. This was a fault stop with no accepted dwell.

The scan at 24.546 s reached the estimator 126.55 ms before the first
recorded FAULT state. Its scan callback ran 3.17 ms later. The harness
recorded body odometry only 4.31 ms before FAULT. The previous pose
receipt was 301.16 ms before FAULT. The interval between odometry
receipts alone was 296.85 ms. The tracker needs a matching transform
to use a pose. The exact match instant was absent from this recording.

The selector received commands about every 50 ms through this event,
while the harness saw a 177.09 ms gap on the same command input and
177.62 and 177.68 ms gaps on selected and downstream subscriptions.
This points to the harness or its scheduling. The recording cannot
attribute the pause to a particular callback.

## Recorder pauses and matched poses

A [40 s disarmed probe](../../Rover/artifacts/navigation/d-prototype-20261228T205003Z/feedback/)
on that placement passed both scores. It added a steady timestamp when
the transform and odometry were both available, plus Python garbage
collection boundaries. Over 275 pose pairs, maximum physics gap was
191.54 ms, estimator write gap 200.20 ms, receipt gap 202.98 ms and
time from previous receipt to the next pair becoming usable 203.06 ms.
Matching added up to 9.86 ms. A generation 2 collection took 87.66 ms.
The body message stamped 11.546 s arrived at DDS 71.01 ms into that
pause and waited 19.12 ms for its callback, the worst dispatch delay.
This shows a mechanism for losing feedback time. It does not establish
the cause of the confirmation failure.

The next opt-in recorder defers automatic generation 2 collections while
the bounded gate runs. Reference counting and younger collections remain
enabled. The original thresholds are restored even on failure. The test
harness records ready_ns alongside the original odometry receipt. The
six-second check now also measures the time from the previous receipt
to availability of the next matched transform. Missing match timing or
a delay over 300 ms fails the observation. Prior scores retain the checks
in effect at acquisition.

The [first recorder qualification](../../Rover/artifacts/navigation/d-prototype-20261228T205724Z/)
passed both stationary scores on 6,224 / 6,265 / 6,117 IMUs. It **did
not qualify**. The second aided transport audit stopped on an IMU bridge
startup snapshot with thread dds.ev.0 and no UDP sockets, 13.26 s before
validation. The same PID had all three DDS ports on 127.0.0.1 in each
of the remaining 24 snapshots spanning validation. The strict audit
rejects any DDS thread without a receiver port. No validation file was
created, so the independent check stopped after rescoring. The recording
and failed audit are retained. No lane used that batch. The next fresh
set kept the audit and configuration unchanged.

## Fresh qualification with matched pose timing

The [new overlay](../../Rover/artifacts/navigation/d-prototype-20261228T205933Z/)
passed 216 navigation and 53 estimator tests. Three fresh stationary
recordings passed both scorers, the disarmed audit and transport checks.
The validation windows contained 18,936 consecutive matched IMUs.

| Run | Matched IMUs | Peak callback age from receipt | Qualified report prefix |
| --- | ---: | ---: | --- |
| Control | 6,304 | 10.228 ms | `77a494b57046` |
| Aided 1 | 6,332 | 16.510 ms | `66f2331eafa3` |
| Aided 2 | 6,300 | 14.476 ms | `db4db16f62ec` |

The [complete first lane](../../Rover/artifacts/navigation/d-prototype-20261228T205933Z-lane1/)
passed all 175 identity checks, all four live transport checks and the
input check on 25,234 IMUs. No track command arrived early. There were
no holds, releases or early rejections. No observation or authority
timeout occurred. The longest time between the previous pose receipt
and the next matched pair was 243.05 ms during validation.

**Original FAIL, qualified FAIL, prototype FAIL.** The controller reported
“Failed to make progress” and aborted FollowPath with code 105 after
about 35.3 s of control. The selector revoked. The last 176 selected and
171 downstream messages were zero. The tracker verified a fault stop.
The 6.002 s observation had 39 poses, max receipt gap 215.89 ms and
maximum age at match 216.20 ms. No successful dwell was accepted.
All 2,587 late physics samples showed zero translation and rotation.
Three of 29 late estimated speeds exceeded 10 mm/s, peaking at 12.319
mm/s. This also fails the original late check. The 15 mm/s allowance
only applies following successful Nav2 completion and stop acknowledgement.

Physical endpoint error was 42.18 mm, heading error 1.34° and 95th
percentile lateral error 1.80 mm. These meet the geometry objectives.
No confirmation, turn or full route followed this failed attempt. The
three stationary scores and both original lane scores were independently
rechecked. The [archive check](../../Rover/artifacts/navigation/d-prototype-20261228T205933Z/retention-check.json)
covers 823 clouds, the source manifests, estimator, observer and three
estimator logs per attempt. Original candidate logs were restored, and
the simulator container returned to its initial stopped state.

## Why the controller kept driving

The [offline comparison](../../Rover/artifacts/navigation/d-prototype-20261228T205933Z-lane1/stop-screen.json)
uses the original 50 mm, 5°, 10 mm/s and 0.03 rad/s thresholds. It
compares each in-tolerance pose before the action result with the latest
wheel sample at or before its acquisition stamp (age at most 20 ms) and
the adjacent 1 ms physics interval. These are recorded samples. Nav2's
internal decision instants and filtered velocities were not recorded.

* At 25.000 s the estimated position entered tolerance. Gazebo x was
  2.38989 m and speed was still 44.15 mm/s. The controller was asking
  for forward motion. None of the next 46 in-tolerance samples including
  this one met the estimated speed requirement. Minimum planar estimate
  was 15.923 mm/s. Inside the goal region Nav2 still requires a stopped
  estimate, and its progress checker expects 50 mm movement in 3 s.
* At 26.273 s physics and wheels gave 7.98 and 8.29 mm/s, while the
  estimator gave 36.62 mm/s. Physics and wheel speeds each met the stop
  limits on 30 samples, overlapping on 29. At 28.910 s wheels gave
  9.50 mm/s while physics gave 11.40 mm/s. A wheel-only check would
  have been optimistic on that sample.
* The two earlier passing lanes also show the opposite estimator error.
  At their single in-tolerance pre-result samples, estimated speeds
  were 9.33 and 5.81 mm/s while physics gave 42.90 and 43.83 mm/s.
  Both later came fully to rest for the accepted dwell. Action success
  alone does not verify a physical stop.
* The latest drive kept issuing nonzero commands until the abort. After
  the downstream zero at 29.145 s, the first recorded planar estimate
  below 10 mm/s was at 29.910 s. This motivates testing an earlier zero.
  The evidence does not establish that a new trial would pass.

## Decision for review

Historical proposal, subsequently approved for Gazebo only. See the
[goal-entry experiment](#goal-entry-experiment) for implementation and results.

Test a **prototype-only change to the final approach**. Have the
FollowPath controller request zero through the existing selector and
gateway once the estimated pose is within 50 mm and 5° of the final lane
goal. Keep Nav2's StoppedGoalChecker active at 10 mm/s and 0.03 rad/s.
Keep the progress, action and settling deadlines, authority and input
checks, zero acknowledgement, 200 ms dwell, physical and late checks,
and six-second observation unchanged. Keep zero on a fault. Never use
truth to decide when to stop. Do not substitute wheel speed for the
canonical estimate. This proposal changes the controller's command
policy and has not been implemented.

After review, test the opt-in behavior and repeat fresh qualification,
then require two full passes on the same setup. Individual left and right
turns remain gated on repeatability and review. The isolated turn
preparation code has not been exercised live. No connected route until
both turns pass. No production default was enabled. Check available
space before another batch. Approximately 1.9 GiB remained at closeout.

## Goal-entry experiment

The user approved the controller experiment, fresh stationary qualification
and gated lane trials. The [isolated plugin](../../Rover/tests/navigation/goal_entry/controller.cpp)
runs Regulated Pure Pursuit including its collision checks. It replaces
the returned twist with zero on each cycle within 50 mm and 5° of the
final odom pose. It preserves the header. On drift outside either limit
the usual controller output applies again. The non-stateful stopped
checker still requires 10 mm/s and 0.03 rad/s. Nothing in the plugin
acknowledges the action. It reads neither physics nor wheel speed.

The controller is outside `src`, excluded from normal colcon discovery
and loaded only in the opt-in single-lane fixture. The generated Nav2
file differs from the preceding lane only in `FollowPath.plugin`.
The [identity checks](../../Rover/tests/navigation/goal_entry_trial.py)
include source, tests, built library, plugin registration and parameters.
Before arming, the test checks the controller process's mapped library
and live parameters. The selector sink test forwarded a current zero
while preserving the pending action and blocked forwarding after revoke.
Future zeros still fail the existing timing check. The tracker tests
cover missing feedback, cancellation, abort and authority loss while
stationary inside the goal. No deadline or scoring change was made.

### Disarmed timing failure

The [first batch](../../Rover/artifacts/navigation/d-prototype-20261229T003053203194357Z/)
passed 221 navigation, 53 estimator and 3 plugin tests. Control and
aided 1 passed both scores with 5,961 and 5,923 matched IMUs. Both
scores failed aided 2. The ten-second wall window covered only 4.443 s
of simulation and 4,444 IMUs, below 5 s and 5,000 samples. All samples
matched. Only 5 of 17 valid registrations applied a rest update. The
other 12 reported wheel alignment or age. Their median scan receipt
span was 625.38 ms versus 531.70 ms for applied updates. This is
consistent with slower simulation consuming the 600 ms wheel history
budget. The exact wheel receipt ages and cause of the slowdown are
unproven. All transport audits passed. Independent scoring rejected the
batch as required. No action server or drive started. All 410 clouds
and three disarmed recordings were retained.

The [next control](../../Rover/artifacts/navigation/d-prototype-20261229T003525916960553Z/)
reproduced the short window with aiding off, before Nav2 startup.
Both scorers failed 4.766 s and 4,767 matched IMUs. The maximum
callback age from receipt was 20.30 ms, and transport and canonical
stationarity passed. The runner stopped before aided trials. All
118 clouds were retained. In both failed batches the separate transport
audit and baseline scorer were run offline for the failed recording.
Neither batch can qualify motion.

A [third control](../../Rover/artifacts/navigation/d-prototype-20261229T003709509450150Z/)
after a 15 s pause between build and qualification also failed both scores
with 4.419 s, 4,420 matched IMUs and 109 clouds retained. The transport
audit passed. An additional **diagnostic only** disarmed control under
`profile/` covered 5.189 s and retained 131 clouds. During that window,
the first and last of nine one-second scheduler samples in `cpu.jsonl`
showed Gazebo using about 88% of one core and the harness 63% on the
shared simulation CPU pair. This suggests a resource constraint but
does not isolate a single cause. The diagnostic cannot qualify a lane.

For the next qualification only the opt-in harness stopped advertising
its unused incoming parameter services to reduce per-callback wait set
work. It still uses simulation time and the same subscriptions, checks
Nav2 and drive parameters as a client, and keeps the original CPU split.
In [that batch](../../Rover/artifacts/navigation/d-prototype-20261229T004020885837460Z/)
the control passed with 5,025 matched IMUs. Aided 1 passed input fidelity
with 5,341 matched IMUs but applied only 15 of 19 rest updates. Both
scorers failed it and the runner stopped. Four wheel alignment or age
rejections coincided with scan receipt spans of 560–585 ms. All 274
clouds and both disarmed recordings were retained.

In a separate 14-subscription Jazzy microbenchmark on domain 220, four
sets of 1,000 idle executor waits took 207–212 µs per wait with default
subscription event callbacks and 88–91 µs without them. For the next
experiment the recorder omits the default incompatible-type and QoS
**warnings** for ten passive copies only. This reduces the recorder's
wait set. It loses those warnings on the copies. All data callbacks,
QoS settings, graph checks, and default warnings for clock, odometry,
TF, authority and startup inputs remain. This changes neither selector
nor gateway nor estimator subscriptions.

The [recorder trial](../../Rover/artifacts/navigation/d-prototype-20261229T004308508154263Z/)
passed 222 navigation, 53 estimator and 3 plugin tests including the
recorder QoS check. Both scorers failed the control with 4.791 s and
4,792 matched IMUs. All 118 clouds were retained. The microbenchmark
saving did not establish an end-to-end timing improvement.

Across those five batches, both scorers agreed on all eight stationary
recordings. The eight transport audits passed. No request was sent,
no selector armed, and no lane was prepared. The 1,029 stationary
clouds plus 131 from the separate diagnostic were checked against
their manifests. All five plugin binaries had the same SHA-256 prefix
`97855b0bcd44` and parameter files `fb9d4702cbb5`. Each evidence root
has `experiment-sources/`, `entry-tests.log`, `independent.log` and
`retention-check.json`. The independent script raises at the final
three-pass check on these failed or incomplete batches, as intended.

The recorder changes in the last two batches were backed out. The
checkout again matched all 187 pins of the first batch. Its
[isolated server check](../../Rover/artifacts/navigation/d-prototype-20261229T003053203194357Z/server-check/)
on domain 218 confirmed the loaded plugin and effective parameters
with no action requests or commands. Both servers exited cleanly.
The controller has not yet been exercised in a moving lane.

## Reproduction

Use the [exact container, build, stationary and lane commands](navigation_component_d_prototype_report.md#reproduction)
for the current checkout. The read-only section points at the latest
first lane. Reproduction of archived scores requires the pinned versions
of the scripts. Do not reuse a recording directory for a new attempt.
From the repository root the following is read-only and needs no ROS.

```bash
p=Rover/artifacts/navigation/d-prototype-20261228T205933Z
python3 -B Rover/tests/navigation/screen_lane_stop.py "$p-lane1/first-lane"
PYTHONPATH=Rover/tests/navigation python3 -B - <<'PY'
from pathlib import Path
from analyze_feedback_delivery import analyze
p = Path('Rover/artifacts/navigation/d-prototype-20261228T205003Z/feedback')
result = analyze(p)
print(result['samples'], result['gaps'], result['delays'])
PY
```

For the optional 40 s disarmed comparison, run the following **inside**
the stationary container block after independent qualification, with the
same p, ROS environment and log restoration trap. It builds a copy of the
passive observer. It uses the current placement and recorder settings.
The prior full-collection pause was measured before deferral. The original
[diagnostic runner and commands](../../Rover/artifacts/navigation/d-prototype-20261228T205003Z/run-feedback.py)
are preserved. Diagnostic scores cannot qualify motion.

```bash
python3 -B - "$p" <<'PY'
from pathlib import Path
import sys
p=Path(sys.argv[1])
orig=(p/'run-stationary.py').read_text()
new=orig.replace("attempts=['stationary-control', 'stationary-aided-1', 'stationary-aided-2']", "attempts=['feedback']").replace('stationary-exit-codes','feedback-exit-codes').replace('"tests/navigation/run_wheel_aid_gate.py"','"tests/navigation/probe_feedback_delivery.py"').replace('"--observer","artifacts/navigation/d-velocity-cause-20261223T062555272560Z/observer-build/libmotor_response_observer.so"', '"--observer",str(out/"probe-build/libmotor_response_observer.so")')
assert "attempts=['feedback']" in new and 'probe_feedback_delivery.py' in new and 'probe-build' in new
with (p/'run-feedback.py').open('x') as f:f.write(new)
PY
cp tests/navigation/probe_feedback_delivery.py "$p/"
cp -a tests/motor_response/observer "$p/observer"
patch -d "$p/observer" -p1 < tests/navigation/feedback_observer.patch
cmake -S "$p/observer" -B "$p/probe-build" > "$p/cmake.log" 2>&1
cmake --build "$p/probe-build" -j1 > "$p/probe-build.log" 2>&1
python3 -B "$p/run-feedback.py" | tee "$p/feedback-run.log"
python3 -B tests/navigation/analyze_feedback_delivery.py "$p/feedback"
python3 -B "$p/../d-lidar-phase2-20261225T200923195078690Z/before/outer/Rover/tests/navigation/score_wheel_aid_gate.py" "$p/feedback" --output "$p/feedback-original.json" > "$p/feedback-original.log" 2>&1
```
