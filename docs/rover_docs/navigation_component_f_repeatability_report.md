# Navigation F · Five disconnected cold starts

December 31, 2026 · [Disconnected chain](navigation_component_f_chain_report.md)

The 40 Hz test profile passed all five continuations with the real 20 Hz C++ gateway. It merits review for disconnected use. D and integrated F remain partial. The fixture integrates limited gateway output into synthetic pose. Physical clearance, braking and sensor-integrated localization require separate evidence.

## Results

Each row is one fresh pytest process and ROS graph. The last state was COMPLETE with an empty reason in every run. The fixture verified the stop before teardown. The selection column gives the longest client issue-to-receipt interval in each run.

| Run | Exit | State | Actions | Rejoin (mm) | Endpoint (mm) | Heading error (°) | Selection (ms) | Stop |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | --- |
| 1 | 0 | COMPLETE | 8 | 10.36 | 11.49 | 0.00293 | 18.13 | Verified |
| 2 | 0 | COMPLETE | 8 | 13.02 | 12.85 | 0.02194 | 18.17 | Verified |
| 3 | 0 | COMPLETE | 8 | 14.24 | 11.84 | 0.01061 | 18.24 | Verified |
| 4 | 0 | COMPLETE | 8 | 13.07 | 13.48 | 0.02501 | 13.70 | Verified |
| 5 | 0 | COMPLETE | 8 | 11.54 | 13.32 | 0.02014 | 16.87 | Verified |

All five runs completed four Spin and Track pairs with unique goal IDs and successful terminal acknowledgments. Each bypassed exactly 0–0.75 m on the first segment and continued to the 2.4 m endpoint. The fixture checked publisher ownership, one downstream subscriber, zero motion and `tracker.stop_verified`. The audit found no gateway rejections and no moving selector output between any terminal reply and the next arm. Both output streams ended at zero.

The seventh action records the stopped position before the final alignment. Rejoin error is its distance from (0.75, 0) m. The executive checked the measured position and heading after that pivot before dispatching the last Track. The seventh target yaw is a request. The table uses the absolute wrapped heading error from the final synthetic pose. Position and heading limits were 50 mm and 5°. Selection had a 250 ms budget.

## Reproduction

The series used the untraced continuation fixture and reference overlays at `0d0d47a244ebfe5ccb19cdc5cb12b8d8fe70160f` with the saved uncommitted timing fixes. Perception ran at 10 Hz, controller, Spin, local costmap updates and the tracking mirror at 40 Hz, and the gateway at 20 Hz. The earlier reference run is outside the denominator.

Evidence is under `Rover/artifacts/navigation/f-repeat-2JbGWhGV`. Each `runN/test_chain_continuation_0` contains the action, authority, feedback, health and process records. The sibling `runN.log` and `runN.exit` files identify the pytest result. The audit checked the saved data after each attempt.

The original five runs used `$select/test_untraced.py::test_chain[continuation]`
with `F_TEST_RATE=40` and `F_TEST_MIRROR=40`. Each ran in a new pytest process
with its own output directory. The archived overlays and planner binding
were loaded in this order from `Rover/` in the Jazzy container.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
base=artifacts/navigation/post-d-XJ12Z5bR
stamp=artifacts/navigation/f-stamp-hqGgAsr7
select=artifacts/navigation/f-select-8ERXH49x
source "$base/install/local_setup.bash"
source "$stamp/both/install/local_setup.bash"
source "$select/v2/install/local_setup.bash"
export PYTHONPATH="$base/build/rover_perception:$PWD/tests/navigation/f:$PYTHONPATH"
```

The container returned to its stopped state. Both saved manifests, the three reference checks and `git diff --check` passed again. The review decision is whether to adopt 40 Hz for disconnected testing.

## Direct fixture check

The [chain test](../../Rover/tests/navigation/f/test_chain.py) now accepts `F_TEST_RATE=40` for the controller, Spin and local costmap mirror. With the variable unset, the test reads the configured 20 Hz rate. The opt-in uses the original build and needs no wrapper. With the reference overlays and Python path loaded as above, run the three cases in fresh processes.

```bash
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
out=$(mktemp -d artifacts/navigation/f-profile-XXXXXXXX)
for case in expiry blocked continuation; do
  rc=0
  F_TEST_RATE=40 python3 -B -m pytest -p no:cacheprovider -q --tb=short \
    --basetemp "$out/$case" "tests/navigation/f/test_chain.py::test_chain[$case]" \
    > "$out/$case.log" 2>&1 || rc=$?
  echo "$rc" > "$out/$case.exit"
  if test "$rc" -ne 0; then break; fi
done
```

The direct check passed two of three cases. Each generated action configuration confirmed 40 Hz for all three rates. The evidence is under `Rover/artifacts/navigation/f-profile-GpaiRMgu`.

| Case | Exit | Last state | Actions | Result |
| --- | ---: | --- | ---: | --- |
| Expiry | 0 | TRACK | 1 | Executive callbacks suspended as intended. The selector expired and the gateway stopped. |
| Blocked | 1 | FAULT | 0 | Evidence gap exceeded freshness budget before READY. All 90 downstream samples were zero. |
| Continuation | 0 | COMPLETE | 8 | Verified stop, 14.26 mm rejoin error, 11.11 mm endpoint error, 0.01019° final heading error and 17.18 ms longest selection. |

The blocked case timed out waiting for READY after the executive recorded `evidence gap exceeded freshness budget`. The executive issued no authority requests and the selector published no motion. The executive timer continued with a maximum recorded interval of 17.89 ms. Valid maps arrived before and after the fault. The recording lacks per-tick mirror agreement and matched feedback timing, so the exact trigger remains unknown.

The original fixture called the executive step only with matched feedback and a current map. The executive checks the previous accepted sample against both 300 ms freshness limits. Two traced reproductions (`diagnostic1` and `diagnostic2`) reached BLOCKED and stopped. The first controlled test (`gap`) had its gate overwritten by the trace wrapper. The corrected `gap2` withheld local map agreement for 350 ms at startup. All 36 feedback samples matched. The first step saw a 360 ms ROS gap and a 381.43 ms steady gap, reproduced the same fault and left all 90 downstream samples at zero. The trace recorded zero overflow. This establishes one way to reproduce the failure. The diagnostic cases are outside both scored series.

The 40 Hz profile is available for disconnected checks. The next review should address startup readiness when feedback remains fresh but the map and mirror temporarily disagree. Preserve the freshness checks and require a fresh stationary window before authorization. D and integrated F remain partial.

## Shared gateway regression

With `F_TEST_RATE` unset, the configured controller, Spin and tracking rates were 20 Hz. The separate `test_gateway.py` suite passed three of six cases. Both repeated-stamp cases and Spin passed. The three failed recordings are under `gateway/` in the same evidence directory.

- **Expiry.** The selector faulted on lost ROS clock progress during the initial stream. A renewal took 320.38 ms from issue to observed reply and was refused as expired or future. There was a 404.21 ms gap between selector receipts. The gateway rejected a timestamp and all downstream samples were zero. The test failed before the intended expiry injection.
- **Selector loss.** The controller configured but its lifecycle service logged a response timeout. The fixture timed out waiting for the response before starting the gateway or selector. The subsequent cleanup transition also failed.
- **Manual takeover.** The observer received a 0.15 m/s command 1.58 ms after the manual selection reply. Its ROS stamp was 17.22 s, 30 ms earlier than the request stamp. The next selector output was zero at 33.12 ms after the reply. Downstream speed fell from 0.01506 m/s at 24.71 ms to 0.00012 m/s at 75.39 ms and zero at the next sample. The test failed its post-reply receipt check. The evidence does not establish publisher order across the service and command topic.

## Takeover timing and startup readiness

The follow-up changed only the [gateway test](../../Rover/tests/navigation/f/test_gateway.py)
and [executive fixture](../../Rover/tests/navigation/f/test_executive_ros.py).
The runtime, safety budgets and default rates stayed unchanged. Evidence is in
`Rover/artifacts/navigation/f-handover-O2YknUX0`. The original test is saved as
`original_test_gateway.py` for checking the earlier manifests.

### Manual takeover

The three original traces in `f-takeover-hHSWzPax` showed zero publication before
the manual selection callback returned. A fresh attempt (`normal1`) stopped
before arming because the observer accepted no live candidate. Every output
was zero. The next attempt (`normal2`) passed.

The controlled diagnostic paused only the recording subscriber while the
service and gateway continued normally. All times below are steady-clock
milliseconds relative to the selector's entry into manual selection.

| Trial | Last moving publication | Gateway receipt | Selector zero | Service return | Client reply | Observer receives old motion |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| delay1 | −15.635 | −15.548 | 0.182 | 0.970 | 10.261 | 12.193 |
| delay2 | −7.638 | −7.517 | 0.109 | 0.901 | 10.034 | 12.045 |
| delay3 | −18.757 | −18.632 | 0.115 | 0.897 | 9.869 | 15.406 |

The original receipt-time assertion failed in `delay1`. The first revision
failed in `delay2` because the command and selection request shared a ROS
tick. The final assertion requires a zero stamped at or after selection.
Any earlier moving sample must match the old goal's exact command and carry
a stamp no later than the request. Any motion after that zero fails. The
test still checks disarming, rejected renewal and rearm, terminal
acknowledgment and downstream stop. `delay3` passed. The replay rejected
missing zero, movement after zero, newer commands and mismatched velocities.
These traces establish delayed delivery in the controlled trials. The
original recording lacks publication timing.

### Startup map agreement

The first fixture revision reset readiness on every brief map mismatch.
The controlled case `gap` timed out at READY with zero motion. The revised
fixture checks fresh feedback during mirror turnover without advancing
readiness on an unmatched grid. A missing or expired snapshot resets
readiness. In `gap2`, the 350 ms test gap ended with no authority requests
or motion. READY arrived 510 ms in ROS time and 519.98 ms in steady time
after the first current map. The subsequent obstacle injection reached
BLOCKED and stopped. The trace recorded zero overflow.

### Regression results

| Check | Result |
| --- | --- |
| Gateway suite at the configured profile | 6/6 passed |
| Authority, executive and Spin clock tests | 110/110 passed |
| Direct 40 Hz expiry | Passed. Selector expired and downstream stopped. |
| Direct 40 Hz blockage | Passed. Two actions, BLOCKED and zero motion. |
| Direct 40 Hz continuation | Passed. Eight actions, COMPLETE and verified stop. |

The continuation measured 14.38 mm rejoin error, 9.64 mm endpoint error,
0.00637° final heading error and 16.81 ms maximum selection latency.
The earlier failures remain in their original series. The container returned
to its stopped state. D and integrated F remain partial.

## Fresh-process recheck after the fixture changes

The [direct chain](../../Rover/tests/navigation/f/test_chain.py) ran with
`F_TEST_RATE=40` and the same reference overlays. Each case had its own
pytest process, ROS graph and evidence directory under
`Rover/artifacts/navigation/f-recheck-bHHNoAYn`. The gateway stayed at 20 Hz.
The first three rounds passed all nine cases. The separate manual takeover
checks used the configured 20 Hz profile.

| Round | Blockage | Expiry | Continuation | Rejoin (mm) | Endpoint (mm) | Heading error (°) | Slowest selection (ms) |
| --- | --- | --- | --- | ---: | ---: | ---: | ---: |
| 1 | Pass | Pass | Pass | 13.61 | 10.70 | 0.01278 | 17.04 |
| 2 | Pass | Pass | Pass | 14.50 | 10.44 | 0.00601 | 17.23 |
| 3 | Pass | Pass | Pass | 12.85 | 13.87 | 0.02419 | 18.61 |

Each continuation completed eight actions and verified the stop. The
expiry tests showed no moving selector output after the lease deadline.
The first round-two command used an incorrect pytest path. The
`round2/blocked.log` invocation ran zero tests. The scored second round is
in `round2a/`.

**Blockage passed four of five starts.** The fourth reached BLOCKED and
stopped. The fifth timed out waiting for READY before any authority
request or action. The selector published nothing and all 108 gateway
samples were zero. Valid maps continued arriving during the three-second
wait. The executive timer's largest recorded interval was 19.72 ms.
The recording lacks individual readiness probe replies and mirror timing.

**Manual takeover passed all four new starts.** Each ended disarmed with
zero downstream motion. None recorded a moving selector sample after
the manual selection reply.

Two traced blockage reproductions (`trace1`, `trace2`) reached BLOCKED and
stopped. A third (`trace3`) failed earlier during controller configuration.
The controller logged a lifecycle response timeout before the gateway and
selector started. Three further diagnostic runs (`ready1`–`ready3`) stopped
at READY with no authority requests or motion. The third received six
map-unready replies before the ready reply. These diagnostics do not
identify the original timeout's cause or replace the failed start.

The intermittent startup failures remain open. The next review should
address lifecycle response readiness and capture per-probe status and
mirror agreement on the same failing start. D and integrated F remain partial.

## Fresh disarmed startup investigation

December 31, 2026. The [startup handoff](navigation_component_f_startup_handoff.md)
defines the scope. All four starts used fresh processes, the saved overlays
and the 40 Hz action profile. The gateway ran at 20 Hz. The fixture chose
the local domain from its process ID. The [evidence directory](../../Rover/artifacts/navigation/f-startup-njUMIFoh/)
contains the copied wrappers, pytest exits, logs and [trace reader](../../Rover/artifacts/navigation/f-startup-njUMIFoh/analyze.py).
Each run has its own directory. These are diagnostics outside the scored rounds.

| Start | First outcome | Output evidence |
| --- | --- | --- |
| `ready1` | READY with the original disarmed wrapper | 42 gateway zeros |
| `trace1` | READY with client and selector tracing | 93 gateway zeros in the chain record, 97 through shutdown |
| `trace2` | Three-second obstacle check timed out after both servers activated | Gateway and selector never launched |
| `trace3` | Controller configure response timed out | Gateway and selector never launched |

All four action records were empty. Both READY starts had no selected
messages, authority requests, faults or trace overflow. In `trace1` both
children were live at the disarmed checkpoint and exited cleanly. The
stationary window reached 510 ms in ROS time and 526.45 ms on the monotonic
clock. There were 48 readiness decisions with zero resets. The single
status request entered the selector after 0.29 ms, returned a ready map
and reached the client in 6.91 ms. The repeated readiness check used the
same reply. Neither start reproduced the original READY timeout.

In `trace2` the sink logged valid blocked grids from generation 9 through
35 before the exception. The [obstacle predicate](../../Rover/tests/navigation/f/test_executive_ros.py#L85)
also requires a current map. The recording lacks the mirror and freshness
values at each poll. The copied wrapper now records those inputs for the
next comparison. The run stopped before executive construction.

In `trace3` the [client trace](../../Rover/artifacts/navigation/f-startup-njUMIFoh/trace3/test_disarmed0/readiness.json)
shows two positive discovery checks, one configure request and no reply
after 8011.28 ms. The [controller log](../../Rover/artifacts/navigation/f-startup-njUMIFoh/trace3/test_disarmed0/f_controller_server.log)
shows 20.91 ms from configuration entry to controller availability, then
103.31 ms to the send timeout. The installed `rmw_fastrtps_cpp` 8.4.4
reports this error when the server cannot confirm a match with the client's
response reader within the writer's blocking time. It returns before writing
the response. The cause of the delayed match remains open. The subsequent
deactivation of the unconfigured behavior server failed during cleanup.
The trace preserves both exceptions. [Fast DDS response path](https://github.com/ros2/rmw_fastrtps/blob/8.4.4/rmw_fastrtps_shared_cpp/src/rmw_response.cpp#L116-L148)

**Review requested.** Compare the existing fixture against a test-only
variant that creates and retains the lifecycle clients early and checks
the expected state with a bounded read-only `GetState` call before configure.
The separate service cannot prove that the configure response reader has
matched. Measure both paths on fresh starts. Abort on an ambiguous transition
and retain the first exception through cleanup. Keep tracing the obstacle and
READY gates.

## Disarmed lifecycle comparison

The [comparison directory](../../Rover/artifacts/navigation/f-lifecycle-HlJF3Lhg/)
contains eight fresh starts per path, alternating order by pair. The
[copied wrapper](../../Rover/artifacts/navigation/f-lifecycle-HlJF3Lhg/test_ready_trace.py)
uses the original transition function for the control. The retained path
creates both servers’ clients before startup, keeps them through teardown
and requires a single unconfigured GetState reply within two seconds before
each configure. Both paths used the same overlays, 40 Hz action profile,
20 Hz gateway and disarmed checkpoint. The [comparison script](../../Rover/artifacts/navigation/f-lifecycle-HlJF3Lhg/compare.py)
measures startup from entry to prepare through the checkpoint exception.

| Path | READY | Controller configure reply, median / maximum | Median successful startup | Gateway zeros through shutdown |
| --- | --- | --- | --- | --- |
| Original | 8/8 | 31.39 / 198.13 ms | 6.60 s | 422 |
| Retained | 7/8 | 31.43 / 34.75 ms | 6.96 s | 472 |

All 16 starts passed the obstacle gate and completed all eight lifecycle
transitions. All 16 GetState replies reported unconfigured. Their maximum
round trip was 271.45 ms. The earlier response-send failure did not recur
in either path. The sample does not establish that retaining clients fixes it.

**READY timeout reproduced in retained6.** The [client trace](../../Rover/artifacts/navigation/f-lifecycle-HlJF3Lhg/retained6/test_disarmed0/readiness.json)
shows 254 decisions, zero stationary resets and a final stationary interval
of 2.88 s in ROS time and 2.99 s on the monotonic clock. The sink had a
healthy pipeline, matched feedback and fresh grid and mirror generation 69.
The [selector trace](../../Rover/artifacts/navigation/f-lifecycle-HlJF3Lhg/retained6/test_disarmed0/selector.json)
shows 41 status calls and 41 returns with map_ready false. The selector
never recorded accepted pipeline health in 580 events. In 23 replies the
grid and mirror agreed and costmap health was present, but pipeline health
was absent. The [map check](../../Rover/src/rover_navigation/python/autonomous_ros.py#L103)
requires both health entries. The trace cannot distinguish missing delivery
from a rejected diagnostic. The selector reported no policy fault.

Probe 16 was cancelled at 259.19 ms and returned on the server at 320.00 ms.
The remaining 40 replies reached the client within 69.93 ms. The final
reply arrived before the startup timeout. No authority request, selection,
action or motion occurred. The failed run recorded 89 gateway zeros in
the chain and 93 through shutdown. Both children were live at the timeout
and exited cleanly. All 16 starts had empty action and selection records,
zero trace overflow and clean gateway, selector and Nav2 exits.

**Next review.** Keep the original fixture for now. Trace the existing
pipeline status publication and the selector’s diagnostic callback before
filtering. Record publisher subscription count, stamps, status level,
state, observation timestamp and callback acceptance. Correlate with sink
receipts and the selector clock on fresh disarmed starts. This would identify
where pipeline evidence disappears before choosing a fix. The original
round5 failure lacks these traces. D and integrated F remain partial.

## Pipeline publication and callback timing

The [pipeline investigation](../../Rover/artifacts/navigation/f-pipeline-gwOCVFSi/)
used the original lifecycle path and a separate Release build of the
[instrumented publisher](../../Rover/artifacts/navigation/f-pipeline-gwOCVFSi/perception_node.cpp)
linked to the saved perception libraries. The copied selector and sink
wrappers recorded callback entry on the same monotonic clock and matched
messages by ROS stamp. The [summary](../../Rover/artifacts/navigation/f-pipeline-gwOCVFSi/summary.py)
counts through the disarmed checkpoint. No extra subscriber was added.

All 16 complete traces (`control2`–`control9`, `control11`–`control18`)
reached READY. Both earlier startup failures remained absent. There were
873 gateway zeros through shutdown, no authority requests, actions or
selected messages, no trace overflow and clean child exits. The first
attempt reached READY with 46 more zeros, but the selector's JSON writer
failed on the byte-valued diagnostic level. The wrapper now converts it
to an integer. Attempt 10 failed at pytest collection because the runner
removed only one digit from the run name. Both attempts remain separate
from the complete traces.

The selector accepted all 357 healthy pipeline callbacks before READY
and rejected one degraded callback. From the first publication reporting
two subscribers to the first accepted pipeline callback, the interval
ranged from 50.35 to 1396.74 ms. In `control12` the sink received 24
healthy publications with earlier stamps than the first selector callback.
The selector had already processed 16 costmap diagnostics and 174 refreshes.
This places the observed gap before pipeline callback entry. The publisher
count alone cannot establish delivery to a particular reader.

In `control14` the selector accepted pipeline health after 54.3 ms but
the mirror was absent for the first 14 status replies. In `control15`
the first status probe was cancelled after 263.85 ms. A distinct second
probe returned a ready map in 60.66 ms. The trace reader now checks the
successful probe's deadline independently of prior cancellations.

**Review requested.** Compare the original fixture with a test-only
startup gate that waits for fresh evidence from the independent selector
before starting the executive READY timer. Bound the separate startup wait,
retain the three-second READY and 250 ms probe deadlines, and score total
startup time and all failures. The earlier failed run lacks callback-entry
traces, so the cause of its missing pipeline evidence remains unconfirmed.
No runtime changes were applied. D and integrated F remain partial.

## Bounded selector startup comparison

The [comparison directory](../../Rover/artifacts/navigation/f-gate-TDYzLpkl/)
contains eight fresh pairs, numbered 2 through 9, with alternating order.
Both paths used the original lifecycle fixture, identical traced publisher
binary, 40 Hz action profile and 20 Hz gateway. The first control attempt
failed during collection because the copied wrapper imported the sink before
the fixture set up its module path. The import order was corrected before
the comparison. The [summary script](../../Rover/artifacts/navigation/f-gate-TDYzLpkl/results.py)
measures total startup from wrapper entry before rig construction through
the disarmed checkpoint. The [trace reader](../../Rover/artifacts/navigation/f-gate-TDYzLpkl/analyze.py)
checks stop evidence and both successful replies on the gated path.

The [test-only wrapper](../../Rover/artifacts/navigation/f-gate-TDYzLpkl/test_ready_trace.py)
holds executive readiness while polling the existing selector status check
for up to three seconds. It keeps feedback and map processing active. A
successful response releases the wait and the wrapper clears the cached
probe. The regular three-second READY wait then starts. The executive must
complete its 500 ms stationary dwell on both clocks and get a distinct
ready reply. The 250 ms probe deadline and 50 ms minimum spacing still apply.

| Measurement | Original | Gated |
| --- | ---: | ---: |
| READY | 8/8 | 8/8 |
| Clean shutdown | 7/8 | 8/8 |
| Median total startup | 8.476 s | 8.968 s |
| Maximum total startup | 11.094 s | 11.110 s |
| Median added wait | 0 | 140.13 ms |
| Median READY wait | 572.49 ms | 575.79 ms |
| Maximum combined wait | 1.080 s | 3.057 s |
| Status requests | 18 | 107 |
| Gateway zeros through shutdown | 468 | 610 |

All 16 runs completed the eight lifecycle transitions and passed the
obstacle check. There were no actions, authority requests, selected messages,
motion or trace overflows. In [control2](../../Rover/artifacts/navigation/f-gate-TDYzLpkl/control2/test_disarmed0/autonomous_selector.log)
the selector was alive at teardown and exited with code 1 during subscription
handling. The gateway and both Nav2 servers exited cleanly. Pytest reported
success because the fixture does not check the selector's exit code. This
run counts toward READY and remains a shutdown failure.

The gated path's 91 map-unready returns all lacked a mirror. In 66 of them
the selector already held a grid and both health entries. The longest
added wait was 2.477 s in [gated5](../../Rover/artifacts/navigation/f-gate-TDYzLpkl/gated5/test_disarmed0/selector.json).
Its separate READY wait took 580.34 ms. The extra gate can extend total
waiting beyond three seconds. Neither path reproduced the earlier READY
or lifecycle timeout, so the comparison cannot establish a reliability gain.

**Review decision.** Keep the original fixture. The extra gate increased
status traffic and did not improve median READY time. The next diagnostic
would trace mirror publication and selector callback entry against the
sink's applied generations. The selector shutdown exception also warrants
an explicit child-exit check in the fixture. No runtime or scored test
changes were applied. D and integrated F remain partial.

## Mirror publication and child exits

The [mirror investigation](../../Rover/artifacts/navigation/f-mirror-DKOzvPfa/)
used the original startup path for 16 fresh disarmed runs. Only the
controller process loaded the [instrumented layer](../../Rover/artifacts/navigation/f-mirror-DKOzvPfa/layers.cpp)
from a copied overlay. The publisher recorded each valid snapshot and
withdrawal, subscriber count, ROS time and monotonic publish interval.
The sink and selector wrappers recorded callback entry. The [trace reader](../../Rover/artifacts/navigation/f-mirror-DKOzvPfa/mirror.py)
matches valid messages by epoch and generation through the READY checkpoint.

All 16 reached READY, passed the obstacle gate, completed all lifecycle
transitions and shut down cleanly. The gateway delivered 942 zeros through
shutdown. There were no actions, authority requests, selected messages,
motion or trace overflows. Neither earlier startup timeout recurred.

The [summary](../../Rover/artifacts/navigation/f-mirror-DKOzvPfa/summarize.py)
counts 262 valid publications with two reported subscribers. The sink
received all 262 and the selector recorded 190. Of the 72 absent from the
selector trace, 64 preceded its first valid callback and eight came later.
The interval from the first valid publication with two subscribers to
the first valid selector callback ranged from 0.98 to 1526.25 ms, with a
407.67 ms median. In three starts the first callback followed the start
of the READY wait.

In [control14](../../Rover/artifacts/navigation/f-mirror-DKOzvPfa/control14/test_disarmed0/)
the sink saw generations 41–44 before the selector's first valid callback.
Three status replies reported an absent mirror despite a grid and both
health entries. Generation 45 reached the selector 0.92 ms after publication
and the next reply reported a ready map. The executive reached READY after
887.61 ms. The trace places this gap before the selector callback. The
publisher's subscriber count cannot establish which messages reached the
reader or whether the executor took them. The earlier timeout remains open.

The [gateway fixture](../../Rover/tests/navigation/f/test_gateway.py#L64)
now checks child exits after closing both logs. It expects zero except
for the explicit selector SIGKILL injection. Gateway evidence and parent
cleanup still run on assertion failure. [Six controlled subprocess checks](../../Rover/artifacts/navigation/f-mirror-DKOzvPfa/exit-check.log)
verified clean exits, the deliberate kill and rejection of unexpected
failures. The previous gateway fixture is saved as
`original_test_gateway.py` for the earlier checksum manifest.

**Review decision.** The next diagnostic would compare middleware reader
matching and message take times against the existing callback trace on
fresh disarmed starts. Keep the original startup path and fail-closed
freshness checks. The diagnostic runs leave the scored results intact.
D and integrated F remain partial.
