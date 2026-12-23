# Navigation D failure investigation

December 22, 2026. **Investigation complete; D physical gate remains FAIL / not
accepted.** No runtime fix, upstream retune, threshold relaxation or next
component is authorized by this report. The original
[D gate report](navigation_component_d_report.md) and every failed recording
remain preserved.

The investigation found three distinct mechanisms. The old stopped-dwell
failure is already explained by erroneous forward velocity feedback. A new
trial exposed a structural pivot/reference-point mismatch. The timestamp
rejection was traced to cross-topic simulation-clock delivery order. Lifecycle
startup and the C&C logging failure remain intermittent; successful targeted
trials do not clear the original failures.

## Confirmed: the old stopped guard was blocked by forward velocity

The original `component-d-20261222/sim-route-2` recording contains enough
information to identify a blocker without guessing the missing axes:

| Measurement during STOPPING to FAULT | Recorded result |
| --- | --- |
| Window | 2.991 s in recorded ROS time; configured deadline 3 s of monotonic time |
| Canonical odometry samples | 33 |
| Estimated forward velocity | −0.035210 to −0.001848 m/s |
| Samples with forward magnitude above 0.01 m/s | 32/33 |
| Longest consecutive below-limit acquisition span | 0 s: only one sample was below the limit |
| Maximum physical XY speed from native poses | 0.005000 m/s |
| Gateway linear/angular output during the window | Both zero |

The rover did not physically travel backwards at the reported estimated
speed. The existing gateway had issued zero, and physical speed was already
below the provisional stationary limit. Because the full linear norm cannot
be smaller than the magnitude of its forward component, the retained forward
velocity alone proves that a 0.2 s advancing stopped dwell could not pass.
The guard behaved consistently with the input it received.

**Correction to the earlier explanation:** missing lateral/vertical components
prevented a complete six-axis diagnosis, but did not prevent identifying this
forward-velocity blocker. The earlier claim that the offending component was
wholly unknown was too broad.

Canonical velocity is projected from Point-LIO's enriched velocity state; it
is not obtained by differentiating the corrected canonical positions. In the
new full-vector recording, all **723 matched enriched/canonical samples**
agree exactly with the existing model-derived twist projection, maximum
numerical error **0 m/s**. This supports locating the problematic signal
upstream of D's selector/guard, rather than a D velocity conversion bug.

The exact estimator-internal reason for the old velocity bias is **not yet
isolated**. The previously documented stock-actuator/100 Hz IMU aliasing remains
relevant background, not proof that it caused this particular recording.
No localization, IMU, actuator or stopped-threshold change was made.

## Confirmed: the current model turns around its front drive axle

The new `route-cli-1` trial used the same stock model, sensor configuration,
route, gateway, controller and strict authority guards. Lifecycle calls were
issued through the standard ROS CLI as an explicit diagnostic transport
comparison; they still used the existing lifecycle services. No lifecycle
state was fabricated, and each transition had successful acknowledgment plus
state readback.

This trial completed the first FollowPath, passed its fresh stopped dwell,
and completed the first Spin. After Spin, the stopped dwell passed, but the
estimated position guard correctly faulted with
`estimated endpoint outside tolerance`. No connector or later lane was started.
The tracker remained FAULT even after subsequent stopped feedback was verified.

The actual captured URDF places the left/right driven rollers on the front
axle, **0.075 m ahead of `base_link`**. Their parent is `chassis`, connected by
an identity fixed joint to `base_link`. Rear rollers are passive. The offline
expanded-SDF audit independently confirms that native model pose is the
identity canonical `base_link` pose.

| Pivot measurement | Result |
| --- | --- |
| Actual yaw change | 1.603535 rad, about 91.88° |
| Actual `base_link` translation | **0.107339 m** |
| Maximum model-derived front-axle midpoint translation | **0.000618 m** |
| Error predicting final base position from a fixed front axle | **0.000604 m** |
| Estimated position error at fault | **0.096660 m** |
| Approved estimated endpoint tolerance | **0.050000 m**, unchanged |

The front axle stayed nearly fixed while the body center moved around it.
That is a physical reference-point mismatch with the approved stationary
`base_link` pivot sequence. It is not explained away by localization drift:
offline truth shows the approximately 10.7 cm body translation directly.
Even perfect localization would not make this maneuver satisfy the existing
5 cm endpoint guard at the original corner.

This needs a reviewed decision about the simulation drivetrain geometry and
the reference point used for motion. Changing driven rollers, moving body/TF
frames, compensating pivot geometry or relaxing the tolerance would affect
accepted upstream contracts. None was silently selected or implemented.

## Confirmed: future rejection is a simulation-clock delivery-order race

A test-only launch prefix observed the existing `TimeSource.clock_callback`
and selector receive callback. It called the original callbacks without
altering messages, timestamps, policy or ordering. Traces were buffered in
memory and saved at shutdown. Instrumentation can affect scheduling; the same
1 ms rejection had also been observed in the uninstrumented original runs.

`clock-1` retained 50 source requests and 8800 clock callbacks. At the failure:

| Event | Value |
| --- | --- |
| Source command stamp | 7.397000000 s |
| Selector's latest applied `/clock` | 7.396000000 s |
| Command age seen by strict guard | **−1,000,000 ns** |
| Delay until selector applied clock 7.397000000 s | **0.581250 ms of monotonic time** |

The command callback ran before the matching clock-update callback at the
selector. The source had used its current simulation-clock value; the receiver
had not yet applied that update. This is cross-topic/cross-process callback
ordering, not evidence of a manufactured timestamp or wall-clock synchronization
problem. The strict future rule rejected exactly what it was written to reject.

Availability under this rule is therefore unqualified. A remedy needs an
explicit clock-aware validation design decision and tests for genuine future
commands, pause, rewind, age expiry and phase fencing. No future allowance,
restamping, buffering policy or timeout extension was added during investigation.

## Lifecycle startup and logging: still intermittent

Installed middleware is `rmw_fastrtps_cpp` / shared Fast RTPS **8.4.4**;
no middleware-selection or XML-profile override was active. The old Nav2 logs
show configuration work followed by `client will not receive response` from
the middleware response path. In the matching upstream implementation, that
error occurs when the server cannot confirm a match to the client's response
reader within the writer's blocking budget. It is a reply-path failure, not
evidence that RPP parameters were rejected.
[Matching Fast RTPS 8.4.4 source](https://github.com/ros2/rmw_fastrtps/blob/8.4.4/rmw_fastrtps_shared_cpp/src/rmw_response.cpp).

The CLI trial acknowledged and read back all configure/activate/deactivate/
cleanup operations. Two fresh, disarmed trials using the **original rclpy
lifecycle client** also acknowledged all eight transitions per trial. The
failure did not recur in those two attempts. Its exact discovery/load trigger
has not been isolated, so this is not a startup-reliability pass or a reason
to replace the default transport. No automatic blind transition retry was added.

The unchanged `test_gateway_event_logs` was run three times serially with
publication timing and raw gateway logs retained. All three targeted trials
passed and each observed the expected three timeouts. Their timeout warnings
followed deliberate source absence/invalid-command phases. The fourth timeout
from the original whole-suite failure was not reproduced, and its original
raw process output was not fully retained by that test. Its cause remains
unresolved. No assertion or gateway logging behavior was changed; a targeted
pass does not erase the original whole-suite failure.

## Changes and evidence

All navigation runtime, controller, localization, model, sensor and gateway
files were preserved. Changes are additive diagnostic tools and documentation:

| File under `Rover/tests/navigation/` | Purpose |
| --- | --- |
| `analyze_authority_stop.py` | Reproducible offline necessary-condition/physical-speed analysis of the old stopped failure |
| `trace_authority_selector.py` | Test-only callback-order observation, with original selector behavior |
| `investigate_authority_sim.py` | Full enriched/canonical twist and IMU recording; original-versus-CLI lifecycle comparison; disarmed startup-only mode |
| `analyze_authority_diagnostics.py` | Offline clock correlation, twist projection and model-derived pivot geometry |
| `trace_gateway_event_logs.py` | Run original logging assertions while retaining raw output and publication timestamps |

The original uncommitted D implementation was inventoried and snapshotted
before investigation. No existing artifacts were deleted or overwritten.
The original D report is retained with a pointer to this correction/follow-up.
Diagnostic scripts compile, and `git diff --check` passes. The original
229-test navigation regression was not repeated because runtime code was
unchanged; it remains a scoped software result, not physical acceptance.

Ignored evidence root:
`Rover/artifacts/navigation/component-d-investigation-20261222T223724805813Z/`.
Important files/directories:

- `initial-status.txt`, `initial-tracked.diff`, `initial-manifest.json`, `before/`:
  preserved uncommitted starting state.
- `original-stop-analysis-v2.json`: old forward-velocity blocker versus physical
  speed and zero gateway output; the first analysis output is also retained.
- `clock-1/`, `clock-analysis.json`: exact clock/request callback ordering.
- `route-cli-1/`, `pivot-analysis.json`: full vectors, IMU, requests, states,
  native poses, successful lifecycle readbacks, physical pivot and position fault.
- `startup-rpc-1/`, `startup-rpc-2/`: disarmed original-client observations.
- `gateway-1/` through `gateway-3/`: original logging assertions and full logs.
- `process-audit.txt`, final integrity/hash records: cleanup and preservation.

One offline analysis initially assumed each driven joint was directly parented
to `base_link` and stopped at its assertion. The corrected analysis traverses
the model's fixed chassis chain; no geometric dimensions were substituted to
obtain the result. The initial middleware introspection also queried an absent
convenience attribute; the actual installed clock callback and RMW version were
still inspected. Neither attempt generated physical acceptance evidence.

Example reproduction, inside the sourced Jazzy container from `Rover/`, with
fresh output paths and serial runs:

```bash
python3 tests/navigation/analyze_authority_stop.py \
  artifacts/navigation/component-d-20261222/sim-route-2 --output NEW-STOP.json
python3 tests/navigation/investigate_authority_sim.py --output artifacts/navigation/NEW-CLOCK
python3 tests/navigation/investigate_authority_sim.py --route --lifecycle-cli \
  --output artifacts/navigation/NEW-ROUTE-DIAGNOSTIC
python3 tests/navigation/investigate_authority_sim.py --startup-only \
  --output artifacts/navigation/NEW-STARTUP
python3 tests/navigation/analyze_authority_diagnostics.py clock \
  artifacts/navigation/NEW-CLOCK --output NEW-CLOCK-ANALYSIS.json
python3 tests/navigation/analyze_authority_diagnostics.py route \
  artifacts/navigation/NEW-ROUTE-DIAGNOSTIC --output NEW-PIVOT-ANALYSIS.json
python3 tests/navigation/trace_gateway_event_logs.py --output artifacts/navigation/NEW-GATEWAY-LOGS
```

The simulator uses isolated domain 219 and unique partitions; logging tests use
their original domain 173. No production dependency, clock profile, IMU rate,
actuator response or navigation tolerance was changed. Native truth was read
only after runtime, never supplied to control/localization. The existing
container was restored to its initial stopped state after cleanup.

## Next decision

Review the drive-axle/body-reference mismatch first: it is a structural barrier
to the approved 5 cm pivot endpoint gate even with accurate localization.
Separately decide how to handle simulation-clock callback ordering and how to
qualify stopped-velocity evidence. Investigating the estimator-internal bias
and intermittent middleware/logging behavior remains bounded follow-up work.
Keep the current guards and failed evidence visible until those decisions are
approved. **No E/F/G work or D acceptance follows from this investigation.**
