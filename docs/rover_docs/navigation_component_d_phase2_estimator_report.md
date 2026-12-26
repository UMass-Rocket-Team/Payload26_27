# Navigation D Phase 2 estimator comparison and stationary qualification

December 25, 2026, Eastern time. **Fresh stationary set PASS. Paused for
Phase 3 review.** The overall delivery goal remains incomplete and Component D
remains PARTIAL. No driving, lane, turns, full route or default change ran.
The [previous checkpoint](navigation_component_d_phase2_lidar_report.md)
records the failed bridge-only set.

The approved experiment isolated Point-LIO's Fast DDS participant. Its
effect on every endpoint of that process is part of the intervention.
The clock, IMU and LiDAR bridge profiles stayed fixed. Evidence root **E2**
is `Rover/artifacts/navigation/d-estimator-phase2-20261226T000031307104450Z/`.

## Diagnostic batch

Three serial, aided, disarmed attempts requested 15 seconds after readiness.
The analysis includes startup through the first estimator latch, collector
error or collection end, whichever applied. Every raw recording extends
through teardown. No attempt was retried.

| Attempt | Result | Longest intake wait ms | Max clock / IMU / LiDAR publication ms | Matched IMU takes | Scan receipts / drains | Intake / filter peaks |
| --- | --- | ---: | --- | ---: | ---: | ---: |
| `estimator-loopback-1` | FAIL before window, controller configure timeout | 13.823 | 4.565 / 5.856 / 1.482 | 20,466 | 224 / 224 | 54 / 106 |
| `estimator-loopback-2` | COLLECTED 15.021 s | 12.830 | 6.449 / 2.825 / 7.038 | 19,337 | 213 / 213 | 45 / 109 |
| `estimator-localhost-reversal` | FAIL before window, IMU processing age | 333.658 | 3.936 / 3.006 / 0.621 | 1,397 | 15 / 15 | 28 / 108 |

The first attempt's controller server logged configuration and creation of its
FollowPath controller. The one-shot configure request failed to complete at the
client within 15 s. A later lifecycle query found the server inactive.
The behavior server was still unconfigured, so its cleanup deactivation also
failed. All recorded child processes exited with code 0. No estimator latch
occurred before the collector error at steady 365422109025 ns. A clock call
at 23.703 s crossed that cutoff and took 0.181 ms. Neither sensor publication
crossed any cutoff. There were no unmatched publication starts. The second
attempt acknowledged all controller and behavior lifecycle operations.

The first failure remains a **startup risk**. The recordings do not establish
whether the response was delayed or lost, or why. The stationary runner uses
`start_actions=False`, so it cannot clear this risk. The full diagnostic observer
journals also include incomplete startup coverage. For example, the first
observer recorded 22,901 ROS IMUs against 23,701 native by cutoff. Take counts
refer to the separately instrumented estimator intake from its first take.
They do not imply full independent-observer capture.

### What failed on reversal

- After the 3.199 s IMU, dedicated intake TID 2247 waited in `rcl_wait` from
  steady 413257707857 to 413591365680 ns. It used 7.750 microseconds of CPU.
  All 60 samples observed the thread asleep in `futex_do_wait`. The wait ended
  **98.528 microseconds after the latch**. The next successful take had stamp
  3.200 s. No stamp jump was measured through this latch.
- The main thread had an overlapping phase 4 interval of 310.387 ms with
  0.076 ms CPU. At its next drain ten already received IMUs exceeded the
  unchanged 150 ms age limit. The oldest was 3.190 s, with 348.819 ms steady
  age and only 9 ms ROS age. Phase 3 of the estimator loop latched at
  413591267152 ns, ROS 3.199 s. This local phase number describes input drain.
- During the wait up to the latch, independent observers saw 291 native and
  288 ROS IMUs, 216 ROS clock receipts and three clouds. ROS clock reached
  3.489 s. Last estimator scan received and drained was 3.182 s. Integration
  reached 3.181999999 s. Full and canonical odometry for that scan arrived
  after latch. Short bridge spans and continued observer traffic distinguish
  this event from the earlier LiDAR publication block.

The reversal reproduces a long intake wait together with delayed main-thread
processing. The two loopback observations had no such wait or age latch.
This supports the bounded test-only intervention. The exact blocking call on
the main thread, lock ownership and a causal link to SHM remain unproven.
The reversal failed on processing age. Earlier original-policy failures
also included stamp jumps. No universal cure or failure rate follows from
these samples.

## Fresh stationary qualification

One complete control and two aided attempts ran serially after the strict
runner changes. All three used the same estimator, procedure, four profiles
and original clock instrumentation. Only the designated wheel-aid setting
varied. The diagnostic publication and intake probes were absent.

| Attempt | Result | ROS window s | IMUs native / received / callbacks | Peak ROS / steady age ms | Peak intake | Canonical samples | Valid / applied rest updates |
| --- | --- | --- | --- | --- | ---: | ---: | --- |
| `stationary-control` | PASS | 5.837–14.941 | 9105 / 9105 / 9105 | 35 / 37.695 | 39 | 100 | aid off |
| `stationary-aided-1` | PASS | 7.574–16.538 | 8965 / 8965 / 8965 | 32 / 43.361 | 47 | 98 | 33 / 33 |
| `stationary-aided-2` | PASS | 6.100–14.788 | 8689 / 8689 / 8689 | 47 / 51.379 | 47 | 95 | 31 / 31 |

Each predefined wall window lasted at least 10.021 s. Across 26,759 samples
the scorer found zero missing, duplicate or future callbacks, maximum native
spacing 1 ms, and zero integration gaps or overlaps. Peak canonical linear
speeds were 0.000024970, 0.000000733 and 0.000000849 m/s respectively.
Both aided geometry windows had a maximum coverage gap of 273 ms.
The original pre-identity scorer from L2 independently returned the same
three passes and numerical results. The exact configuration guard and
three-partition prerequisite check passed in isolation. See
`independent-check.json` and both sets of `*-score.json` files.

## Implementation and actual transport

The source diff against the entry tree is E2/`phase2-source.diff`.
Under `Rover/tests/navigation/`, the isolated launch helper sets the estimator
XML, SYSTEM_DEFAULT discovery and disabled XML writer QoS only on the
`rover_point_lio` child. The optional `--estimator-participant-profile` is
supported by the diagnostic and strict runners. The latter requires the
tested bridge profiles and exact fixture. The helper binds XML and middleware
library identities into scoring and motion prerequisites. Production launch,
vendor code, backend, timestamps, QoS, queues, 150 ms and 256-sample limits,
seed 42, 1,000 Hz validation rate, scan settings and safety guards are unchanged.

- The XML passed the installed Jazzy Fast DDS schema before wiring. All 18
  pre-diagnostic tests and 19 final targeted tests passed, including isolation,
  reversal and identity rejection. See `schema.json`, `isolation.log` and
  `qualification-tests.log`.
- All six actual audits passed. Loaded binary and library hashes, process
  environments, XML copies, SHM threads and UDP bindings were checked for all
  four processes. All intervened DDS receiver ports were loopback-only with
  no observed SHM threads. Point-LIO reversal restored LOCALHOST, wildcard UDP
  and SHM. The LiDAR publisher remained BEST_EFFORT and VOLATILE. Graph depth
  is unknown, with the original configured depth retained. All recorded
  authority statuses were disarmed and every request list was empty.
- The first audit encountered three pre-exec Python launchers with LOCALHOST
  before the bridges applied XML. They had no DDS threads or sockets. The
  corrected audit retains portless startup and teardown samples separately,
  rejects any such gap inside the active interval and checks every active
  receiver. Two transient process-read errors remain in the control and
  second aided network logs. All four active snapshot ranges bracketed each
  qualifying window. Sampling cannot establish continuous socket behavior.
- E2/`review.json`, `reversal-detail.json`, `*-intake.json` and
  `*-analysis.json` hold failure-aligned evidence. Use `verified-batch-review.json`
  for the aggregate. The earlier `batch-review.json` missed the collector-error
  cutoff on diagnostic 1. The corrected version uses that cutoff and agrees
  with the individual analysis. No run was repeated.

## Reproduction and review gate

The exact invocations, source hashes and generated launch files are in
`*-command.json`, `protocol.json`, `stationary-protocol.json` and each trial.
The diagnostic helper predates the strict binding additions. Its exact source
was saved in each diagnostic directory. These commands describe the executed
sequence in the existing container. The recorded scripts reject reused
destinations. Preserve all originals and use a fresh path for any authorized
future run.

```bash
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source /workspaces/Payload26_27/Rover/install/local_setup.bash
E2=artifacts/navigation/d-estimator-phase2-20261226T000031307104450Z
python3 -m pytest -q tests/navigation/test_{clock_bridge_trial,wheel_aid_scoring,delivery_input_analysis}.py
python3 -B "$E2/run-comparison.py"
python3 -B "$E2/audit_transports.py" estimator-loopback-1 estimator-loopback-2 estimator-localhost-reversal
for name in estimator-loopback-1 estimator-loopback-2 estimator-localhost-reversal
do
  python3 -B tests/navigation/analyze_delivery_inputs.py "$E2/$name" --output "$E2/$name-analysis.json"
done
python3 -B "$E2/align-intake.py"
python3 -B "$E2/review.py"
python3 -B "$E2/reversal-detail.py"
# After adding the strict opt-in and running the final tests
python3 -B "$E2/run-stationary.py"
python3 -B "$E2/audit_stationary.py" stationary-control stationary-aided-1 stationary-aided-2
python3 -B "$E2/verified-batch-review.py"
```

E2 retains all six recordings and generated estimator logs. All 1,138 cloud
files matched their manifest hashes. Original logs were restored. The existing
`thirsty_easley` container returned to stopped, PID 0, exit code 0.
See `closeout.json` and `final-changes.json`.

**Next decision** is review of the original first lane only. The exact
stationary prerequisites passed. No lane behavior has been validated on this
configuration. After explicit review, preserve the four profile arguments
and estimator from `stationary-aided-2-command.json`. The main fidelity
report is `stationary-aided-2-score.json` and its two companions are
`stationary-control-score.json` and `stationary-aided-1-score.json`.
Recheck every identity before motion. Any relevant change requires fresh
qualification. If lifecycle readiness fails, retain the failed attempt and
investigate the request and response timing before changing any guard.
No automatic retry, wider route, turns, default adoption or E/F/G.
