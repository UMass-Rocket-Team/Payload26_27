# Navigation F · Controller and mirror cadence

December 30, 2026. The disconnected full chain completed the
eight-action detour and nominal continuation twice with the
controller, Spin and map mirror at **40 Hz**. The gateway stayed
at 20 Hz and perception at 10 Hz. The fixture integrated only the
gateway's limited commands into synthetic odometry. The earlier
[20 Hz controller and mirror](navigation_component_f_callback_report.md)
stalled before rejoin with the same kind of feedback.

## Why change the upstream cadence

The [fixed-stream replay](../../Rover/artifacts/navigation/f-ticks-nOAqGNMg/sweep.cpp)
starts each of the seven earlier recordings at its first gateway
tick. It preserves every actual receipt, including the invalid zero,
and invokes the unchanged C++ limiter on a regular schedule. The
first tick offset advances in 0.1 ms steps across a whole timer
period. Each recording uses one continuous timer across its actions.
There were 13 complete three-second progress windows. The replay
integrates the held output in steady time and scores 50 mm or 5°.
It also measures the time until the last nonzero output ends after
the final stop request or expiry injection.

| Gateway rate | Windows meeting progress | Offsets passing all 13 | Longest final stop |
| --- | ---: | ---: | ---: |
| 20 Hz | 3,591 / 6,500 | 0 / 500 | 550.35 ms |
| 40 Hz | 1,575 / 3,250 | 0 / 250 | 525.45 ms |
| 50 Hz | 1,252 / 2,600 | 0 / 200 | 480.35 ms |
| 100 Hz | 585 / 1,300 | 0 / 100 | 453.57 ms |

The replay keeps the input stream fixed, including map withdrawals.
It cannot predict how a new trajectory changes future commands.
A faster timer sampled more of the intervening zeros. At 40 Hz
the first stalled translation reached at most 40.88 mm across
all offsets. At 20 Hz it could reach 231.32 mm, but only 106 of
500 offsets cleared 50 mm. This led to testing a shorter wait
for a fresh candidate after map agreement.

## Disconnected trials

The [fixture](../../Rover/artifacts/navigation/f-ticks-nOAqGNMg/test_chain.py)
sets the three upstream rates together in temporary ROS parameters.
The tests retain immediate withdrawal, fresh goal-bound grants,
the 250 ms command and authorization limits, 300 ms evidence
limits, 200 ms stopped dwell on both clocks and the original
progress, action and acceleration limits. The real C++ gateway
is the sole downstream publisher. Only the recording fixture
subscribes. The runtime source and launch defaults stayed unchanged.

| Traced continuation | Actions | Rejoin error | Endpoint error | Heading error | Minimum gap to original returns |
| --- | ---: | ---: | ---: | ---: | ---: |
| continuation40 | 8 | 12.03 mm | 7.31 mm | 0.0027° | 148.51 mm |
| continuation40b | 8 | 13.69 mm | 10.58 mm | 0.0062° | 148.15 mm |

Both runs recorded the 0–0.75 m bypass and reached COMPLETE
with a verified stop on the 2.4 m lane. The first three seconds
of their three detour translations covered 253–332 mm when rounded
to the nearest millimetre, with 11–22 zero targets per 60 ticks.
The previous failed translation in continuation1 covered 29.37 mm
with 37 zeros. Median withdrawal-to-fresh-command intervals for the
six translations ranged from 26.40 to 33.59 ms. The trial changed
three rates together, so it does not isolate their individual effects.

| Traced interruption | Injection to BLOCKED decision | Gateway zero after stop trigger | Verified stop after trigger | Gap to new returns |
| --- | ---: | ---: | ---: | ---: |
| blocked40 | 206.52 ms | 497.69 ms | 721.82 ms | 23.27 mm |
| blocked40b | 114.86 ms | 443.63 ms | 670.48 ms | 35.55 mm |

The first obstacle run received a controller abort with error 106.
The blocked map withdrew motion before terminal acknowledgement.
The second run explicitly revoked the goal. The stop trigger in the
table is the blocked map receipt in the first run and the executive's
revoke issue in the second. Both held the stopped dwell and credited
no bypass. The gap estimate uses the fixture's padded disk and
the injected points projected from the pose at injection. The rover
travelled 63.06 and 50.69 mm from injection to rest. The faster
profile reached nearly 0.15 m/s and required a longer ramp than the
earlier slow run.

The traced expiry run stopped with the executive paused. No nonzero
request arrived after expiry. Across all five traces the limiter
replayed **2,245 ticks** with zero error. There were no overflows,
watchdog events or clock rewinds. No new nonzero command followed
the final revocation or terminal acknowledgement. The trace matched
4,923 gateway receipts to 4,926 selector publications, including
ambiguous repeated keys. Two moving publications were absent from
the gateway trace. The stop checks used actual callback order.

## Installed selector and gateway

The [uninstrumented fixture](../../Rover/artifacts/navigation/f-ticks-nOAqGNMg/test_untraced.py)
passed renewal loss and obstacle cancellation. Its first continuation
faulted before any motion. The first selection response took 575.78 ms
and returned an expired-or-future rejection. A second selection used a
generation the selector had never accepted. It was rejected too. The
recording contained no selected command and all 46 downstream samples
were zero. The exact cause of the initial response delay is unresolved.

The unchanged retry completed all eight actions. Rejoin error was
13.79 mm, endpoint error 13.53 mm and heading error 0.0109°.
The [readiness variant](../../Rover/artifacts/navigation/f-ticks-nOAqGNMg/test_ready.py)
adds a read-only status request before selection. It checks for a
disarmed selector with a ready map and a response within 250 ms.
Only the status query can be repeated. No failed selection is retried.

The three readiness cases received their initial status replies in
50.67–52.82 ms. All first selections succeeded in 1.69–11.03 ms.
Expiry and obstacle cancellation passed. Continuation stopped on
the first translation after the selector logged a duplicate or
regressing stamp. The rejected candidate is absent from the
subscriber recording. The selector disarmed and the executive
received a renewal refusal. No further moving request appeared after
revoke issue. The downstream observer saw zero 411.98 ms later.

A [traced repeat](../../Rover/artifacts/navigation/f-ticks-nOAqGNMg/test_ready_trace.py)
reached the third pivot. Candidate 3269 carried a Spin stamp of
38.400 s when the selector clock read 38.390 s. The selector rejected
the command and issued zero. The gateway received zero 1.10 ms
later and reached zero output after 538.09 ms. The renewal was
refused, revoke and terminal requests were acknowledged and the
executive stopped in FAULT. All 518 ticks replayed exactly. The
fixture checked publisher ownership at startup. Its additional
ownership file was skipped by the readiness return. This failure
is distinct from the duplicate or regressing stamp in the preceding
run.

## Decision

Three of six feasible runs completed. The other three stopped on
authority checks. All four expiry cases and all four blocked cases
passed. The 40 Hz profile is a candidate for further testing.
The full chain still needs repeatable authorization and clearance
validation. The next targeted experiment should capture controller
pose acquisition, candidate stamps and selector clock delivery on
the same timeline. Test whether the producer can wait for a fresh
pose and a current clock before emitting a checked candidate.
Keep the strict selector checks and original acquisition stamps.

The [run directory](../../Rover/artifacts/navigation/f-ticks-nOAqGNMg/)
contains all attempts, fixture diffs, checksums, replay sources,
per-case metrics and the [phase table](../../Rover/artifacts/navigation/f-ticks-nOAqGNMg/phases.csv).
The earlier [isolated checks](navigation_post_d_verification.md)
remain separate. D and integrated F remain partial. The container
returned to stopped.

To repeat the readiness test in the Jazzy container from Rover,
use the saved overlay and a new pytest output directory.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
base=artifacts/navigation/post-d-XJ12Z5bR
out=artifacts/navigation/f-ticks-nOAqGNMg
source "$base/install/local_setup.bash"
export PYTHONPATH="$PWD/tests/navigation/f:$base/build/rover_perception:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=217
export F_TEST_RATE=40 F_TEST_MIRROR=40
python3 -B -m pytest -p no:cacheprovider -q --tb=short \
  --basetemp "$(mktemp -d artifacts/navigation/f-ready-XXXXXXXX)" "$out/test_ready.py"
```
