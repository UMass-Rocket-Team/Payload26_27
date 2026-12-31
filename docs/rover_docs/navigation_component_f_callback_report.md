# Navigation F · Gateway callback timing

December 30, 2026. **D and F remain partial.** The disconnected
[timing experiment](navigation_component_f_timing_handoff.md) reproduced
the gateway output exactly on **1,961 ticks** across seven usable traces.
The feasible run completed five actions and stalled on the third
translation. The gateway repeatedly sampled a zero target between
map generations. The limiter then decelerated before it could build
enough speed. The test used synthetic odometry and the existing
20 Hz gateway, with no drivetrain or Gazebo.

## Results and decisions

The uninstrumented baseline passed renewal loss and obstacle cancellation.
It faulted on the first pivot's phase deadline at 17.45° of final yaw
change. The traced runs also passed renewal loss and obstacle cancellation.
Their different progress illustrates the timing sensitivity. These runs
do not establish the effect of instrumentation on success probability.

| Run | Outcome |
| --- | --- |
| expiry1 | The diagnostic tried to validate a zero-stamped candidate after the selector had ignored it. The trace crashed. Retained and excluded. The retry records raw stamp fields. |
| expiry2 | Passed. The executive paused in TRACK and the independent selector expired authorization. |
| blocked1, blocked2, blocked4 | Completed the pivot, then faulted on progress before the obstacle injection point. |
| blocked3 | Stopped on selected-source expiry before injection. The gateway also rejected a stale zero during an earlier disarmed interval. |
| continuation1 | Five successful actions, then a cancelled translation. No rejoin, bypass credit or final lane completion. |
| blocked5 | Passed. The injected obstacle caused cancellation and verified BLOCKED with no subsequent goal. |

The first diagnostic compile failed because the trace class and the
limiter's friend declaration used different namespaces. The isolated
build now uses the same class for both. The production source hashes
matched after the experiment. The tests launched separate diagnostic
executables directly from the artifact directory.

## First three seconds of each active phase

Pose is synthetic progress from the last sample before activation to
the last sample before the window end. Translation projects displacement
onto the starting heading. Pivot progress uses the wrapped yaw change.
Windows end early at a transition or the expiry injection. The initial
nominal TRACK in each detour attempt went directly to planning before
dispatch and had no active motion. The executive uses its own matched
feedback and progress checks. The table measures the fixture samples.

Zero counts fresh zero targets at actual ticks. Replaced counts nonzero
receipts superseded before a tick sampled them, with a later tick in
the same window. Accel gives speed-increasing ticks and the longest
consecutive streak. Grant and fresh give median milliseconds from raw
map withdrawal to a new grant and first moving publication for the
same generation. Only turnovers during motion with both events enter
those medians. The number of matched turnovers appears in parentheses.

| Run | Phase | Duration s | Pose | Zero / ticks | Replaced | Accel / streak | Grant / fresh ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| expiry2 | Track | 0.059 | 0 mm | 0/1 | 0 | 1/1 | — |
| blocked1 | Pivot | 3 | 36.26° | 23/60 | 15 | 37/6 | 28.39 / 39.44 (28) |
| | Track | 3 | 8.73 mm | 48/60 | 23 | 12/1 | 27.50 / 69.06 (24) |
| blocked2 | Pivot | 2.426 | 49.57° | 10/49 | 1 | 22/8 | 31.90 / 40.93 (20) |
| | Track | 3 | 20.83 mm | 38/60 | 15 | 22/2 | 32.69 / 62.94 (27) |
| blocked3 | Pivot | 3 | 20.92° | 26/60 | 13 | 34/4 | 33.33 / 51.32 (25) |
| | Track | 2.410 | 8.92 mm | 39/48 | 16 | 9/2 | 28.72 / 78.85 (19) |
| blocked4 | Pivot | 3 | 30.04° | 26/60 | 22 | 34/4 | 23.14 / 32.22 (27) |
| | Track | 3 | 6.02 mm | 52/60 | 25 | 8/1 | 34.66 / 75.71 (25) |
| continuation1 | Pivot 1 | 3 | 23.39° | 27/60 | 19 | 33/2 | 21.32 / 35.40 (26) |
| | Track 1 | 3 | 158.17 mm | 27/60 | 12 | 33/2 | 30.06 / 56.22 (25) |
| | Pivot 2 | 3 | 17.20° | 28/60 | 6 | 32/2 | 27.27 / 63.55 (28) |
| | Track 2 | 3 | 132.07 mm | 27/60 | 4 | 33/2 | 33.83 / 68.61 (24) |
| | Pivot 3 | 3 | 12.60° | 28/60 | 0 | 32/2 | 33.76 / 81.32 (27) |
| | Track 3 | 3 | 29.37 mm | 37/60 | 22 | 23/2 | 33.59 / 49.54 (26) |
| blocked5 | Pivot | 3 | 43.38° | 25/60 | 3 | 35/4 | 34.78 / 70.01 (26) |
| | Track | 2.890 | 97.47 mm | 29/57 | 24 | 28/2 | 26.30 / 31.90 (24) |

The first blocked translation sampled 48 map-turnover zeros. All 35
moving publications reached the gateway. Its peak was 0.01519 m/s
against a 0.15 m/s request. In the feasible run the two progressing
translations reached 0.1054 and 0.1059 m/s. The last reached only
0.0453 m/s. Of its 37 zero ticks, 35 matched map turnover and two
matched unavailable map or health evidence. The last leg had a shorter
median wait for fresh motion than either successful leg. The placement
of those gaps relative to the timer matters. The 50 mm and 5° minima
remain in force.

## Stop timing

Times in milliseconds from detection, except expiry2 which uses the
injection. Selection and gateway receipt are the first subsequent
zero request. Gateway is the first zero output tick. Terminal is
the executive's remote terminal acknowledgement. Faults have
zero-output and cancellation evidence without a new verified dwell.

| Run | Selection | Receipt | Revoke ack | Gateway | Terminal | Verified |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| expiry2 | 2.10 | 2.20 | teardown | 31.84 | — | — |
| blocked1 | 0.44 | 0.62 | 19.20 | 44.92 | 69.60 | — |
| blocked2 | 0.40 | 0.50 | 7.90 | 26.89 | 59.31 | — |
| blocked3 | 0.42 | 0.53 | 19.43 | 41.29 | 70.58 | — |
| blocked4 | 0.40 | 0.51 | 17.66 | 1.32 | 28.08 | — |
| continuation1 | 0.39 | 0.48 | 18.06 | 90.34 | 59.48 | — |
| blocked5 | 1.22 | 1.35 | 18.28 | 4.26 | 29.67 | 249.40 |

Blocked5 detected the obstacle 159.00 ms after injection. Stationary
evidence began after terminal acknowledgement. The dwell lasted
209.02 ms steady and 200 ms simulated. In continuation1 a nonzero
output at 40.32 ms was the limiter ramping down against a zero target.
No new moving request was published or received after revoke issue
in these stops or after the expiry deadline. In expiry2 the last grant
expired 243.94 ms after injection. The selector logged heartbeat
expiry and continued publishing zeros. The final synthetic displacement
was 0.60 mm including the stop.

Blocked3 uses local revoke issue as detection. The executive observed
two moving commands 250.41 ms apart. The second observation came
1.55 ms after revoke issue. The selector had published it 3.72 ms
before issue and the gateway had received it 3.61 ms before issue.
The next tick sampled zero. A delayed observer receipt can therefore
look like a late command. The earlier trial 10 observation remains
unresolved because that recording lacks callback timestamps.

## Trace and replay checks

The isolated [diagnostic directory](../../Rover/artifacts/navigation/f-trace-AsC9zMG2/)
contains the source copies, diffs, hashes, baseline, pytest logs,
recordings and per-run metrics. Each gateway trace holds up to 32,768
events and each selector trace up to 65,536. Both flush on shutdown.
All seven usable runs had continuous sequence numbers, zero overflow,
single publisher ownership and one downstream subscriber at startup.
The gateway used steady time and Linux CLOCK_MONOTONIC. Python used
monotonic nanoseconds in the same container. Gateway tick timestamps
preceded publication by at most 0.453 ms. All 1,133 accepted renewals
fell between executive issue and response receipt. Matched publication
and receipt times had nonnegative delays.

The selector published 2,977 messages. The gateway received 2,952.
Matching original stamps and velocities gave 2,761 unique matches and
191 ambiguous receipts with repeated keys. The gateway missed 23
disarmed zeros and two moving publications, one on blocked2's pivot
and one on continuation1's last translation. Both runs retain their
actual receipt order. The first blocked stall had no missing commands.
The selected observer had 176 ambiguous receipts and the downstream
observer had seven. The observers ran for shorter intervals than the
publishers. These counts include startup and teardown.

The [replay](../../Rover/artifacts/navigation/f-trace-AsC9zMG2/replay.cpp)
uses the original motion header from startup, including the first
zero-duration tick, exact steady intervals, header decisions and
invalidation. Maximum error was **0** on both axes. No rewind occurred.
Blocked3 had one 347.19 ms tick interval while disarmed, a watchdog
event and a zero with a 310 ms old header. The gateway rejected it
and remained stopped. No active window sampled an expired target.

Using subscriber times in the earlier replay method produced 11.50 mm
instead of 9.06 mm of commanded travel in blocked1's translation,
23.21 instead of 6.03 mm in blocked4 and 91.45 instead of 164.03 mm
in continuation1's first translation. The latter's downstream integral
was 164.21 mm. Independent receipt delays can change which target a
reconstructed tick samples even when the recorded limited outputs
integrate closely. The actual pose uses simulated time.

## Review gate

The next proposed experiment is to measure whether coordinating fresh
map agreement, renewal and candidate dispatch with gateway ticks can
reduce the zero windows. A separate candidate is a faster controller
cadence to reduce the wait for a fresh command after a grant. Both need
review and repeated disconnected fault and route checks. Keep immediate
withdrawal, original headers, independent watchdogs and the existing
progress and dwell gates. No runtime change was made. The saved D, E
and F checkpoint passed again and the Jazzy container returned to stopped.
