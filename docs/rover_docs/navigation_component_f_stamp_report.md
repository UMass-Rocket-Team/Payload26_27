# Navigation F · Repeated command stamps

The [earlier route fault](navigation_component_f_cadence_report.md)
reported a duplicate or regressing stamp. That recording did not
contain the rejected candidate. A new disconnected experiment
reproduced the fault and identified two ways the action plugins
could publish a repeated stamp.

## FollowPath

The recording fixture paused TF and odometry for 94.83 ms after
motion began. The controller continued at 40 Hz. Cycles 48 and 49
both used the same pose, goal and map generation 42. The command
stamp was 17.630 s on both cycles. The second publication followed
the first by 24.71 ms. The selector received all 52 bound candidates
in publication order. It accepted the first 17.630 s command and
rejected the second, then disarmed. The controller published the
same stamp a third time on generation 43.

The [controller](../../Rover/src/rover_map_bridge/cpp/actions.cpp)
now remembers the last published pose stamp for the current
goal. Reusing the pose produces the existing empty checked command
and a zero velocity return. A backward stamp fails the action.
Changing the map does not reset the pose check. A different goal
starts a new sequence. This check applies to the UUID-aware
controller used by F.

The follow-up trace held two cycles at 17.280 s, then published
again at 17.370 s. All 31 bound commands reached the selector in
order with increasing stamps. The selector remained armed.

## Spin

The first post-Track route passed expiry and obstacle cancellation
but faulted during the first pivot. The selector logged a duplicate
or regressing Spin stamp. A separate 86.67 ms pause in clock
publication reproduced four Spin publications at 19.250 s. Only
the first had an active grant in that trace. The selector stayed
armed. A separate regression run recorded four publications at
17.360 s.

Spin now holds at zero when the clock repeats the last command
stamp and fails on a backward stamp. Each new Spin action starts
with an empty stamp history. The selector still rejects duplicate
and regressing moving commands. Neither plugin changes the
original stamp or refreshes a watchdog by replaying a command.

The [gateway regression](../../Rover/tests/navigation/f/test_gateway.py)
pauses the relevant input for each action, requires a hold, checks
that the selector stays armed and verifies a later moving command
with a fresh stamp. It uses 40 Hz for the two action loops only.
The [diagnostic recordings](../../Rover/artifacts/navigation/f-stamp-hqGgAsr7/)
include the original traces, source copies, diffs and failed runs.
The test fixture uses synthetic pose feedback with a recording sink.

## Installed build

Both repeated-stamp cases passed. All 337 navigation regression
tests and the 13 snapshot and planner tests passed. The final
three-case chain passed with 40 Hz action loops and map mirror,
10 Hz perception and the 20 Hz gateway. The production rates
were unchanged.

The route completed eight actions with a verified stop. The
0.75 m rejoin error was 12.91 mm. The 2.4 m endpoint error was
10.73 mm and heading error was 0.0053°. The obstacle case
reached BLOCKED 689.38 ms after detection. Renewal loss cut off
moving requests by the original deadline. All three cases ended
at zero downstream output.

The separate gateway expiry, takeover and Spin tests passed.
The selector-death test first failed its requirement to observe
motion after process death. The observer saw a zero request
4.66 ms after confirmed death and zero output after 31.92 ms.
The gateway logged its watchdog later. A fresh attempt observed
the watchdog ramp and reached zero after 439.62 ms. The failure
and retry remain separate in `gateway-final` and `selector2`.

The two repeated-stamp paths are addressed. This single completed
route leaves the earlier selection-response delay unresolved.
D and integrated F remain partial. No drivetrain or Gazebo ran.
The container returned to stopped.
