# Navigation verification after D

December 30, 2026. This run separates the map bridge (E0), obstacle
avoidance (E), and supervision and command authority (F). The tests
use known poses, synthetic obstacles and disconnected command sinks.
The [wheel-only D accuracy miss](navigation_component_d_wheel_report.md)
does not enter any of these scores. No drivetrain, Gazebo, Point-LIO
or wheel-derived pose participated.

## E0 · Map and collision checks

Both C++ snapshot tests and all 23 Python checks passed. The direct
callback cases controlled map and candidate order. They exercised
conflicting generations, stale evidence, missing TF, invalid grids,
replay, rewind and blocked cells. The two stationary Jazzy action
cases used synthetic LiDAR returns with the real perception pipeline.

| Action | First blocked map after injection | Result |
| --- | ---: | --- |
| Spin | 76.63 ms | Collision ahead, no later accepted command |
| FollowPath | 98.24 ms | Sink withheld motion, no later accepted command |

The FollowPath test cancels a still-active goal during cleanup. The
sink's refusal and the action's terminal result are separate checks.
The map profile treats unmarked cells as free and disables clearing.

The [independent geometry check](../../Rover/artifacts/navigation/post-d-XJ12Z5bR/geometry.py)
compared the swept corridor against a numerical trajectory with 0.5 mm
steps and distance to the actual cell square. It covered four headings,
stationary turns, straight travel, left and right curves, a tight curve
and costs 252–255. The 1,200 cases include repeated stationary samples.
All 573 hard-cell intersections were rejected. There were 30 additional
conservative rejections with a positive geometric gap. All cost-252
cases passed. The check uses the synthetic rectangular footprint from
the planner tests.

## E · Obstacle avoidance and rejoin

All 11 planner tests passed. A separate sweep exercised the real C++
planner directly on 180 synthetic maps. It varied six headings, three
grid offsets and two tracking reserves. Each of the single obstacle,
cluster, left barrier and right barrier cases returned 36 detours.
All 36 full walls returned blocked. All one-sided barriers selected
the open side. Every returned path revalidated and ended on its
requested rejoin point. The sweep checked forward progress, lateral
limits and clearance along the full path, including between waypoints.

| Extra reserve | Detours | Smallest gap to a hard cell square |
| --- | ---: | ---: |
| 0 mm | 72 | 10.35 mm |
| 50 mm | 72 | 60.23 mm |

The independent estimate of the planner's conservative clearance
agreed within 0.001 mm. The separate action fixture uses the model's
134.93 mm padded disk radius, the 50 mm reserve and a 20 Hz mirror.
It integrates accepted commands at 10 ms intervals with synthetic
odom and matching TF. It sends no velocity to the gateway.

The seven-action rejoin passed. The target was (0.75, 0) m and the
stopped pose was (0.71442, −0.03316) m. Position error was **48.63 mm**
and heading error was **0.034°** against 50 mm and 5°. The largest
translation error was 48.72 mm. Every action met the 200 ms dwell
on both clocks. The independently measured minimum gap between
the moving padded disk and the two original returns was 132.01 mm.
That point-return gap differs from the planned 66.77 mm clearance
to inflated grid cells.

The second run injected an obstacle during the first translation.
The planner invalidated the path after 68.48 ms. The action stopped
with 210 ms simulated and 278.60 ms wall-clock dwell. No subsequent
command was accepted or integrated and no later leg started.

## F · Executive and authority

All 42 controlled-clock tests passed. The executive handled progress,
stale data, stop acknowledgement, continuous dwell, rejoin tolerance,
manual takeover, restart and cancellation independently of Nav2.
The separate Jazzy cases used the UUID-aware test controller and
synthetic pose feedback. The executive process-kill case held the
pose stationary. It rejected six candidates after the last renewal
deadline with no nonzero output after expiry. The separate paused
executive and manual takeover/resume cases passed.

The F obstacle case detected the new obstruction 55.87 ms after
injection and reached verified BLOCKED 233.63 ms later. The first
translation was cancelled. No bypass was credited or further goal
sent. The direct command sink had no gateway in this test.

The separate rejoin case completed seven actions, rejected the
earlier goal's replay and recorded the bypass from 0 to 0.75 m.
The stopped pose was (0.72452, −0.02390) m with 34.93 mm position
error and 0.053° heading error. The next nominal goal was prepared
but held at ARMING. The closest padded disk gap to the original
returns was 132.79 mm.

The full single-lane continuation completed all eight actions and
verified the final stop. At the last pivot the position error at
rejoin was 49.34 mm, only 0.66 mm inside tolerance. The executive
continued along the original route from 0.75 m and reported COMPLETE.
The final pose was (2.35268, −0.000003) m for a target of (2.4, 0) m.
Endpoint error was 47.32 mm and heading error was 0.0043°. The
closest gap to the initial returns was 131.75 mm.

## F · Selector and gateway separately

All five motion-limiter tests passed. Four independent ROS cases
held the pose stationary. The selector and gateway passed renewal
loss, manual takeover, Spin revocation and selector process death.
Each ended with zero downstream output. When the selector died, the
gateway continued to accelerate against the last request until the
source watchdog expired. The recording peaked at 0.0752 m/s and
first reached zero 483.45 ms after confirmed process death. This
measures a commanded stop with the last request held for the
watchdog interval. The stationary fixture cannot measure braking.

## Decision

**All 95 selected tests passed**, plus the two independent geometry
sweeps. E0 and E passed their isolated checks. F passed its isolated
supervision and gateway checks. The [full F chain](navigation_component_f_callback_report.md)
still has an independent progress failure with synthetic feedback.
Map withdrawal and gateway tick alignment can stall the route even
with exact pose input. The direct-sink continuation leaves little
position margin for additional tracking error. D and integrated F
remain partial. Physical clearance, stopping and navigation accuracy
require separate evidence.

The next experiment should isolate gateway timing with a fixed,
recorded candidate stream and compare progress and stopping across
tick phases before testing a change in the closed loop. Keep the
existing withdrawal, freshness, stop and progress gates. This
verification changed no runtime code, limits or launch settings.

## Evidence

The [run directory](../../Rover/artifacts/navigation/post-d-XJ12Z5bR/)
contains the fresh Jazzy overlay, per-case logs and recordings,
the [geometry sweep](../../Rover/artifacts/navigation/post-d-XJ12Z5bR/geometry.py),
and the [pose audit](../../Rover/artifacts/navigation/post-d-XJ12Z5bR/audit.py).
The stored arrays in `paths.json` and `arcs.json` include the
individual cases. The fixture logs and `audit.log` retain the
measured results. Each ROS case ran separately with a new pytest
output directory. The container returned to stopped.

From the Jazzy container's Rover directory, source the underlay and
the fresh overlay. Use a new directory for each repeated test.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=artifacts/navigation/post-d-XJ12Z5bR
source "$out/install/local_setup.bash"
export PYTHONPATH="$out/build/rover_perception:$PYTHONPATH"
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
sha256sum -c "$out/checksums"
python3 -B "$out/audit.py" e-rejoin e-blocked f-process f-expiry f-manual \
  f-blocked f-rejoin f-continuation gw-expiry gw-spin gw-takeover gw-selector
```

For a new geometry sweep, copy `geometry.py` into a fresh directory
and run the copy there. It writes both JSON files next to the script.
The C++ tests are `test_snapshot`, `test_detour` and `test_motion`
under the corresponding package build directories. The Python cases
are in `tests/navigation/test_executive.py` and the `e0`, `e` and
`f` test directories, excluding `test_chain.py` from this isolated run.
