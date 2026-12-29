# Navigation E0 · Map integration review

December 29, 2026. **E0 no-motion integration passed for the tested
profile.** The guarded perception producer, controller costmap layer,
Spin and FollowPath adapters and disconnected command sink were exercised
together. Review before detours, command authority or driving. D remains partial.

## Policy and ownership

The lead approved free-by-default unmarked space for the deployment-style
prototype. The [perception launch](../../Rover/launch/perception/costmap.launch.py)
sets `track_unknown_space=false` in the effective parameters. The shared
YAML still describes the original conservative baseline. The wheel runner
hashes all YAML inputs, including that file, so the override lives in launch.
The YAML hash still matches the archived manifest. Direct use of the YAML
without this launch path retains the old policy.

The 12 × 12 m rolling grid in `odom` has 600 × 600 cells at 0.02 m.
New cells start free, including occluded areas. A later marking sets the
obstacle to 254 and the existing layer inflates it. Empty scans, projected
rays and footprint overlap cannot erase the marking. Rolling eviction
can remove it. An initial all-free display grid carries no navigation
validity. The assumed free space includes areas a scan missed.

The [perception host](../../Rover/src/rover_perception/cpp/local_costmap.cpp)
publishes complete [snapshots](../../Rover/src/rover_map_bridge/msg/Snapshot.msg)
on `/perception/map_snapshot` after successful guarded updates at up to
10 Hz. The original display grid runs at 5 Hz and may repeat old data.
The audited subclass reads the stock marking buffer before and after the
update. Both readings must match the latest forwarded observation stamp.
This checks buffer membership, with no per-point deposition guarantee.
The map lock protects the copy of cells, origin, dimensions, resolution
and padded footprint. The message carries pose, observation and update
times, lifecycle epoch and generation. Activation, deactivation and loss
of validity issue invalid generations. Health reports alone cannot
refresh a snapshot.

The [bridge](../../Rover/src/rover_map_bridge/cpp/layers.cpp) is a sole
Nav2 plugin for a fixed-size, non-rolling controller grid. It adopts
the producer's exact origin and replaces every cell. A second rolling
window would shift the grid again using a different pose. The layer
checks frame, footprint, dimensions, pose, timing and generation.
It uses a 300 ms age limit and a 50 ms future tolerance for observation
and pose. Invalid input at the next update makes the layer non-current
and fills the grid with lethal costs. The applied snapshot accessor
identifies the last matching generation. This is a map-level result.
There is no command-authority connection in this test.

## Evidence

The initial `rover_map_bridge` and `rover_perception` regression reported
112 tests, zero errors, failures or skips before the action adapters.
The final combined regression reported **136 tests, zero errors, failures
or skips**, including 23 action and sink checks. All seven saved D score
hashes still matched. The Jazzy container was returned to stopped.

The [layer tests](../../Rover/tests/navigation/e0/test_snapshot.cpp)
loaded the plugin into an installed Jazzy Costmap2DROS instance. Four
complete grids covering every byte value, including 255, matched across
four origins. There were **zero mismatches across 1,440,000 cells** and
zero metadata differences in the checked snapshots. The test also
rejected startup without input, replay, a truncated grid, a changed
footprint, stale acquisition, wrong frame, invalid origin and pose,
future update, wrong resolution, explicit invalidation, expiry and
deactivation. The 310 ms expiry probe checked the next manual update.
No end-to-end stop latency was measured.

The [perception tests](../../Rover/tests/perception/test_costmap_ros.py)
confirmed a free-to-lethal transition, graded inflation, persistence,
rolling eviction, acquisition stamp agreement and invalidation after
observation or TF loss. The [health tests](../../Rover/tests/perception/test_health_ros.py)
covered paused startup, pause and recovery, and latched rewind.
The isolated unsafe clearing control reproduced the earlier false clear.

**Spin discrepancy.** The installed collision checker accepted a new
footprint with an older free grid. When the corresponding lethal grid
arrived, the same pose was rejected. The test supplied the two inputs
directly to the stock subscribers. This is a reproducible checker
result without a Spin action. The stock interfaces do not carry a
shared generation through the collision check.

## Action integration

The [action plugins](../../Rover/src/rover_map_bridge/cpp/actions.cpp)
run in the installed Jazzy servers under the isolated test profile.
Spin retains the Nav2 action lifecycle, goal initialization, limits
and feedback. Its stock collision method is nonvirtual, so the adapter
overrides the cycle. It pins a complete immutable snapshot, tests every
cell square intersecting the disk swept by the padded footprint and
rechecks the generation before emitting a candidate. This covers a
full rotation and can reject a partial turn that would fit.

FollowPath runs stock regulated pure pursuit under the map lock.
The adapter checks the applied snapshot before and after computing
the twist. If a newer grid is awaiting installation, it emits a zero
cycle. RPP copies the input pose header, so the adapter checks that
header and identifies the body-relative twist as `base_link` in the
candidate, retaining the original stamp. ControllerServer separately
assigns the base frame and its publication time. The unbound output
goes to an isolated discard topic.

The [checked command](../../Rover/src/rover_map_bridge/msg/CheckedCommand.msg)
contains the epoch, generation, pose and stamped twist. The
[test sink](../../Rover/tests/navigation/e0/sink.py) compares the full
producer and applied snapshots, checks the selected source, live TF,
pipeline status and acquisition times, then independently checks a
conservative disk along a 0.5 m commanded arc or a pivot. Costs 253–255
block the swept area. The 0.5 m horizon is provisional. Every new
generation withdraws any previous authorization. A delayed matching
grid cannot revive a rejected command. The sink records decisions in
memory and has no motion publisher.

Initial action attempts exposed three timing issues. A scan could still
be in DDS when the host inspected the marking buffer. The host now
waits for confirmation before updating. A pending snapshot could
arrive between the server's current-map check and controller computation.
That cycle now returns zero. The throttled diagnostics heartbeat was too
slow for 300 ms evidence checks. The pipeline now provides
`/perception/pipeline_status` at up to 20 Hz for subscribers, with the
acquisition stamp checked independently. The original health timeouts
and diagnostics cadence remain in place.

The [action tests](../../Rover/tests/navigation/e0/test_actions.py)
ran the perception pipeline with stationary odometry and TF and two
synthetic LiDAR returns. Each action produced a free-map candidate.
Spin then returned collision ahead. FollowPath candidates were blocked
by the independent corridor check and the test cancelled the goal.
No candidate was accepted after the blocked map arrived. The test
also exercised delayed delivery, replay, inconsistent cells and
footprints, invalidation during checking, stale acquisition and TF,
clock rewind and conflicting inputs.

| Run | First blocked map after injection | First withdrawal after injection |
| --- | ---: | ---: |
| Spin, 0.13 m obstacle | 25.944 ms | 25.946 ms |
| FollowPath, 0.38 m obstacle | 76.497 ms | 76.498 ms |

These are single stationary trials from `actions7` in
`Rover/artifacts/navigation/e0-actions-20261229/`. The first withdrawal
in each trial occurred at the blocked generation. In general an ordinary
map change may withdraw a command earlier. The figures measure software
decisions, with no gateway, drivetrain or braking measurement.

## Review boundary

The next decision is whether to begin E's local detour planning and
rejoin tests using the validated snapshots. The current sink is a test
harness. It has no selector lease, action identity or mission executive.
Generation changes can interrupt continuous authority. The planner,
command-path integration, true physical stopping margin and live
performance remain open. The earlier 0.712 m first detection does not
establish sufficient braking distance.

No driving, detours or hardware trials were run. The D wheel demo and
recordings remain available. Its one completed route missed the physical
endpoint and cross-track targets.

## Reproduction

The action build and logs are under `Rover/artifacts/navigation/e0-actions-20261229/`.
The first build hit a C++ name collision with `std::bind`. The next
configuration needed the new action test file. Both were resolved.
The initial action trials are retained under `actions1` through `actions4`.
The early direct marking injection could race the next pipeline scan,
so `actions7` uses the regular LiDAR input and records the actual
classification output. See `actions7/*/timing.json`, `sink.json` and
`regression1.log`.

The earlier layer-only build and logs are under
`Rover/artifacts/navigation/e0-20261229T204432Z/`. The first layer test
used an inactive test publisher. After activation it passed. The first
Spin probe emitted TF warnings. The repeated probe used a static
transform and zero lookup wait, with the same mismatch result.
See `layer1.log`, `layer3.log`, `layer4.log`, `map1.log`,
`health1.log` and `regression1.log`.

From the Jazzy container's Rover directory, use a fresh output directory.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=$(mktemp -d artifacts/navigation/e0-XXXXXXXX)
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_perception \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$out/install/local_setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=217
colcon --log-base "$out/log-test" test --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_perception \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base "$out/build" --verbose
```
