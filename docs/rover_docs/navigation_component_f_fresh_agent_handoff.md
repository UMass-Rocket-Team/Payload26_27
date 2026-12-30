# Navigation handoff · Component E to F

December 29, 2026 · `Payload26_27` · ROS 2 Jazzy and Gazebo Harmonic

**Start with a read-only review of Component F.** The lead has asked for
a handoff. E passed its disconnected planning and action tests. D remains
partial. The next decision is how to integrate the detour sequence with
an executive and independent command authorization. Explain the proposed
design and first test gate before changes. Wait for approval to implement F.

## Checkout and evidence

Use the existing host checkout at `/home/adi-sath/Payload26_27`. It was
on `navigation` at `9db2c29c1d52afddc827efe6adcd483a3326c3c9` with
**uncommitted E work**. The earlier D checkpoint was `6f204b6`. The
current commit includes E0. Preserve tracked changes, untracked files,
ignored recordings and overlays. Do not reset, clean or rebuild over
the evidence. A clean clone lacks the working E implementation.

The modified paths at this checkpoint were

- `Rover/src/rover_map_bridge/{CMakeLists.txt,package.xml,cpp/actions.cpp}`
- `Rover/src/rover_perception/{CMakeLists.txt,package.xml}`
- `Rover/tests/navigation/e0/{sink.py,test_actions.py}`
- `Rover/tests/perception/test_costmap_ros.py`

The new paths were the [planner](../../Rover/src/rover_map_bridge/cpp/local_planner.cpp),
its [header](../../Rover/src/rover_map_bridge/include/rover_map_bridge/local_planner.hpp),
the [planner tests](../../Rover/tests/navigation/e/test_detour.cpp),
the [test-only C++ binding](../../Rover/tests/navigation/e/detour_fixture.cpp),
the [action fixture](../../Rover/tests/navigation/e/test_detour_actions.py)
and the [E report](navigation_component_e_report.md). This handoff is
also new. Check for subsequent edits before proceeding.

Read the [MVP plan, especially F and the review gates](navigation_mvp_handoff.md#f--navigation-supervision-progress-and-faults),
the [E report](navigation_component_e_report.md), the [E0 report](navigation_component_e0_report.md)
and the [wheel-only report](navigation_component_d_wheel_report.md).
The earlier [D to E0 handoff](navigation_component_e0_fresh_agent_handoff.md)
contains the original wheel verification procedure. Its restart point
predates the E0 and E work.

| Scope | Verified result | Open boundary |
| --- | --- | --- |
| A–C | Reference, route geometry and isolated Nav2 tracking passed their documented tests. | The reference is deployment-relative. Keep the ordered route immutable. |
| D | Wheel-only Gazebo passed seven functional stages, including one full route with nine verified stops and zero uncommanded motion samples. | Integrated feedback remains unresolved. Endpoint error 1.204 m and p95 cross-track 1.040 m exceeded 0.100 m limits. No repeatability or obstacle clearance claim. |
| E0 | The guarded rolling map, raw snapshot mirror, Spin and FollowPath adapters passed disconnected tests. | Generation agreement is required at the sink. Real sensing and braking remain unqualified. |
| E | The combined regression reported 151 tests, zero errors, failures or skips. The disconnected rig completed four pivots and three legs and verified all seven stops. | The fixture integrates accepted twists into synthetic odometry. It has no live drivetrain, gateway, Gazebo physics or independent truth. |
| F | Design review is next. | No integrated executive, independent autonomous lease or deployed action-to-command binding yet. |

The successful E run rejoined the first lane at estimated
`(0.71697, -0.03070)` m for target `(0.75, 0)`. Error was 45.1 mm
and 0.0013° against 50 mm and 5° limits. The 0.997 m plan bypassed
0.75 m of nominal route. Its 66.8 mm calculated clearance used the
inflated grid. The 131.6 mm gap to synthetic point returns describes
the kinematic trace. Neither is a measured physical safety margin.

The blocked case detected a new obstacle on leg one at generation 81,
123.5 ms after injection. It cancelled the action, verified a 200 ms
simulated and 276 ms wall dwell and accepted no later command. This is
fixture detection time. Actual stopping distance is still unknown.

## Verify before changing anything

The host had about 11 GiB free. The Jazzy container `thirsty_easley`
was stopped. Run this read-only check from the host. It checks the saved
results and wheel hashes without launching ROS or Gazebo.

```bash
cd /home/adi-sath/Payload26_27
git status --short --branch
git rev-parse HEAD
df -h .
docker inspect -f '{{.State.Status}}' thirsty_easley
python3 -B - <<'PY'
import hashlib, json
from pathlib import Path
root = Path('Rover/artifacts/navigation')
e = root/'e-actions-20261229'
def read(path):
    return json.loads(path.read_text())
assert '151 tests, 0 errors, 0 failures, 0 skipped' in (e/'regression3.log').read_text()
cases = e/'regression3-actions'
ok = cases/'test_detour_actions_rejoin_0'
blocked = cases/'test_detour_actions_blocked_0'
actions = read(ok/'actions.json')
assert [a['source'] for a in actions] == ['spin','track']*3 + ['spin']
assert all(a['status']==4 and a['error']==0 for a in actions)
assert all(min(a['dwell'].values()) >= 200 for a in actions)
result = read(ok/'rejoin.json')
assert result['position_error_m'] <= .05 and abs(result['yaw_error_rad']) <= .087267
fault = read(blocked/'blocked.json')
stops = read(blocked/'actions.json')
assert len(stops)==2 and stops[-1]['status']==5 and min(stops[-1]['dwell'].values()) >= 200
assert not any(event['event']=='accept' and event['wall_ns'] >= fault['wall_ns']
               for event in read(blocked/'sink.json'))
assert not any((s['v'] or s['w']) and round(s['t']*1e9) >= fault['ros_ns']
               for s in read(blocked/'samples.json'))
print(result, fault)
wheel = root/'wheel-demo-20261229T0930Z'
v = read(wheel/'verification.json')
assert v['manifest']=='13e460afbe59'
assert set(v['scores'])=={'ready','ready2','lane1','lane2','left','right','route'}
for stage, digest in v['scores'].items():
    folder = wheel/f"{stage}-{v['manifest']}"
    path = folder/'score.json'
    assert hashlib.sha256(path.read_bytes()).hexdigest()==digest
    score = read(path)
    assert score['status']=='PASS' and all(score['checks'].values())
    assert read(folder/'command-audit.json')['uncommanded_moving_samples']==0
    if stage=='route':
        assert score['accuracy']=='MISS' and len(score['segments'])==9
        assert len(score['rest_intervals'])==10 and all(r['passed'] for r in score['rest_intervals'])
print(v['native']['physical_route_objectives'])
PY
```

For a fresh no-motion regression after approval, use the [E reproduction commands](navigation_component_e_report.md#boundary-and-reproduction).
The container workspace is `/workspaces/Payload26_27/Rover`. Start
from a stopped `thirsty_easley`, source `/opt/ros/jazzy/setup.bash`
and `install/local_setup.bash`, and use a new output directory.
The existing underlay supplies `rover_navigation` and `rover_control`.
If modifying either, build the changed package into the new overlay
as well. Use `--base-paths src`, local discovery, serial tests and
fresh logs. Return the container to its original state. The saved
action overlay and evidence are in `Rover/artifacts/navigation/e-actions-20261229/`.
Keep `run1`–`run6`, both failed combined regressions and their
evidence alongside `regression3-actions/`. The planning-only
batch is `Rover/artifacts/navigation/e-detour-20261229/`.

## What to carry into F

**Map and planning.** The [perception launch](../../Rover/launch/perception/costmap.launch.py)
sets `track_unknown_space=false` by default at runtime, by lead
decision. The pinned YAML still contains the historical setting.
Unmarked space is assumed free. Ray and footprint clearing stay
disabled. Keep markings until rolling eviction. A 255 cell in a raw
snapshot still blocks the swept check, as do costs 253 and 254.
Do not use an initial display grid or a diagnostic heartbeat as
evidence of current sensing.

The [guarded producer](../../Rover/src/rover_perception/cpp/local_costmap.cpp)
publishes `/perception/map_snapshot` from a 12 × 12 m, 2 cm rolling
`odom` grid at up to 10 Hz. The [mirror](../../Rover/src/rover_map_bridge/cpp/layers.cpp)
publishes `/navigation/e0/applied`. Check complete snapshot equality,
epoch, generation, stamps, steady receipt age, padded footprint,
live TF and pipeline state. Use `/perception/pipeline_status` and
`/perception/costmap_status` for current evidence. The throttled
`/diagnostics` stream alone is insufficient.

The [action plugins](../../Rover/src/rover_map_bridge/cpp/actions.cpp)
produce [CheckedCommand](../../Rover/src/rover_map_bridge/msg/CheckedCommand.msg)
on `/navigation/e0/track` and `/navigation/e0/spin`. Each candidate
contains the map epoch and generation, pose and stamped twist. The
[test sink](../../Rover/tests/navigation/e0/sink.py) independently checks
the swept footprint and a 0.5 m arc. A changed map withdraws the old
candidate. A matching late mirror cannot revive a rejected command.
FollowPath discards a twist when a new snapshot arrives during
computation. Spin holds zero for a bounded clock or startup delay.
Do not bypass these checks with ordinary Nav2 velocity output.

Use the [E fixture](../../Rover/tests/navigation/e/test_detour_actions.py)
as executable evidence. The passing profile used a 20 Hz mirror,
10 Hz perception and a 50 mm extra tracking reserve. The planner
default reserve is zero. The fixture recalculates each outgoing
tangent from the verified stopped pose and keeps the planned corner.
Use the unchanged nominal segment ID and separately record bypassed
distance. Preserve the committed side while valid. The Python sink,
pybind wrapper and synthetic feedback loop are test infrastructure.
The C++ planner is the reusable implementation.

**Authority.** Inspect [CommandAuthority](../../Rover/src/rover_navigation/python/authority.py),
the [ROS selector](../../Rover/src/rover_navigation/python/authority_ros.py),
[SegmentTracker](../../Rover/src/rover_navigation/python/tracking.py)
and the [action client](../../Rover/src/rover_navigation/python/tracking_ros.py).
The D selector currently accepts plain stamped twists on
`/navigation/input/track` and `/navigation/input/spin`. Its existing
lease can be refreshed by accepted traffic. F needs an **independent
executive authorization expiry** even if Nav2 keeps publishing.
The E0 candidate carries map identity but no action ID. An action
callback token alone cannot identify delayed velocity traffic.

Preserve the sole selector output `/rover/cmd_vel` and the sole
gateway output `/diff_drive_controller/cmd_vel`. Keep manual/scripted
takeover, revocation, cancellation, explicit rearm and the original
watchdogs. Maintain 250 ms maximum authority and command age without
stacking timeouts, 300 ms evidence bounds, and 200 ms stopped dwell
on both clocks after acknowledgement at 0.01 m/s and 0.03 rad/s.
Keep the wheel-only profile separate. Its isolated odometry path
does not supply perception. Simulator truth stays offline.

## First F decision and stop point

Propose where the executive runs and how the selector verifies a
fresh action-bound, generation-bound authorization alongside the
original candidate. Explain who owns each publisher, how stale or
conflicting messages are rejected, and how a dead executive forces
zero without a new command. Review whether the C++ planner needs
an internal interface to the Python executive. Do not silently
choose a new backend or copy the Python test harness into runtime.

Recommend a first gate using a disconnected command sink and a
deterministic executive state machine. Start disarmed. Test readiness,
explicit start, stop and settle, a detour and rejoin, cancellation,
manual takeover, clock rewind, stale TF or map, and an executive
that dies while Nav2 keeps sending valid commands. Measure fault to
zero separately from physical stopping. Preserve distinct BLOCKED,
FAULT, CANCELLED and COMPLETE outcomes. Stop for review before any
implementation, driving, production changes or G validation.

## Paste into a fresh chat

```text
Continue rover navigation from docs/rover_docs/navigation_component_f_fresh_agent_handoff.md.
Verify the saved checkpoint and preserve the uncommitted E work, wheel-only prototype and recordings.
Keep D partial. Begin with F design only. Explain how the executive will supervise detours and how the selector will stop if authorization expires while Nav2 keeps publishing.
Propose the first disconnected tests and wait for my review before making changes or driving.
```
