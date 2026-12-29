# Navigation handoff · Component D to E0

December 29, 2026 · `Payload26_27` · ROS 2 Jazzy and Gazebo Harmonic

**Leave D partial. The recommended next step is Navigation E0, the map
interface between perception and navigation.** The user wants to move
forward with a working prototype and can defer accuracy and performance
work. The latest request was to write this handoff. E0 has not started.
If the new chat authorizes E0, use that scope. Otherwise begin with a
read-only review and explain the decision before implementing anything.

Read the E0 and gate sections of the [navigation MVP plan](navigation_mvp_handoff.md)
and the [wheel-only report](navigation_component_d_wheel_report.md).
The earlier instructions to resume Point-LIO timing work belong to the
[integrated D investigation](navigation_component_d_fresh_agent_handoff.md).
There is no need to resume that experiment to design E0.

## What works

| Component | Evidence and boundary |
| --- | --- |
| [A](navigation_component_a_report.md), [B](navigation_component_b_report.md), [C](navigation_component_c_report.md) | Passed their documented reference, geometry and isolated Nav2 tracking checks. |
| D command path | Nav2 FollowPath or Spin → selector → `/rover/cmd_vel` → existing gateway → `/diff_drive_controller/cmd_vel`. Keep one publisher at each command boundary. |
| D wheel-only prototype | Two disarmed runs, two 2.4 m lanes, isolated left/right turns and **one** full route passed functional checks. The original sensor-integrated gate remains open. |
| E0 onward | E0 establishes map ownership and validity. E handles detours and rejoining. F supervises execution and faults. G validates integration, repeatability and performance. Mission Manager is separate. |

The demo uses measured wheel positions on 12 distributed contact joints.
The drive owns `odom → base_link` and publishes `/diff_drive_controller/odom`.
The test harness forwards the serialized messages unchanged to `/odom`.
Point-LIO, body odometry, IMU and LiDAR are off only in this isolated
profile. The production localization path retains its original ownership.
Keep simulator truth offline for scoring.

The three 2.4 m lanes and two 0.8 m connectors ran in order with four
turns and nine physically verified stops. No uncommanded motion was
detected. Final observation lasted 6.101 wall seconds. The isolated 90°
turns measured +76.39° and −76.35°. **Endpoint error was 1.204 m and
p95 cross-track error was 1.040 m** against 0.100 m limits. Physical
lane coverage, repeated full routes and obstacle clearance remain unproven.
The [integrated trials](navigation_component_d_feedback_report.md) also
showed delayed feedback and erroneous stopped-velocity estimates. CPU
contention is a plausible contributor. Faster compute alone is unproven.

Preserve the zero-on-goal-entry plugin, Nav2 stopped check, selector
clock checks, watchdogs, cancellation, progress limits and fault stops.
The 15 mm/s exception is confined to acknowledged single-lane final
settling. Route transitions use 10 mm/s and 0.03 rad/s with at least
200 ms dwell on both clocks after acknowledgement. Keep the six-second
observation. Any changed motion setup needs fresh qualification.

## Verify the checkpoint first

The host checkout was on `navigation` at `6f204b61c95760c3854266fd365c396783d50e85`.
That commit includes the wheel runner, launch files, tests and reports.
Preserve any local edits and the ignored recordings, overlays and
clock bridge under `Rover/artifacts/navigation/`. A fresh clone is insufficient.
Do not clean or reset this checkout. After cache cleanup about 10.5 GiB
was free. Recheck before builds or launches.

Run this read-only check on the host. It verifies recorded scores and
their hashes without starting ROS, Docker or Gazebo.

```bash
cd /home/adi-sath/Payload26_27
git status --short --branch
git rev-parse HEAD
df -h .
python3 -B - <<'PY'
import hashlib, json
from pathlib import Path
base = Path('Rover/artifacts/navigation/wheel-demo-20261229T0930Z')
def read(path):
    return json.loads(path.read_text())
v = read(base/'verification.json')
key = v['manifest']
assert key == '13e460afbe59'
stages = ('ready', 'ready2', 'lane1', 'lane2', 'left', 'right', 'route')
assert set(v['scores']) == set(stages)
for stage in stages:
    folder = base/f'{stage}-{key}'
    file = folder/'score.json'
    assert hashlib.sha256(file.read_bytes()).hexdigest() == v['scores'][stage]
    score, audit = read(file), read(folder/'command-audit.json')
    assert score['status'] == 'PASS' and all(score['checks'].values())
    assert audit['uncommanded_moving_samples'] == 0
    if not stage.startswith('ready'):
        assert score['observation_s'] >= 6
    print(stage, score['status'], score.get('accuracy'), score['coverage'])
assert [a['source'] for a in audit['actions']] == ['track','spin']*4 + ['track']
assert len(score['segments']) == 9 and score['accuracy'] == 'MISS'
assert len(score['rest_intervals']) == 10  # disarmed plus nine stops
assert all(r['passed'] for r in score['rest_intervals'])
print(v['native']['physical_route_objectives'])
PY
```

The [reproduction section](navigation_component_d_wheel_report.md#reproduction)
has the independent rescoring procedure and exact fresh-run commands.
The container `thirsty_easley` was returned to its stopped state. Inside,
work from `/workspaces/Payload26_27/Rover`, source
`/opt/ros/jazzy/setup.bash` then `install/local_setup.bash`. Use
`colcon build --base-paths src` or `colcon test --base-paths src` with
the relevant package selection.
Keep new experiments in fresh output directories. The earlier batches
`wheel-demo-20261229T010251Z` and `wheel-demo-20261229T0925Z` retain the
failed dwell timing and stale startup feedback respectively.

## E0 first decision

**How will the controller, Spin and future planner use the same validated
map?** The wheel demo supplies an all-free synthetic map. Perception
marks obstacles and retains unknown space. Substituting one topic for
another can discard raw costs or leave consumers using different grids.

Inspect these paths relative to `Rover/` before choosing an approach.

| Where | What to check |
| --- | --- |
| `tests/navigation/nav2_fixture_config.py`, `run_authority_sim.py`, `tracking_fixture.py` in the same directory | The test map is `/navigation_c_fixture/fixture_map`. The static layer has unknown tracking off. Inspect the raw costmap and footprint consumed by Spin. Preserve this fixture as the D baseline. |
| `config/perception/costmap.yaml`, `launch/perception/costmap.launch.py`, `src/rover_perception/cpp/local_costmap.cpp` | The guarded rolling map uses `odom`, 12 × 12 m, 0.02 m cells, 10 Hz updates, 5 Hz full publications, a 0.01 m padded footprint and 0.20 m inflation. Keep lifecycle and ownership fixes. |
| `src/rover_perception/cpp/perception_health.cpp`, `local_costmap.cpp` | Trace `/diagnostics`, `perception/pipeline`, `perception/costmap` and `/perception/costmap_status`. Healthy data can still miss obstacles. Check actual acquisition age and map updates independently of diagnostic heartbeats. |
| [Perception D](perception_component_d_report.md), [E](perception_component_e_report.md), [F](perception_component_f_report.md) | Clearing caused a false clear. Near-field detection and stopping margin remain unqualified. These are separate perception gates. |

1. Inspect the installed Jazzy Nav2 costmap interfaces and identify who
   owns each grid. Compare direct consumption of the authoritative map
   with a lossless snapshot bridge. Specify how to match one generation
   of raw cells, origin, frame, footprint, acquisition time and validity.
   Surface any required custom layer or other structural change for review
   before implementing it. Do not create a second perception pipeline.
2. Start with deterministic synthetic maps and no motion. Test known free,
   unknown, graded inflation and lethal cells, rolling origin shifts,
   malformed or partial updates, stale inputs, missing TF, lifecycle
   transitions and clock rewind. Require exact raw grid and metadata
   agreement. A stale or inconsistent map must inhibit execution.
3. Unknown space blocks execution by default. Keep ray and footprint
   clearing disabled. A marking-only map cannot establish a free corridor.
   Keep any opt-in unknown traversal confined to a separately reviewed
   controlled simulation. Synthetic free cells cannot qualify real sensing.
4. Report the proposed interface, tests, measured discrepancies, limitations
   and next decision. Stop at E0 for review before E detours, motion trials,
   F, G or any production change.

## Starter prompt for the next chat

```text
Continue rover Navigation from docs/rover_docs/navigation_component_e0_fresh_agent_handoff.md.
Keep D partial and preserve the wheel-only demo, recordings and production
defaults. Start with the read-only checkpoint verification. Focus on E0
only. Explain in plain language how perception and Nav2 currently handle
the map, inspect the installed interfaces, and recommend how every consumer
can use the same validated map. Give me a concrete no-motion test plan.
Stop for my review before structural changes, implementation or driving.
```
