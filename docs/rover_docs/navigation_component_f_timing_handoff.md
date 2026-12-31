# Navigation F · Handoff for gateway timing and detour progress

December 30, 2026 · Payload26_27 · ROS 2 Jazzy

**Resume with a disconnected timing experiment.** The full F chain is
working through authorization, cancellation and stopping. The feasible
detour still fails to make reliable progress through the gateway. D and F
remain partial. The next useful experiment is to trace the actual gateway
callbacks alongside selector decisions, then reconstruct the limiter
outputs from those events. The offline replay already establishes why
timing is worth investigating.

The lead asked for a handoff and left the continuation approach open.
Use the existing checkout and proceed with the diagnostic below. Stop
for review before altering withdrawal behavior, controller rates,
watchdogs, defaults or acceptance criteria, connecting a drivetrain,
driving in Gazebo or starting G. Keep a short result and decision log.

## Checkout and checkpoint

The host checkout is `/home/adi-sath/Payload26_27`, branch
`navigation`, HEAD `0d0d47a244ebfe5ccb19cdc5cb12b8d8fe70160f`.
Commit `c65acd4` includes E and the initial disconnected F state machine.
The branch advanced during this handoff. The new HEAD includes the F
integration, timing replay and reports. Only this handoff was untracked
at the final checkpoint.
The [older F handoff](navigation_component_f_fresh_agent_handoff.md)
describes the preceding checkout. Its evidence verification still works.
The recordings and overlays are local ignored artifacts. Use this checkout.

The checkout had about 11 GiB free. The container `thirsty_easley`
was stopped. The container workspace is `/workspaces/Payload26_27/Rover`.
Preserve tracked edits, untracked files and all ignored recordings and
overlays. Avoid reset, clean, checkout, stash, pruning or rebuilding into
an existing artifact directory. Check for subsequent user edits first.

The F integration commit changed these existing paths

- `Rover/src/rover_map_bridge/{CMakeLists.txt,package.xml,cpp/actions.cpp,msg/CheckedCommand.msg}`
- `Rover/src/rover_navigation/{CMakeLists.txt,package.xml,python/authority_ros.py,python/autonomous.py,python/executive.py,python/reference_ros.py,python/tracking.py}`
- `Rover/src/rover_perception/CMakeLists.txt`
- `Rover/tests/navigation/{e/test_detour_actions.py,e0/sink.py,e0/test_actions.py,test_executive.py}`
- `Rover/tests/perception/test_costmap_ros.py`

The commit added `Rover/src/rover_map_bridge/include/rover_map_bridge/goal_source.hpp`,
`Rover/src/rover_navigation/python/{autonomous_ros,corridor,executive_ros}.py`
and all seven files in `Rover/tests/navigation/f/`. The new reports are
`docs/rover_docs/navigation_component_f_{ros,process,gateway,chain,timing}_report.md`.

Run these read-only checks on the host. The Python block runs the saved
E and D verification and checks the newer F artifacts. Read the embedded
verification block in the older handoff before running it.

```bash
cd /home/adi-sath/Payload26_27
git status --short --branch -uall
git rev-parse HEAD
git diff --check
df -h .
docker inspect -f '{{.State.Status}}' thirsty_easley
python3 -B - <<'PY'
import csv, json
from pathlib import Path
doc = Path('docs/rover_docs/navigation_component_f_fresh_agent_handoff.md').read_text()
exec(doc.split("python3 -B - <<'PY'\n")[1].split('\nPY\n')[0])
root = Path('Rover/artifacts/navigation')
chain = root / 'f-chain-5Ilriu8e'
for run, case, state in [(6, 'continuation', 'FAULT'), (9, 'expiry', 'TRACK'),
                         (10, 'blocked', 'BLOCKED'), (10, 'continuation', 'FAULT')]:
    folder = chain / f'run{run}' / f'test_chain_{case}_0'
    data = json.loads((folder / 'chain.json').read_text())
    assert data['states'][-1][1] == state
    assert not data['bypassed']
    if case == 'expiry':
        assert 'executive authorization expired' in (folder/'autonomous_selector.log').read_text()
        last = max(x['issued_ns'] for x in data['requests'] if x['op']=='renew' and x.get('ok'))
        assert not any(x['v'] or x['w'] for x in data['selected'] if x['ns'] >= last+250_000_000)
    if case == 'continuation':
        assert data['states'][-1][3] == 'no progress'
    assert not any(data['downstream'][-1][k] for k in ('v','w'))
    print(run, case, data['states'][-1], data['pose'])
phase = root / 'f-phase-20261230-r4'
summary = json.loads((phase/'summary.json').read_text())
assert len(summary)==11 and sum(x['zeros'] for x in summary)==296
assert sum(x['maps'] for x in summary)==296
assert all((x['observed']>=x['threshold'])==(x['receipt_replay']>=x['threshold']) for x in summary)
offsets = json.loads((phase/'common_offsets_ns.json').read_text())
assert {k:len(v) for k,v in offsets.items()}==dict(fixed=148,variable=132)
with (phase/'phases.csv').open() as stream:
    assert sum(1 for _ in csv.DictReader(stream))==11011
assert (phase/'phases.csv').read_bytes()==(root/'f-phase-20261230-r3/phases.csv').read_bytes()
print('F timing checkpoint verified')
PY
```

The expiry case ends in `TRACK` in the executive log because the test
suspends executive callbacks. The independent selector's expiry log
and the selected/downstream observations establish the stop.

## What has passed

Read the [MVP plan](navigation_mvp_handoff.md#f--navigation-supervision-progress-and-faults),
[chain report](navigation_component_f_chain_report.md) and
[timing report](navigation_component_f_timing_report.md) first.

| Scope | Established result |
| --- | --- |
| D | The [wheel-only prototype](navigation_component_d_wheel_report.md) passed all seven functional stages. Its one full route had nine verified stops. Endpoint error 1.204 m and p95 cross-track 1.040 m exceeded the 0.100 m limits. Integrated feedback remains unresolved. |
| E | The [planner and action tests](navigation_component_e_report.md) passed 151 tests. The synthetic detour rejoined within 45.1 mm. A new obstacle triggered cancellation and a verified stop. |
| F before the gateway | The [state machine](navigation_component_f_report.md), [ROS integration](navigation_component_f_ros_report.md) and [process tests](navigation_component_f_process_report.md) passed their disconnected gates. Two eight-action runs finished a 2.4 m lane after a 0.75 m bypass. Their endpoint errors were 49.09 and 48.44 mm. Those fixtures integrated selected commands directly. |
| F gateway | The [isolated gateway gate](navigation_component_f_gateway_report.md) passed four cases in trial 14. When the selector was killed the gateway reached zero 485.7 ms after confirmation. Earlier runs exposed discovery, clock and map timing failures. |
| F full chain | The executive now uses the independent runtime selector and the real C++ gateway. The synthetic pose integrates the limited gateway output. Renewal loss and obstacle cancellation passed twice each. The feasible detour failed. The latest separate regression passed 348 tests with two stationary action cases deselected. The C++ motion test passed. |

## Current failure and evidence

All paths below are under `Rover/artifacts/navigation/`. Retain all
runs, including unsuccessful runs. The latest chain overlay is
`f-chain-5Ilriu8e/`. The preceding F batches are
`f-disconnected-EE39P6mu/`, `f-ros-J5sjoHDa/`,
`f-process-QZu6mmmf/` and `f-gateway-tNypcAKX/`. Earlier diagnostic
outputs are in `f-phase-20261230/` and its `-r2` and `-r3` siblings.
The verified sweep is `f-phase-20261230-r4/`.

Each chain case folder contains `chain.json` with executive transitions,
service requests and acknowledgements, selected and downstream subscriber
receipts, and final pose. Read `actions.json`, `samples.json`, `sink.json`,
`autonomous_selector.log` and `command_gateway.log` alongside it.
Use the real `_0` directories. Pytest's `_current` paths are aliases.

- `run6/test_chain_continuation_0/` completed the pivot. The first
  translation advanced **10.56 mm in 3 s** against 50 mm. The selector
  requested 0.15 m/s. The gateway peaked at 0.01545 m/s and averaged
  0.00377 m/s over 60 samples.
- `run10/test_chain_continuation_0/` turned **1.59° in 3 s** against
  5°. The selector requested 0.5 rad/s. The gateway peaked at
  0.03764 rad/s and averaged 0.00935 rad/s in magnitude. One nonzero
  request reached the observer 8.7 ms after fault detection, before
  the revoke acknowledgement at 17.8 ms. The first recorded gateway
  zero arrived at 50.0 ms. Establish actual publication and receipt
  order before interpreting the late observation.
- `run10/test_chain_blocked_0/` detected the injected obstacle after
  128.1 ms. From detection, selector zero arrived at 8.3 ms, gateway
  zero at 245.4 ms and verified BLOCKED at 414.3 ms. No bypass or
  later goal was issued. Trial 6 also passed this case.
- `run9/test_chain_expiry_0/` stopped executive callbacks with Nav2
  still active. A map withdrawal preceded lease expiry. No nonzero
  request reached the observer after the 250 ms deadline.

The [offline replay](../../Rover/tests/navigation/f/replay_gateway.py)
uses the unchanged [motion limiter](../../Rover/src/rover_control/cpp/motion.hpp).
It preserved all 296 zeros across ten pivot windows and one translation.
The failed pivot spanned 1.50–47.60° and the failed translation
9.00–277.31 mm when only the 20 Hz tick alignment changed.
With recorded output spacing, 132 of 500 sampled offsets met all
eleven progress minima. The common range was 10.5–23.6 ms relative
to **each action start**. A continuously running gateway can drift
relative to those starts. The replay holds the command stream fixed
and cannot predict a closed-loop route.

The observed-timing replay matched all eleven progress classifications
but differed by up to 18.88° on a pivot. Subscriber receipts are
proxies for actual input and timer execution. The two subscriptions
have independent delivery delays. A single startup offset is therefore
a poor first fix.

## How the chain works

1. [Executive](../../Rover/src/rover_navigation/python/executive.py)
   owns the ordered route, detour, rejoin, progress checks and terminal
   states. [ExecutiveAuthority](../../Rover/src/rover_navigation/python/executive_ros.py)
   sends selection, arm, renewal, revoke and terminal requests to
   `/navigation/authority`. Its local core observes selected commands
   for liveness. The independent selector owns motion authority.
2. [Checked adapters](../../Rover/src/rover_map_bridge/cpp/actions.cpp)
   bind the goal UUID and map key to the original candidate.
   [The test controller server](../../Rover/tests/navigation/f/controller_server.cpp)
   exposes the real FollowPath handle. The stock server lacks that
   interface. A zero UUID is ineligible for F. Ordinary Nav2 velocity
   topics go to discard topics.
3. [AutonomousNode](../../Rover/src/rover_navigation/python/autonomous_ros.py)
   checks the raw and applied maps, current pipeline and costmap
   health, matched odometry/TF and the swept corridor. Its
   [policy](../../Rover/src/rover_navigation/python/autonomous.py)
   withdraws motion on map turnover and requires a fresh renewal
   and candidate. The steady timer and forwarding path both enforce
   expiry. Keep manual and scripted takeover, explicit resume and
   independent watchdogs.
4. [CommandGateway](../../Rover/src/rover_control/cpp/command_gateway.cpp)
   consumes `/rover/cmd_vel` at depth one. Its receipt callback updates
   the latest target. Its 20 Hz steady timer applies acceleration
   limits and publishes `/diff_drive_controller/cmd_vel`. A zero
   target requests deceleration. A later command can replace that
   target before a tick. The gateway is the sole downstream publisher.
5. [ChainRig](../../Rover/tests/navigation/f/test_chain.py) uses the
   [gateway fixture](../../Rover/tests/navigation/f/test_gateway.py)
   and [executive fixture](../../Rover/tests/navigation/f/test_executive_ros.py).
   Only a recording subscriber consumes downstream output. It integrates
   that output at 10 ms intervals into synthetic odometry, holding
   the last sample for at most 500 ms of simulated time. The actual
   C++ planner is accessed through the existing test binding.

Keep the 250 ms command and independent authorization budgets, 300 ms
evidence limits, 200 ms post-acknowledgement stationary dwell on both
clocks at 0.01 m/s and 0.03 rad/s, and 50 mm or 5° progress in 3 s.
Keep the 20 Hz controller and mirror, 10 Hz perception, 20 Hz gateway
and the [shared limits](../../Rover/config/rover_control/cnc.yaml).
The gateway acceleration bounds are 0.30 m/s² and 0.75 rad/s².
The lane uses the original 2.4 m route and 50 mm planner tracking
reserve. The runtime map treats unmarked cells as free by lead decision.
Clearing stays disabled. Costs 253–255 block execution. The wheel-only
profile supplies no perception. Simulator truth stays offline.

## Next experiment

**Instrument the existing callbacks in an isolated diagnostic build.**
Use a fresh output directory and a test-only executable or a temporary
source copy under that directory. Keep the installed production gateway,
selector and launch defaults intact. A test-only executable can compile
the existing gateway source with a diagnostic definition. If a separate
source copy is used, record its diff and hashes. The existing
[logging trace](../../Rover/tests/navigation/trace_gateway_event_logs.py)
only observes external publication and is insufficient here.

1. Capture the gateway callback order on its own steady clock. At
   receipt record the original ROS header, twist, receipt time, header
   validity, acceptance and resulting target. At each timer callback
   record the actual steady timestamp used by the limiter, elapsed
   interval, latest accepted request identity, freshness, target,
   output and publication time. Include invalidation, rewind and
   watchdog events. Use a monotonic sequence number for ties.
2. Trace selector map receipt, mirror agreement, withdrawal reason,
   authorization issue and receipt, UUID, generation, candidate
   decision and output publication. Record both ROS and monotonic
   timestamps. Use selector-local sequence numbers and match unchanged
   stamps and values across boundaries. Repeated zero stamps can be
   ambiguous. Report ambiguity explicitly. Check the clock relationship
   across processes before subtracting timestamps.
3. Keep callback overhead low. Use bounded in-memory events with an
   overflow counter and flush after the case. Avoid per-tick disk I/O,
   extra publishers, active waits or changes to callback scheduling.
   Retain both traced and untraced results. A dropped trace or changed
   command path invalidates the timing comparison.
4. Start with one disconnected expiry case and verify publisher ownership
   and the trace before a detour. Run the blocked and feasible cases
   serially with fresh directories. Collect both a progressing and a
   stalled phase if available. A failed continuation is diagnostic
   evidence. Keep all attempts and stop on an unsafe output or an
   unresolved authority failure.
5. Replay the gateway's own receipt and tick events in order through
   the same C++ limiter. Use the real initial state and exact steady
   intervals, including watchdog and reset behavior. Compare every
   output with the trace, report maximum error and explain mismatches.
   Count ticks sampling zero, nonzero commands overwritten before a
   tick, consecutive acceleration ticks and time from map withdrawal
   to new grant and first fresh command. Compare with the external
   subscriber reconstruction and quantify any timing bias.
6. Report the first three seconds of each active phase, the actual
   synthetic pose progress, stop timing and terminal outcome. Separate
   detection, revoke acknowledgement, selector zero, gateway zero and
   stopped dwell. Show whether any nonzero command was published or
   received after revocation or expiry. Explain the difference between
   a ramp and a new nonzero request. Stop for review with a measured
   cause and candidate remedies before changing the policy.

A useful review question is whether the gateway repeatedly samples
a zero between valid generations, or whether delivery, missed candidates
or local scheduling dominate. Do not hide the issue by holding an old
twist, re-stamping commands, relaxing the watchdog or bypassing the
gateway. A complete pass needs the feasible eight-action run, correct
rejoin and final stop, alongside the fault cases. Physical stopping and
the sensor-integrated D gate still require their own evidence.

## Reproduction

Start the existing container only if stopped. Use its Jazzy environment
and a new overlay. The following commands reproduce the **unmodified**
chain baseline. Keep the diagnostic build and recordings separate. The
first command below runs on the host.

```bash
docker start thirsty_easley
docker exec -it -w /workspaces/Payload26_27/Rover thirsty_easley bash
```

Inside the container

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=$(mktemp -d artifacts/navigation/f-trace-XXXXXXXX)
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_control rover_navigation rover_perception \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$out/install/local_setup.bash"
export PYTHONPATH="$out/build/rover_perception:$PYTHONPATH"
python3 -B -m pytest -p no:cacheprovider -q --tb=short --basetemp "$out/baseline" \
  tests/navigation/f/test_chain.py
```

The fixture chooses its own local ROS domain per process. Run serially.
Use a different `--basetemp` for each pytest invocation because pytest
clears that directory. Preserve logs even on failure. The offline replay
can also be reproduced in this container with a new output path.

```bash
python3 -B tests/navigation/f/replay_gateway.py \
  artifacts/navigation/f-chain-5Ilriu8e "$out/phase"
cmp "$out/phase/phases.csv" artifacts/navigation/f-phase-20261230-r4/phases.csv
```

Exit the container shell and return the container to its prior state.
If it was stopped at the start, run `docker stop thirsty_easley` from
the host. Verify the saved checkpoint again and run `git diff --check`.

## Paste into a fresh chat

```text
Continue rover navigation from docs/rover_docs/navigation_component_f_timing_handoff.md.
Verify the checkpoint and preserve the F work, subsequent edits and all recordings.
Keep D and F partial. Proceed with the disconnected gateway and selector
callback trace, reconstruct the limiter output and explain the progress
failures. Keep the existing safety gates and defaults. Stop for review
before changing command handling, driving or starting G.
```
