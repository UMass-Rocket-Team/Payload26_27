# Navigation F · Five cold starts with the full gateway chain

December 31, 2026 · Payload26_27 · ROS 2 Jazzy

**Next task** is to run five independent disconnected continuation
attempts at the 40 Hz test profile. All three timing fixes are already
in the working tree. The latest qualifying run completed one lane.
The five-run series has yet to start. Use the same profile in every
attempt. Report the outcome of each run and whether the profile merits
review for adoption. Keep D and integrated F partial.

## Scope and review gate

Run the real Nav2 actions, perception, planner, executive, independent
selector and C++ gateway with the existing synthetic feedback fixture.
Run one case at a time, with a fresh pytest process, new child processes
and a fresh output directory. A cold start means a new ROS graph for
each attempt. Keep the Jazzy container and installed overlay available
between cases.

If a run fails, retain it and trace the first failure before changing
anything else. A separate diagnostic reproduction does not replace a
failed attempt. Continue the unchanged series once the failure is
understood and the stop is verified. Stop for review on unsafe output,
unresolved authority loss or an unverified stop. Report any remaining
unrun attempts explicitly.

The authorization is for disconnected verification and test-only
diagnostics. Seek review before changing the runtime, adopting 40 Hz
as a default, changing safety limits or progressing to G. Keep the
drivetrain and Gazebo disconnected. Physical clearance, braking and
sensor-integrated localization require their own evidence.

## Checkout and evidence

Use the host checkout `/home/adi-sath/Payload26_27`, branch
`navigation`, HEAD `0d0d47a244ebfe5ccb19cdc5cb12b8d8fe70160f`.
The container is `thirsty_easley`, with the Rover workspace at
`/workspaces/Payload26_27/Rover`. The last container check showed
`exited`. Check again before starting it. The host had 9.8 GiB free.
The ignored evidence and overlays are local to this checkout.

**The current work is uncommitted.** Preserve all edits, untracked
files and ignored evidence. Check for changes made after this handoff.
Avoid reset, clean, checkout, stash, pruning or rebuilding into an
existing artifact directory. The earlier
[timing handoff](navigation_component_f_timing_handoff.md) predates
these changes. Its clean-checkout description is obsolete.

The tracked edits at handoff were

- `Rover/src/rover_map_bridge/cpp/actions.cpp`
- `Rover/src/rover_navigation/CMakeLists.txt`
- `Rover/src/rover_navigation/python/{authority,autonomous,autonomous_ros,executive,executive_ros}.py`
- `Rover/tests/navigation/f/test_gateway.py`
- `Rover/tests/navigation/test_executive.py`

The new untracked test is `Rover/tests/navigation/test_spin_clock.py`.
The untracked documents are this handoff,
`docs/rover_docs/navigation_post_d_verification.md` and
`docs/rover_docs/navigation_component_f_{cadence,callback,selection,stamp}_report.md`
plus `navigation_component_f_timing_handoff.md`.

The [independent post-D checks](navigation_post_d_verification.md)
passed 95 tests and separate geometry sweeps. D's wheel-only route
still missed its physical accuracy targets. The present fixture
integrates only limited gateway output into synthetic pose, so D's
wheel-odometry error does not enter the score.

The [cadence experiment](navigation_component_f_cadence_report.md)
completed three of six feasible runs at 40 Hz before the timing fixes.
Three failures motivated the changes below.

1. **Spin clock lead.** [AutonomousNode](../../Rover/src/rover_navigation/python/autonomous_ros.py)
   can hold one eligible Spin command up to 10 ms ahead of its ROS
   clock. The steady wait expires at 20 ms. Release requires the
   same grant, a current map, matched pose, a clear sweep and fresh
   authority. The original command stamp and receipt time survive.
2. **Repeated stamps.** [SnapshotController and SnapshotSpin](../../Rover/src/rover_map_bridge/cpp/actions.cpp)
   hold at zero on a repeated pose or clock stamp. A backward stamp
   fails the action. [Trace evidence](navigation_component_f_stamp_report.md)
   captured a repeated Track pose and repeated Spin publications.
   The selector still rejects duplicate moving commands.
3. **Late selection.** [ExecutiveAuthority](../../Rover/src/rover_navigation/python/executive_ros.py)
   checks read-only status before the first selection. A ready map,
   disarmed selector and expected generation are required. Only the
   status probe can be retried, at intervals of at least 50 ms.
   A selection response at or beyond 250 ms faults. The executive
   waits for acknowledgement before arming or evaluating an obstruction
   that could lead to another selection. The
   [selection report](navigation_component_f_selection_report.md)
   records a real 1.119 s delay before one status callback and
   controlled late-selection cases.

The latest evidence is under `Rover/artifacts/navigation/f-select-8ERXH49x/`.
`unit.log` records 349 passed tests. `final-chain.log` records three
passed cases. The continuation finished eight actions with 11.71 mm
rejoin error, 12.63 mm endpoint error, 0.0043° heading error and
a verified stop. All 13 selections across the three cases took
less than 17.54 ms. This single continuation is the reference run.
The earlier `chain/` used the preceding polling revision. Neither
run counts toward the new five.

## Verify the saved checkpoint

Run these read-only commands on the host. The manifest uses
paths relative to `Rover/`.

```bash
cd /home/adi-sath/Payload26_27
git status --short --branch -uall
git rev-parse HEAD
git diff --check
df -h .
docker inspect -f '{{.State.Status}}' thirsty_easley
(cd Rover && sha256sum -c artifacts/navigation/f-select-8ERXH49x/hashes)
python3 -B - <<'PY'
import json, math
from pathlib import Path
root = Path("Rover/artifacts/navigation/f-select-8ERXH49x")
assert "349 passed" in (root/"unit.log").read_text()
assert "3 passed" in (root/"final-chain.log").read_text()
for name, expected in [("expiry","TRACK"), ("blocked","BLOCKED"), ("continuation","COMPLETE")]:
    case = root/"final-chain"/f"test_chain_{name}_0"
    data = json.loads((case/"chain.json").read_text())
    assert data["states"][-1][1] == expected
    assert not any(data["downstream"][-1][k] for k in ("v","w"))
    selected = [r for r in data["requests"] if r["op"] == "select"]
    assert all(r["ok"] and 0 <= r["received"]-r["issued"] < 250_000_000 for r in selected)
    if name == "expiry":
        limit = max(r["issued_ns"] for r in data["requests"] if r["op"]=="renew" and r.get("ok"))+250_000_000
        assert not any(x["v"] or x["w"] for x in data["selected"] if x["ns"] >= limit)
    if name == "blocked":
        assert not data["bypassed"] and data["injection"]
    if name == "continuation":
        actions = json.loads((case/"actions.json").read_text())
        assert [a["source"] for a in actions] == ["spin","track"]*4
        assert all(a["status"]==4 and a["error"]==0 for a in actions)
        assert data["bypassed"] == [["f/segment/0000",0.,.75]]
        rejoin = math.dist(actions[6]["target"][:2], [.75,0.])
        endpoint = math.dist(data["pose"][:2], [2.4,0.])
        assert max(rejoin,endpoint) <= .05 and abs(data["pose"][3]) <= math.radians(5)
        print("rejoin and endpoint mm", rejoin*1000, endpoint*1000)
    print(name, expected, len(selected))
PY
```

The expiry fixture intentionally suspends executive callbacks.
Its last state remains TRACK. The independent selector's expiry
and downstream zero are the relevant evidence.

## Run the five attempts

Use the same overlays as the reference run if the source matches.
The base overlay supplies perception, the gateway and the test
planner binding. The later overlays supply the fixed action plugins
and executive. If any relevant source changed, preserve the edits,
record the difference and build a fresh four-package overlay in a
new directory before testing. Keep all five attempts on one build.

On the host, start the container only if stopped.

```bash
docker start thirsty_easley
docker exec -it -w /workspaces/Payload26_27/Rover thirsty_easley bash
```

Inside the container, use the following setup. The reference fixture
is `test_untraced.py`. It changes only the fixture rates, uses the
installed selector and gateway, and has no extra diagnostic callbacks.
Use the latest executive's built-in readiness check. The earlier
`test_ready.py` adds a second startup probe and would change the experiment.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
base=artifacts/navigation/post-d-XJ12Z5bR
stamp=artifacts/navigation/f-stamp-hqGgAsr7
select=artifacts/navigation/f-select-8ERXH49x
source "$base/install/local_setup.bash"
source "$stamp/both/install/local_setup.bash"
source "$select/v2/install/local_setup.bash"
export PYTHONPATH="$base/build/rover_perception:$PWD/tests/navigation/f:$PYTHONPATH"
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export F_TEST_RATE=40 F_TEST_MIRROR=40
out=$(mktemp -d artifacts/navigation/f-repeat-XXXXXXXX)
echo "$out"
sha256sum -c "$select/hashes"
sha256sum -c "$stamp/final-sha256"
python3 -B - <<'PY'
from ament_index_python.packages import get_package_prefix
import rover_navigation.executive_ros as executive_ros
import detour_fixture
for package in ("rover_control", "rover_map_bridge", "rover_navigation", "rover_perception"):
    print(package, get_package_prefix(package))
print(executive_ros.__file__, detour_fixture.__file__)
PY
```

Confirm `rover_map_bridge` resolves to `f-stamp-hqGgAsr7/both`,
`rover_navigation` to `f-select-8ERXH49x/v2`, and the remaining
packages and binding to `post-d-XJ12Z5bR`. If rebuilding, use the
following fresh overlay in place of those installed overlays.

```bash
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_control rover_navigation rover_perception \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$out/install/local_setup.bash"
export PYTHONPATH="$out/build/rover_perception:$PWD/tests/navigation/f:$PYTHONPATH"
```

Run the five attempts serially. Each starts all participating
processes anew. The fixture chooses a local domain for each process
group. Do not reuse pytest's `--basetemp` because pytest clears it.
Allow roughly a minute per run, with up to 100 seconds for the
executive loop plus startup and teardown. Record the exit code even
for setup failures. Run this loop from the same shell, changing
`first` only when resuming after a failure.

```bash
first=1
for i in $(seq "$first" 5); do
  run="$out/run$i"
  if test -e "$run" || test -e "$run.log"; then
    echo "Existing attempt $i, stop and inspect"
    break
  fi
  rc=0
  python3 -B -m pytest -p no:cacheprovider -q --tb=short --basetemp "$run" \
    "$select/test_untraced.py::test_chain[continuation]" > "$run.log" 2>&1 || rc=$?
  echo "$rc" > "$run.exit"
  tail -5 "$run.log"
  if test "$rc" -ne 0; then break; fi
done
```

## Score every attempt

Use the real `test_chain_continuation_0` directories. Pytest's
`_current` links are aliases. Keep each run's `chain.json`,
`actions.json`, `actions.yaml`, `samples.json`, `sink.json`,
`f.json`, health evidence and logs together. Record the first
failure even when setup ends before `chain.json` exists.

Require five successful pytest exits, eight successful actions
per run, one bypass from 0 to 0.75 m on the first segment,
verified rejoin and a stopped COMPLETE at the 2.4 m endpoint.
Position and heading errors must stay within 50 mm and 5°.
In this fixture the seventh action's target contains the stopped
position before the last alignment. Its target yaw is the requested
heading. The executive verifies measured rejoin heading after the
pivot, then dispatches nominal continuation. Do not report the
target yaw as measured yaw. For direct heading evidence, record
the settled pose in a separate diagnostic run at the rejoin
decision. The final pose in `chain.json` is measured synthetic
feedback.

The fixture requires `tracker.stop_verified`, zero motion and a
disarmed selector before COMPLETE. The executive requires both
clocks to advance through at least 200 ms of stationary feedback
after acknowledgement. The interval from a terminal reply to
COMPLETE includes other work, so it is not the measured dwell.

Run this audit from the same shell. It has been checked on the
saved reference continuation. The exit files and pytest logs
still determine whether each test passed.

```bash
python3 -B - "$out" <<'PY'
import json, math, sys
from pathlib import Path
import yaml

root = Path(sys.argv[1])
for i in range(1, 6):
    case = root / f"run{i}" / "test_chain_continuation_0"
    if not case.exists():
        print(i, "not run")
        continue
    def read(name):
        return json.loads((case / name).read_text())
    if not (case / "chain.json").exists():
        print(i, "setup failure, inspect pytest and server logs")
        continue
    d = read("chain.json")
    actions = read("actions.json")
    print(i, d["states"][-1], "actions", len(actions))
    if d["states"][-1][1] != "COMPLETE":
        continue
    params = yaml.safe_load((case / "actions.yaml").read_text())
    base = "/navigation_c_fixture/"
    def setting(node, key):
        return params[base + node]["ros__parameters"][key]
    assert setting("controller_server", "controller_frequency") == 40
    assert setting("behavior_server", "cycle_frequency") == 40
    assert setting("local_costmap/local_costmap", "update_frequency") == 40
    assert [a["source"] for a in actions] == ["spin", "track"] * 4
    assert len({a["goal"] for a in actions}) == 8
    assert all(a["status"] == 4 and a["error"] == 0 for a in actions)
    assert d["bypassed"] == [["f/segment/0000", 0., .75]]
    assert not d["fault"]
    rejoin = math.dist(actions[6]["target"][:2], [.75, 0.])
    endpoint = math.dist(d["pose"][:2], [2.4, 0.])
    heading = abs(math.remainder(d["pose"][3], 2 * math.pi))
    assert max(rejoin, endpoint) <= .05 and heading <= math.radians(5)
    requests = d["requests"]
    selects = [r for r in requests if r["op"] == "select"]
    assert all(r["ok"] and 0 <= r["received"] - r["issued"] < 250_000_000 for r in selects)
    terminals = [r for r in requests if r["op"] == "terminal"]
    assert [r["action"] for r in terminals] == [a["goal"] for a in actions]
    assert all(r["ok"] for r in terminals)
    for r in terminals:
        status = json.loads(r["reason"])
        assert not status["armed"] and not status["pending_action"] and not status["fault"]
        end = next((a["issued"] for a in requests
                    if a["op"] == "arm" and a["issued"] > r["received"]), math.inf)
        assert not any(x["v"] or x["w"] for x in d["selected"] if r["received"] <= x["ns"] < end)
    assert all(not d[channel][-1][axis] for channel in ("selected", "downstream") for axis in ("v", "w"))
    assert "Rejected command" not in (case / "command_gateway.log").read_text()
    print("rejoin mm", rejoin * 1000, "endpoint mm", endpoint * 1000,
          "heading deg", math.degrees(heading),
          "max selection ms", max(r["received"] - r["issued"] for r in selects) / 1e6,
          "terminal reply to COMPLETE ms", (d["states"][-1][0] - terminals[-1]["received"]) / 1e6)
PY
```

Report each attempt's exit, last state and reason, action count,
rejoin and endpoint errors, final heading, longest selection
response, stop verification and evidence directory. Report the
whole five-run result, including setup failures. A replacement
run can provide diagnostic evidence but cannot change the original
denominator. Five passing runs support a review of the profile
for disconnected use. They do not establish physical reliability.

## If a run fails

Inspect the earliest failure, including startup logs, before
rerunning. Check `chain.json` requests and acknowledgements,
`actions.json`, `f.json`, `samples.json`, `sink.json`,
`autonomous_selector.log`, `command_gateway.log`,
`f_controller_server.log`, `behavior_server.log` and
`launch.log`. Check actual topic ownership and whether the first
bad event came before or after authorization. A subscriber receipt
is not a publisher timestamp.

- For startup or service delay, inspect the read-only probe and
  selection timing. The saved `f-select-8ERXH49x/test_cold.py`
  and `selector.py` show how to trace issue, callback entry,
  response return and client receipt. Use a fresh copy and the
  normal continuation with no injected delay. The cold fixture
  alone stops before motion.
- For a duplicate or future command, correlate goal UUID, map
  generation, acquisition stamp, ROS clock, last accepted stamp
  and selector decision. The [stamp trace](navigation_component_f_stamp_report.md)
  shows an isolated diagnostic build. Adapt its instrumentation
  to the current source. The earlier diagnostic executable
  predates the final Spin fix.
- For a stall or stop, compare actual gateway receipt and tick
  order with map withdrawals and grants. Follow the
  [callback report](navigation_component_f_callback_report.md)
  and [timing handoff](navigation_component_f_timing_handoff.md).
  Rebuild any trace against the current source. Use bounded
  in-memory records, count overflow, flush on shutdown and
  preserve diffs and hashes. Never substitute an earlier
  diagnostic binary for the current selector.

Preserve the 250 ms authorization and command budgets, 300 ms
evidence bounds, 200 ms stationary dwell on both clocks, 0.01 m/s
and 0.03 rad/s stopped thresholds, 50 mm or 5° progress in
three seconds and the existing action deadlines. Keep 10 Hz
perception, 40 Hz controller, Spin and mirror, 20 Hz gateway,
the 50 mm planning reserve and the original 2.4 m lane.
Keep immediate map withdrawal, original stamps, goal binding
and independent watchdogs. The selector alone publishes
`/rover/cmd_vel`. The gateway alone publishes
`/diff_drive_controller/cmd_vel`. Only the recording subscriber
consumes the latter.

Return the container to its initial state after the work. If it
was stopped before the experiment, exit the container shell and
run `docker stop thirsty_easley` from the host. Verify the
checkpoint again and run `git diff --check`.

## Paste into a fresh chat

```text
Continue from /home/adi-sath/Payload26_27/docs/rover_docs/navigation_component_f_repeatability_handoff.md.
Preserve the uncommitted timing fixes and all saved evidence.
Run five disconnected cold-start continuations at the 40 Hz
test profile with the real 20 Hz gateway. Score each attempt.
If one fails, preserve it and trace the first failure before
changing anything. Keep D and integrated F partial. Stop for
review before policy or default changes, driving or Component G.
```
