# Navigation F · Disconnected startup investigation

December 31, 2026 · Payload26_27 · ROS 2 Jazzy

**Resume with Component F only.** The next task is to explain why one
disconnected blockage run never reached READY and why a separate controller
configuration reply was lost. Capture the first failure on a fresh process
group before proposing a fix. Both failures happened before motion.

The [repeatability report](navigation_component_f_repeatability_report.md#fresh-process-recheck-after-the-fixture-changes)
contains the scored results. The [navigation plan](navigation_plan.md) defines
the stages and limits. This handoff is for the current investigation.

## Scope and review boundary

Use the real Nav2 action servers, perception, local planner, executive,
independent selector and C++ gateway with synthetic feedback. The fixture
integrates the gateway's limited output into pose. Keep Gazebo and the
drivetrain disconnected. Run one case at a time on a fresh local ROS graph.

Start with read-only review and test-only tracing. Seek review before changing
runtime behavior, the authority protocol, defaults, acceptance tests or safety
limits, or moving to driving, D remediation or G. Preserve every failed
recording. Stop for review if output is unsafe, authority is unresolved or
the stop cannot be verified. A diagnostic success never replaces a failed run.

**D and integrated F remain partial.** The separate [wheel-only D route](navigation_component_d_wheel_report.md)
verified all nine stops but missed both 0.100 m accuracy objectives. Endpoint
error was 1.204 m and p95 cross-track error was 1.040 m. The
[sensor-integrated D trials](navigation_component_d_feedback_report.md)
remain open. These are separate from the disconnected F fixture.

## Checkout and evidence

Host checkout `/home/adi-sath/Payload26_27`, branch `navigation`, HEAD
`315546e80d88d3e871d44b0fcfbb81b44745cde2`. The container
`thirsty_easley` was stopped and the host had about 11 GB free. Recheck
before acting. The mounted ROS workspace is `/workspaces/Payload26_27/Rover`.

The uncommitted changes at handoff are the following three tracked files and
this new handoff. Preserve them, any later edits and all ignored artifacts.

- [test_executive_ros.py](../../Rover/tests/navigation/f/test_executive_ros.py) keeps checking feedback while disarmed during mirror turnover. An expired or absent snapshot resets readiness. A brief mismatch does not advance readiness.
- [test_gateway.py](../../Rover/tests/navigation/f/test_gateway.py) checks manual takeover by goal, original command values, stamp and order relative to the first takeover zero. A queued command can share the request's ROS tick. Motion after that zero fails.
- [navigation_component_f_repeatability_report.md](navigation_component_f_repeatability_report.md) records the original failures, changes and later runs.

The current evidence is in `Rover/artifacts/navigation/f-recheck-bHHNoAYn/`.
The preceding fixture fixes and controlled diagnostics are in
`Rover/artifacts/navigation/f-handover-O2YknUX0/`. Do not reuse a pytest
`--basetemp` directory because pytest clears it.

## Results to preserve

| Check | Result |
| --- | --- |
| Earlier focused regression | 110 authority, executive and Spin clock tests passed. Gateway suite passed 6/6 at the configured 20 Hz profile. |
| Direct 40 Hz chain | Three rounds passed all nine cases. Continuations completed eight actions and verified stops. Worst rejoin 14.50 mm, endpoint 13.87 mm, heading 0.02419°, selection 18.61 ms. |
| Expiry | 3/3 passed. Executive callbacks were suspended in TRACK. No moving selector output appeared after the lease deadline. |
| Blockage | 4/5 passed. The fifth start timed out before READY. |
| Manual takeover | 4/4 new checks passed at 20 Hz. Both output streams ended at zero. |
| Diagnostic starts | Two traced blockage runs passed. A third failed during configuration. Three separate disarmed traces reached READY without selecting a source. |

The scored rounds are `round1`, `round2a` and `round3`. The mistyped
`round2/blocked.log` command ran zero tests. The fourth blockage pass is
`round4/blocked`. The four takeover checks are `round4/takeover` and
`takeover2` through `takeover4`. Diagnostic runs are outside these counts.

## Verify the saved checkpoint on the host

These checks are read-only. The older stamp manifest names the original
gateway test. Its saved copy is in the handover directory. The recheck
manifest verifies the current test sources.

```bash
cd /home/adi-sath/Payload26_27
git status --short --branch -uall
git rev-parse HEAD
git diff --check
df -h .
docker inspect -f '{{.State.Status}}' thirsty_easley
(
  cd Rover
  sha256sum --quiet -c artifacts/navigation/f-recheck-bHHNoAYn/sources.sha256
  sha256sum --quiet -c artifacts/navigation/f-select-8ERXH49x/hashes
  sha256sum --quiet -c artifacts/navigation/post-d-XJ12Z5bR/checksums
  sed 's|  tests/navigation/f/test_gateway.py$|  artifacts/navigation/f-handover-O2YknUX0/original_test_gateway.py|' \
    artifacts/navigation/f-stamp-hqGgAsr7/final-sha256 | sha256sum --quiet -c -
)
r=Rover/artifacts/navigation/f-recheck-bHHNoAYn
for round in round1 round2a round3 round4; do
  python3 -B "$r/score.py" "$r/$round"
done
python3 -B - <<'PY'
from pathlib import Path
import json

root = Path("Rover/artifacts/navigation/f-recheck-bHHNoAYn")
for run in ("round1", "round2a", "round3", "round4", "round5"):
    assert (root / run / "blocked.exit").read_text().strip() == ("1" if run == "round5" else "0")
for run in ("round4/takeover", "takeover2", "takeover3", "takeover4"):
    assert (root / (run + ".exit")).read_text().strip() == "0"
case = root / "round5/blocked/test_chain_blocked_0"
data = json.loads((case / "chain.json").read_text())
assert not data["states"] and not data["fault"] and not data["requests"] and not data["selected"]
assert not json.loads((case / "actions.json").read_text())
assert len(data["downstream"]) == 108
assert all(x["v"] == x["w"] == 0 for x in data["downstream"])
timers = json.loads((case / "f.json").read_text())["timers"]
print("READY timeout, max timer interval ms", max(b-a for a,b in zip(timers,timers[1:]))/1e6)
assert "failed to send response" in (root / "trace3/test_ready0/f_controller_server.log").read_text()
for n in (1, 2, 3):
    folder = root / f"ready{n}/test_disarmed0"
    record = json.loads((folder / "chain.json").read_text())
    assert record["states"][-1][1] == "READY" and not record["requests"]
    assert record["downstream"] and not any(x["v"] or x["w"] for x in record["downstream"])
    trace = json.loads((folder / "readiness.json").read_text())
    assert not trace["overflow"]
print("Three disarmed diagnostic checkpoints verified")
PY
```

## Where the failures diverge

**READY timeout.** Read `round5/blocked.log` and
`round5/blocked/test_chain_blocked_0/` under the evidence root. The
[executive fixture](../../Rover/tests/navigation/f/test_executive_ros.py#L103)
waited three seconds for READY after starting the gateway and selector.
There were no authority requests, actions or selected messages. All 108
gateway samples were zero. Valid map generations continued arriving and the
largest executive timer interval was 19.72 ms. The recording has no probe
replies or per-tick mirror timing. The earlier `evidence gap exceeded freshness
budget` fault was a different failure, reproduced with a 350 ms map gap in
`f-profile-GpaiRMgu/gap2`. The revised fixture passed that controlled case in `f-handover-O2YknUX0/gap2`.

**Lifecycle response timeout.** Read `trace3.log` and
`trace3/test_ready0/f_controller_server.log`. The
[fixture transition](../../Rover/tests/navigation/e0/test_actions.py#L103)
sent configure after service discovery. The controller configured and logged
a failed response send. The client timed out waiting for the future. The
behavior server was still unconfigured when teardown attempted deactivation.
This secondary error followed the first failure. The gateway and selector
had never started. A similar failure occurred in
`f-profile-GpaiRMgu/gateway/test_gateway_selector_0/`.

## Reproduce with the saved build

Start the container only if stopped. Use one shell throughout.

```bash
docker start thirsty_easley
docker exec -it -w /workspaces/Payload26_27/Rover thirsty_easley bash
```

Inside the container, load the exact overlays used for the recheck.
The base supplies perception, gateway and planner binding. The later
overlays supply the action plugins and executive. If relevant source or
installed files differ, record the mismatch and resolve it before comparing
runs. Keep any rebuild in a new directory.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
base=artifacts/navigation/post-d-XJ12Z5bR
stamp=artifacts/navigation/f-stamp-hqGgAsr7
select=artifacts/navigation/f-select-8ERXH49x
ref=artifacts/navigation/f-recheck-bHHNoAYn
source "$base/install/local_setup.bash"
source "$stamp/both/install/local_setup.bash"
source "$select/v2/install/local_setup.bash"
export PYTHONPATH="$base/build/rover_perception:$PWD/tests/navigation/f:$PYTHONPATH"
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export F_TEST_RATE=40
out=$(mktemp -d artifacts/navigation/f-startup-XXXXXXXX)
echo "$out"
python3 -B - <<'PY'
from pathlib import Path
from ament_index_python.packages import get_package_prefix
import detour_fixture, rover_navigation
for name in ("rover_control", "rover_map_bridge", "rover_navigation", "rover_perception"):
    print(name, get_package_prefix(name))
print(detour_fixture.__file__)
for src in Path("src/rover_navigation/python").glob("*.py"):
    installed = Path(rover_navigation.__file__).parent / src.name
    assert src.read_bytes() == installed.read_bytes(), src
PY
```

Confirm `rover_map_bridge` resolves to `f-stamp-hqGgAsr7/both`,
`rover_navigation` to `f-select-8ERXH49x/v2`, and the other two packages
and planner binding to `post-d-XJ12Z5bR`.

Start with the disarmed diagnostic. It wraps the existing blockage fixture
and stops at READY before the first source selection. Its companion
`test_ready_trace.py` runs the complete blockage case. Both record
`readiness.json` with sequential events and an overflow count. Copy the
wrappers to the new directory before editing them.

```bash
cp "$ref/test_disarmed.py" "$ref/test_ready_trace.py" "$out/"
run_case() {
  local run="$out/$1" target="$2" rc=0
  if test -e "$run" || test -e "$run.log" || test -e "$run.exit"; then
    echo "Existing evidence at $run"
    return 1
  fi
  python3 -B -m pytest -p no:cacheprovider -q --tb=short --basetemp "$run" \
    "$target" > "$run.log" 2>&1 || rc=$?
  echo "$rc" > "$run.exit"
  tail -12 "$run.log"
  return "$rc"
}
run_case ready1 "$out/test_disarmed.py"
```

Inspect each result before continuing with a new name. A setup failure may
precede `chain.json`. For a completed disarmed checkpoint require READY,
no authority requests or actions, no nonzero output, a live gateway during
the check and zero trace overflow. The disarmed wrapper intentionally exits
before motion. Its success establishes startup readiness only. Check `launch.log`, `perception_node.log`,
`f_controller_server.log`, `behavior_server.log`, `autonomous_selector.log`,
`command_gateway.log`, `sink.json`, `health-evidence.json` and the pytest log.

## Next diagnostic and review

1. Extend the copied wrappers to capture both startup boundaries in the
   same run. Record monotonic issue and completion times, ROS time, lifecycle
   service discovery, transition ID, reply and first exception. Preserve
   cleanup errors separately. A read-only `GetState` readiness probe is a
   candidate for a separate comparison. Never retry a pending state-changing
   call simply because its response was lost.
2. Trace each actual status request, callback entry and return, client receipt,
   cancellation and readiness decision. The existing wrapper logs polls and
   may show the same successful reply twice. Count distinct issue times.
   Use the [selector wrapper](../../Rover/artifacts/navigation/f-takeover-hHSWzPax/selector.py)
   as a reference for test-only service timing. Keep traces bounded, count
   dropped events and flush on shutdown. Preserve original request timing
   and distinguish publisher events from observer receipts.
3. Correlate the local grid and mirror generations, health, matched feedback,
   snapshot age and `ready_since` resets with the independent selector's
   [map readiness](../../Rover/src/rover_navigation/python/autonomous_ros.py#L103)
   and [executive status probes](../../Rover/src/rover_navigation/python/executive_ros.py#L35).
   Check whether the 500 ms stationary window advanced on both clocks,
   whether a probe was issued and whether a usable reply arrived before
   its 250 ms deadline. A healthy map at the observer alone cannot establish
   selector readiness.
4. Report the first failure and its stop evidence. If it does not recur,
   report the number of fresh starts and the missing evidence. Seek review
   before applying a fix. Keep the 300 ms evidence limit, 250 ms command and
   authority budgets, 50 ms minimum status probe spacing, 500 ms readiness,
   200 ms stopped dwell and all action, progress and stop checks.

After an approved change, run the direct suite serially in new directories
with the same `run_case` function and 40 Hz profile. Inspect each failure
before proceeding. The scorer checks outcomes but pytest exit codes determine
pass or failure.

```bash
mkdir -p "$out/chain"
for case in blocked expiry continuation; do
  run_case "chain/$case" "tests/navigation/f/test_chain.py::test_chain[$case]" || break
done
python3 -B "$ref/score.py" "$out/chain"
```

The continuation requires eight successful actions, one 0–0.75 m bypass,
rejoin and endpoint errors within 50 mm, final heading error within 5° and
a verified stop. The seventh target position measures rejoin error. Its yaw
is a request. The final pose supplies measured synthetic heading. For the
gateway suite, unset `F_TEST_RATE` and use a fresh directory.

```bash
unset F_TEST_RATE
run_case gateway tests/navigation/f/test_gateway.py
run_case authority tests/navigation/test_authority.py
run_case executive tests/navigation/test_executive.py
run_case spin_clock tests/navigation/test_spin_clock.py
```

Restore the container to its initial state. If it was stopped, exit the
container shell and run `docker stop thirsty_easley` on the host. Recheck
`git diff --check` and update the repeatability report with the new evidence.

## Starter prompt

```text
Continue from /home/adi-sath/Payload26_27/docs/rover_docs/navigation_component_f_startup_handoff.md.
Focus on disconnected Navigation F only. Preserve the uncommitted fixture
changes and all evidence. Trace the READY timeout and the separate lifecycle
response failure on fresh disarmed starts. Report the first failure, stop
evidence and proposed fix for review. Keep D and integrated F partial.
Pause before runtime or safety changes, driving, D remediation or G.
```
