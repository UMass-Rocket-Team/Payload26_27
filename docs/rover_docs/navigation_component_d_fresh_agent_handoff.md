# Navigation Component D — fresh-agent handoff

## Current scope

For the next navigation component, use the [D to E0 handoff](navigation_component_e0_fresh_agent_handoff.md).
It includes the current workspace checkpoint and a read-only verification command.

**December 29, 2026 · Wheel-only Gazebo milestone complete.** Two disarmed
checks, both 2.4 m trials, isolated left and right turns and one complete
three-lane route passed the functional gate on manifest `13e460afbe59`.
All five translations, four turns and nine physical stops were verified.
No uncommanded motion was detected. Physical accuracy missed both 100 mm
limits with 1.204 m endpoint error and 1.040 m p95 cross-track error.
Only the lane had a same-setup confirmation.

The saved results are in `Rover/artifacts/navigation/wheel-demo-20261229T0930Z/`.
Read `verification.json` and `route-13e460afbe59/{score,command-audit}.json`.
The first route failed dwell timing in `wheel-demo-20261229T010251Z`.
The next attempt stopped before arming on stale feedback in
`wheel-demo-20261229T0925Z`. All three batches are retained. The
container is stopped and roughly 935 MiB was free at closeout.

Use the [wheel-only demo report and exact commands](navigation_component_d_wheel_report.md)
for the [approved flat-world prototype](navigation_component_d_wheel_demo.md).
Keep the original sensor-integrated Component D gate open. The CPU
placement decision below applies only to a return to Point-LIO.

Work from `/home/adi-sath/Payload26_27`, branch `navigation`, HEAD
`aacfabb` at the wheel experiment. Keep the new test files under
`Rover/tests/navigation/` and every ignored directory under
`Rover/artifacts/navigation/`. The existing workspace install, local
clock bridge and the Jazzy container `thirsty_easley` are needed.
Check disk space before starting. Use a fresh output name for every
new batch and never overwrite recordings.

## Historical sensor-integrated checkpoint

December 28, 2026 · **Paused for review, incomplete**

The user approved the Gazebo-only zero-on-entry controller and gated
lane trials. It is implemented. Five fresh stationary batches failed
before an integrated drive could qualify. The latest **integrated drive** is still the previous
controller's progress fault. **The next decision is whether to test the
Python recorder on CPU 3 with Point-LIO instead of CPUs 0–1 with Gazebo.**
Keep the existing split unless the user explicitly approves that change.

### Original integrated workspace and references

1. Use the existing working tree at `/home/adi-sath/Payload26_27`, branch
   `navigation`, HEAD `b2a15976ca3180135706d65ca5302c0243c97517` at handoff.
   Essential edits and new files are uncommitted. Recordings, installed
   overlays and runner templates under `Rover/artifacts/navigation/` are
   ignored by Git. A fresh clone alone is insufficient. Preserve the
   working tree, generated artifacts and every failed recording.
2. Read the [goal-entry experiment](navigation_component_d_feedback_report.md#goal-entry-experiment),
   [previous qualification and failure](navigation_component_d_feedback_report.md#fresh-qualification-with-matched-pose-timing),
   [offline stop analysis](navigation_component_d_feedback_report.md#why-the-controller-kept-driving)
   and [original proposal](navigation_component_d_feedback_report.md#decision-for-review).
   The [clock handoff](navigation_component_d_clock_delivery_handoff.md)
   gives history. Older “next steps” in historical sections are superseded.
3. The user wants a repeatable prototype quickly and can tolerate poor
   accuracy. Keep the original scores visible. The user explicitly
   requested review before another policy change or turns. Read any newer
   instructions before acting. With no new approval, stay read-only.
   The existing goal remains paused. Do not create a duplicate goal.

## Verify the integrated goal-entry experiment without launching anything

Run from the repository root. The artifact names use UTC.
The controller is in `Rover/tests/navigation/goal_entry/`. The opt-in
and live checks are in `Rover/tests/navigation/goal_entry_trial.py`.
The source matches the first batch. Temporary changes to recorder
services and warning callbacks in batches four and five were backed out.

```bash
git status --short --branch
df -h .
python3 -B - <<'PY'
from pathlib import Path
import json
nav = Path('Rover/artifacts/navigation')
def read(p):
    return json.loads(p.read_text())
for stamp in ('003053203194357', '003525916960553', '003709509450150',
              '004020885837460', '004308508154263'):
    p = nav / f'd-prototype-20261229T{stamp}Z'
    results = []
    for name in read(p/'stationary-protocol.json')['attempts']:
        if not (p/name).exists():
            break
        score = read(p/(name+'-score.json'))
        assert read(p/(name+'-baseline-score.json'))['status'] == score['status']
        assert read(p/(name+'-transport-validation.json'))['status'] == 'PASS'
        assert not any(s['armed'] for s in read(p/name/'statuses.json'))
        results.append((name, score['status'], score['input_fidelity']['native_samples']))
    assert results[-1][1] == 'FAIL' and not Path(str(p)+'-lane1').exists()
    print(p.name, results)
p = nav/'d-prototype-20261229T003053203194357Z'
for file in (p/'experiment-sources').rglob('*'):
    if file.is_file():
        assert file.read_bytes() == (Path('Rover/tests/navigation')/file.relative_to(p/'experiment-sources')).read_bytes()
live = read(p/'server-check/effective-parameters.json')['controller_server']
assert live['FollowPath.plugin'] == 'lane_goal_entry::Controller'
assert not read(p/'server-check/requests.json')
PY
```

The Nav2 server loaded the plugin on the isolated domain 218 fixture
without any action requests. The five batches only recorded disarmed
Gazebo runs. No integrated lane score exists for the new plugin. The first and fourth
batches lost wheel updates. Three others fell short of five simulated
seconds on the control. The first batch also fell short on aided 2.
All failed data and the separate disarmed CPU profile are retained.

## Verify the previous drive without launching anything

Run from the host checkout. This uses Python's standard library and the
recorded artifacts. The assertions check the expected **failed** result
and the three report hashes. They do not requalify a modified checkout.

```bash
cd /home/adi-sath/Payload26_27
git status --short
df -h .
p=Rover/artifacts/navigation/d-prototype-20261228T205933Z
o="$p-lane1"
d="$o/first-lane"
grep -F 'Failed to make progress' "$d/controller_server.log"
PYTHONPATH=Rover/tests/navigation python3 -B - "$p" <<'PY'
import hashlib, json, sys
from pathlib import Path
from screen_lane_stop import screen
p = Path(sys.argv[1])
o = Path(str(p) + '-lane1')
def read(file):
    return json.loads(file.read_text())
pre = read(o/'preflight.json')
assert pre['status'] == 'PASS' and len(pre['files']) == 175
assert set(pre['report_hashes']) == {'stationary-control','stationary-aided-1','stationary-aided-2'}
for name, digest in pre['report_hashes'].items():
    f = p/(name+'-score.json')
    assert hashlib.sha256(f.read_bytes()).hexdigest() == digest
    assert read(f)['status'] == read(p/(name+'-baseline-score.json'))['status'] == 'PASS'
    assert read(p/(name+'-transport-validation.json'))['status'] == 'PASS'
    print(name, digest)
for kind in ('original','qualified','prototype'):
    s = read(o/(kind+'-score.json'))
    print(kind, s['status'])
    assert s['status'] == 'FAIL'
result = read(o/'prototype-score.json')
assert result['tracking']['actions'][0]['error_code'] == 105
print(result['tracking'], result['observation'], result['early_commands'])
r = screen(o/'first-lane')
assert r == read(o/'stop-screen.json')
print({k:v for k,v in r.items() if k != 'rows'})
PY
```

Use the explicit basename above. Older lane directories acquired newer
modification times during offline analysis. There is no lane 2 for this
configuration. Use `$p/independent.log`, `pinned.json` and
`retention-check.json` for qualification and retention. In `$o` inspect
`preflight.json`, `live-checks.jsonl`, `first-lane-transport-validation.json`
and the three scores. In `$d` inspect `summary.json`, `states.json`,
`actions.json`, `parameters.yaml`, `poses.json`, `wheel_odom.json`,
`commands.json`, `selected.json`, `downstream.json`, `selector-timing.json`
and `physics.csv`. A successful collection or transport audit alone
does not qualify a drive.

## Previous drive results

| Check | Evidence |
| --- | --- |
| Tests and stationary gate | 216 navigation and 53 estimator tests passed. Control and two aided runs passed both scorers with 6,304 / 6,332 / 6,300 matched IMUs. |
| Latest first lane | 175 identities, all four live loopback transports, authority and 25,234 IMUs passed. No early commands, holds, releases or early rejections. |
| Feedback | Maximum previous receipt to next usable pose was 243.05 ms against 300 ms. An earlier disarmed probe showed an 87.66 ms Python collection pause. The older faults have no proven single cause. |
| Endpoint | Physical error 42.18 mm and 1.34°. Nav2 FollowPath aborted with status 6, error 105. All three full scores failed. |
| Fault stop | 6.002 s observation, 39 poses, 216.20 ms maximum age at match. Zero physical movement in all 2,587 late samples. No accepted success dwell. Three of 29 late speed estimates exceeded 10 mm/s, peaking at 12.319 mm/s. |

Of 46 recorded poses within 50 mm and 5° before the abort, none passed
the planar speed limit of 10 mm/s. The lowest estimate was 15.923 mm/s.
Gazebo and wheel speed each met the stop limits on 30 samples, agreeing
on 29 of those. Wheels underestimated actual motion on one sample.
The exact velocities Nav2 evaluated internally were not captured.
After sustained downstream zero, the estimate first went below 10 mm/s
about 765 ms later. This motivates the proposed experiment. It does
not predict a pass or resolve the separate late estimate issue.

Earlier first lanes at `d-prototype-20261228T204009Z` and
`d-prototype-20261228T205003Z` passed, then their same-setup confirmations
failed for a missed selector deadline and stale feedback respectively.
Never combine passes across setups. The `205724Z` stationary batch
failed its startup transport audit and is unusable for motion.

## Implementation map

Paths below are relative to `Rover/`. Keep production defaults off.

- `tests/navigation/nav2_fixture_config.py` defines Regulated Pure Pursuit,
  StoppedGoalChecker and SimpleProgressChecker. `run_authority_sim.py` in
  that directory generates prototype parameters and matches odometry to
  TF. The current opt-in approach starts slowing 0.18 m before the goal.
- `tests/navigation/run_wheel_aid_gate.py`, `clock_bridge_trial.py` and
  `feedback_window.py` handle bounded trials, live identities, CPU
  placement, full-collection deferral and six-second observation.
  `probe_feedback_delivery.py` and `analyze_feedback_delivery.py` are
  disarmed diagnostics. `screen_lane_stop.py` is offline only.
- `src/rover_navigation/python/authority.py` and `authority_ros.py` own
  selector eligibility, a single pending command and clock confirmation.
  `tracking.py` and `authority_tracking_ros.py` handle action and stop
  acknowledgement. Preserve the gateway and selector safety checks.
- `tests/navigation/prepare_lane_prototype.py` derives single-use scripts
  from the J template. Include any new source, binary, parameters and
  tests in the identity checks. Keep preflight fail-closed. The original 175 checks predate the new plugin. The experiment pins
  187 files before preflight. `score_lane_prototype.py` adds the physical dwell
  and observation checks. Leave both original scorers intact.
- Keep the local `artifacts/navigation/d-lane-repair-20261226T174457871537613Z/v4`
  Point-LIO installation and the sibling directory with suffix
  `-repeat-scan` (J). The four tested profiles are in
  `tests/navigation/fixtures/{clock,imu,lidar,estimator}_loopback_udp.xml`.
  No GPS dependency or additional LiDAR investigation is needed here.

## Pending decision and execution sequence for sensor integration only

**Approved and implemented in the opt-in plugin.** Once the final lane's estimated
pose is inside the existing position and heading tolerances, have the
controller request zero through the regular command chain. Keep the
action active until the existing Nav2 stopped check succeeds or an
existing guard fails. Do not fabricate success, change the speed source,
use truth online, suppress the progress checker or relax any limit.
Test entry, heading mismatch, drift, missing feedback, cancellation,
authority loss and abort before driving. Check that a zero request can
be carried through the current authority protocol without ending the
action prematurely. Resolve any new policy choice with the user.

After resolving the CPU decision, follow the [build, qualification and single-lane commands](navigation_component_d_prototype_report.md#reproduction).
Use the isolated plugin build and both environment exports for each trial.
All five prior qualification directories are exhausted. The Jazzy
container `thirsty_easley` was returned to its original stopped state.
The workspace mounts at `/workspaces/Payload26_27`. Source Jazzy,
`Rover/install` and the fresh test overlay in that order. Use domain 219
and the existing local discovery settings. Check space first. Roughly
1.2 GiB was free. Never remove prior evidence to make space.

1. Preserve the 1 ms physics step, requested 0.65× pacing and CPU split
   (simulation, sensor bridges and harness 0–1, control and clock 2,
   estimator 3). Keep distributed drive, seed 42, geometry, QoS,
   timestamps, all existing limits and the original lane.
2. Preserve the opt-in one- or two-tick track wait strictly below 2 ms
   with confirmation and all guards rechecked. Keep 15 mm/s exclusively
   for final settling after successful FollowPath and acknowledged stop.
   Nav2 still requires 10 mm/s and 0.03 rad/s. Keep the 200 ms dwell on
   both clocks, 3 s settling deadline, 37 s action deadline and full
   six-second observation. Keep the original late estimate test.
3. Any relevant change requires a fresh aid-off control and two aided
   disarmed runs. Recheck all identities, transports, readiness, freshness
   and authority before motion. Run one 2.4 m lane only after qualification.
   Stop on any guard, preserve the complete attempt, investigate before
   retrying and never automatically retry. Score the whole recording with
   both original scorers and the prototype. Verify physical rest for
   every dwell sample and report held, released or rejected commands
   with actual delays.
4. Only after a full pass, run one fresh confirmation on exactly the
   same setup. Update the report and handoff. Pause for review before
   turns. The next milestone is isolated left and right 90° turns before
   the obstacle-free route. `prepare_prototype_turn.py` is unvalidated
   and has never been run live in this prototype. No route, production
   adoption or Components E/F/G at this checkpoint.

## Starter prompt for a fresh agent

```text
Read docs/rover_docs/navigation_component_d_wheel_report.md and the
current section of navigation_component_d_fresh_agent_handoff.md.
Verify the recorded results first. Preserve the workspace, defaults and
all prior recordings. Keep the wheel-only demo and integrated scores
separate. Never use simulator truth online. Only resume Point-LIO if
requested, and get approval before changing its recorder placement.
```
