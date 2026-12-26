# Navigation D selector timing experiment

December 26, 2026, Eastern time. **Stationary qualification passed. Component D
remains PARTIAL. The goal is paused for review before any driving.**

[S, the evidence directory](../../Rover/artifacts/navigation/d-selector-timing-20261226T014441699576759Z/)
contains the six new recordings, the isolated build, synthetic traces and
preservation records. All paths below are relative to S unless specified.
The [experiment brief](navigation_component_d_selector_timing_handoff.md)
and [failed first lane](navigation_component_d_phase3_first_lane_report.md)
explain the scope. The original lane stopped 1.280246 m short after a
16.024 s command arrived at selector time 16.023 s. That recording cannot
tell us when the selector applied 16.024 s. A 581,250 ns catch-up was
measured in a different scripted run. The 2 ms deadline remains experimental.

## Implementation and scope

The default is immediate rejection. The isolated runner requires
`--experimental-track-clock-wait` and all four tested participant profiles.
The test launch passes `experimental_track_clock_wait:=true` to the authority
launch. Only the selector opts in. No gateway, transport, route, geometry,
estimator, timestamp, QoS or numerical guard changed.

- `Rover/src/rover_navigation/python/authority.py` holds one otherwise
  eligible nonzero command exactly 1,000,000 ns ahead for an armed track
  source with a bound action. It retains the message, original steady receipt,
  generation, source, action and phase fences. Waiting refreshes neither the
  heartbeat nor the command watchdog. Release rechecks the original age,
  ordering, feedback, clock, watchdogs and authority. A conflicting selected
  input, explicit stop, expiry or loss of authority clears the slot.
- In installed Jazzy, the time source applies the override to the node
  clock. `authority_ros.py` uses a public post-jump callback on that clock
  to wake a guard condition. Confirmation runs after the update in the
  mutually exclusive callback group. It checks the actual local time and
  the exact pending object. Rewind invalidates the wait. A steady timer
  handles missing updates. The forwarding decision requires elapsed time
  strictly below 2,000,000 ns even if timer dispatch is late. The original
  message is published once. Python scheduling and publication can add delay.
- `Rover/tests/navigation/{clock_bridge_trial,run_wheel_aid_gate}.py`
  bind the installed selector, module, launch hash, setting and procedure
  to the stationary reports. The live node writes `selector-identity.json`
  and `selector-timing.json`. The runner checks identity against the source,
  installed overlay and launch command. The old E2 scores cannot qualify
  this configuration.

## Isolated checks

The final v2 overlay passed 98 authority, adapter and selector tests
(`overlay-tests.log`) and 20 identity, scoring and input-analysis tests
(`identity-tests.log`). Coverage includes the measured delay, both arrival
orders, skipped tick, exact deadline and later decisions, stalled and rewound
clocks, stale feedback, lost heartbeat, ordering, invalidation, handover,
shutdown and stale events after re-arm. Strict default, manual, scripted and
Spin checks remain. Changing the executable, module, launch or setting
invalidates qualification. The preliminary build and logs remain in S.

The isolated domain 220 fixture used synthetic armed evidence and a remapped
sink. In the command-first case a real ROS subscription took the command.
The other cases invoked the input callback directly. Clock updates used ROS.
Times below are ns from original callback entry on the same steady clock.
See `overlay-tests-sink/` and `review.json`.

| Case | Clock applied | Timer dispatched | Decision | Publish start for zero | After publish |
| --- | ---: | ---: | ---: | ---: | ---: |
| Command first, released once | 531,572 | — | 718,817 | — | 736,650 |
| No update, zero | — | 2,259,574 | 2,287,157 | 2,300,615 | 2,323,781 |
| Delayed executor, zero | — | 4,627,813 | 4,657,354 | 4,671,145 | 4,692,395 |

Clock-first forwarded once without waiting. Conflict and rewind produced
only zero. The deadline bounds permission to release. The last column
records a local observation after publish returned. It cannot establish
physical stop time. In domain 218 the existing selector and gateway
`authority_fixture.command_validation` passed against synthetic feedback
and a sink, including intentional selector loss (gateway zero after 0.666 s).
See `synthetic-integration.json` and `commands/`. The combined integration
test also executes route and turn actions, so only its command section ran.

## Disarmed controller timing

Three serial aided observations used the prior controller-only probe,
a passive selector callback observer and the same additional 2 s observation
as the earlier disarmed-3. Each direct FollowPath was canceled after its
1.5 s observation with cancellation acknowledged. The fixture bypasses
arming. See `diagnostic-protocol.json`, `disarmed-*-audit.json` and the
complete per-run controller logs. Controller publication stamps matched
all 99 selector receipts in order, including the zero commands.

| Observation | Moving commands | Age zero | Maximum age | Clock callbacks |
| --- | ---: | ---: | ---: | ---: |
| 1 | 31 | 22 | 9 ms | 13,505 |
| 2 | 31 | 17 | 9 ms | 10,471 |
| 3 | 31 | 24 | 11 ms | 10,661 |

No moving command had a zero or future stamp. None exercised the wait.
The [earlier startup failure](../../Rover/artifacts/navigation/d-command-timing-20261226T003100Z/review.md)
with two zero stamps and an early abort remains unresolved. The previous
controller lifecycle timeout also remains relevant. These observations
cannot predict the catch-up delay during an armed lane.

The gateway logged 2, 2 and 1 timestamp rejections before the respective
controller goals and one in each stationary run. All selector outputs
were zero. The gateway message groups invalid, stale and future stamps,
so the specific cause of each rejection is unknown. The selector's
disarmed zero trace repeats its last revocation reason, including startup
`invalid clock`, even after local time advances. Controller observation
2 also logged stale or future odometry while disarmed. Logs retain the
Point-LIO missing `time` field warnings and process exits with code −2
after SIGINT during teardown. No nonzero output reached the drivetrain.

## Fresh stationary qualification

The original complete 10 s steady windows ran serially with distinct
Gazebo partitions, domain 219, seed 42 and 1,000 Hz native IMUs. The
150 ms and 256-sample limits were unchanged. Both scorers passed all three
recordings. `independent.py` ran the preserved original scorer with SHA-256
`82cd1962e2d24148131f5f898c7ffc40bf1f4d73501e85dd72e181d010cb0761`.
All common metrics agreed exactly. The separate qualification checks
verified the configuration, roles and partitions. See `independent-check.json`
for report hashes and `*-baseline-score.json` for original scores.

| Run | Steady s | ROS window s | IMUs | Max ROS / receipt age ms | Peak queue | Applied rest updates |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| Control | 10.021 | 5.700–14.702 | 9,003 | 35 / 47.118 | 44 | Aid off |
| Aided 1 | 10.024 | 5.995–14.507 | 8,513 | 39 / 48.730 | 37 | 31/31 |
| Aided 2 | 10.022 | 8.368–17.217 | 8,850 | 32 / 52.518 | 40 | 32/32 |

All 26,366 native samples matched observer receipts and estimator callbacks
with zero timestamp error, missing samples, duplicates or future callbacks.
No integration gap, overlap or input latch occurred in the scored windows.
Canonical stationary checks passed. Both aided geometry windows passed
with a maximum coverage gap of 273 ms. Stationary runs omit action servers.

## Audit and preservation

All six `*-transport-validation.json` audits passed. The four participants
loaded the pinned executables, libraries and profiles. Sampled DDS receive
ports matched process sockets on 127.0.0.1 with no observed SHM threads.
Active snapshots bracketed each window. The raw network audits retain two
transient /proc read failures, one thread in disarmed-1 and one process
in aided-2. These observations are sampled. LiDAR graph reliability was
BEST_EFFORT and durability VOLATILE. The graph cannot verify history depth.

Every run remained disarmed. No authority action request, pending command,
release or forward was observed. Selected and downstream messages and all
finite physics wheel commands were zero. Each physics recording had one
uninitialized leading row. All 1,004 raw cloud hashes matched their manifests.
`closeout.json` records generated logs per trial and restoration of all
three original candidate logs. The idle `thirsty_easley` container was
restored to its original stopped identity, mounts, PID 0 and exit 0.

`initial-manifest.json` and `before/` preserve the starting checkout and
vendor. HEAD changed from 60002ad to 4867038 between sessions, including
early experiment edits. Use `final-changes.json` against the initial
snapshot for the full delta. The historical 59 pins were left intact.
`changes.json` records five replacements in the fresh set for the authority
core, adapter, simulation launch, runner and identity helper. The extra
four pins cover the installed node, installed module and both source and
installed authority launch files. All 63 pins were rechecked at closeout.

## Reproduction and review gate

The commands below document the sequence. Keep S immutable. Any authorized
repeat needs new output paths, a matching overlay and fresh identities.
The protocols, `*-command.json` files, generated launchers and child process
commands retain exact trial inputs. No trials ran concurrently.

```bash
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source /workspaces/Payload26_27/Rover/install/local_setup.bash
out=$PWD/artifacts/navigation/d-selector-timing-20261226T014441699576759Z
colcon --log-base "$out/v2/log" build --base-paths src --packages-select rover_navigation \
  --build-base "$out/v2/build" --install-base "$out/v2/install" --cmake-args -DBUILD_TESTING=OFF
source "$out/v2/install/local_setup.bash"
SELECTOR_FIXTURE_OUTPUT="$out/overlay-tests-sink" python3 -m pytest -q \
  tests/navigation/test_{authority,authority_ros,selector_clock_wait}.py
PYTHONPATH="tests/navigation:$PYTHONPATH" python3 -B -c \
  'from pathlib import Path; import sys,authority_fixture; print(authority_fixture.command_validation(Path(sys.argv[1])))' "$out/commands"
python3 -m pytest -q tests/navigation/test_{clock_bridge_trial,wheel_aid_scoring,delivery_input_analysis}.py
python3 -B "$out/observations.py"
python3 -B "$out/audit.py" disarmed-1 disarmed-2 disarmed-3
python3 -B "$out/run-stationary.py"
python3 -B "$out/independent.py"
```

**Decision requested after review** — whether to authorize one new attempt
at the original first lane only. Use S/v2 and `stationary-aided-2-command.json`
for the exact selector option, estimator, observer and four profile paths.
Use `stationary-aided-2-score.json` as primary and
`stationary-control-score.json` and `stationary-aided-1-score.json`
as companions. Before motion verify all identities and runtime audits,
lifecycle readiness, input freshness and authority. Preserve the complete
attempt and stop on any guard failure. No automatic retry. Relevant changes
require fresh stationary qualification. No turns, full route, default
adoption or Components E/F/G.
