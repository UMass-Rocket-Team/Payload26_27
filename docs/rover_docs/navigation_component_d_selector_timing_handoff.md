# Component D selector timing repair

Use this handoff in the existing paused goal chat. The goal remains incomplete
and Component D remains PARTIAL. The starting prompt below authorizes the
experimental behavior when the user sends it. The previous approval covered
one lane attempt, which has already run.

## What happened

Gazebo publishes simulation time on /clock. Nav2 and the selector apply those
updates independently. A command can arrive between the two callbacks.
The selector currently revokes authority immediately when a selected command
has a negative age. The proposed change gives a single eligible command a
brief opportunity to wait for the selector's own clock to catch up.

Read these records in order. Paths are relative to the repository root.

1. [Phase 3 lane report](navigation_component_d_phase3_first_lane_report.md)
   and [current delivery handoff](navigation_component_d_clock_delivery_handoff.md).
   The controller stamped 16.024 s while the selector read 16.023 s. The
   selector rejected the command, stopped the rover and left it 1.280246 m
   short. All 13,561 IMUs matched and both stop checks passed. The lane
   recording lacks the selector's matching clock callback time.
2. [Disarmed timing review](../../Rover/artifacts/navigation/d-command-timing-20261226T003100Z/review.md)
   and [offline replay](../../Rover/artifacts/navigation/d-command-timing-20261226T003100Z/offline-replay.json).
   The investigation proposed at the end of Phase 3 has already run. One
   launch setup failed. One live startup produced two zero stamps and an
   early progress abort. Four subsequent observations matched 124 nonzero
   commands to selector callbacks. Of these, 64 had zero age and none were
   early. The startup fault remains open.
3. [Earlier scripted trace](../../Rover/artifacts/navigation/component-d-investigation-20261222T223724805813Z/clock-analysis.json).
   The selector applied 7.397 s exactly 581,250 ns after rejecting a command
   stamped 7.397 s at local time 7.396 s. This demonstrates the ordering
   problem in a different run. The offline replay used this timing with a
   synthetic armed track fixture and the original authority core. The lane
   catch-up delay in that replay was hypothetical. The 2 ms value is an
   experimental deadline, with no measured guarantee of sufficiency.
4. [Stationary qualification](navigation_component_d_phase2_estimator_report.md)
   and [goal brief](navigation_component_d_delivery_goal.md). The previous
   stationary set passed on the four participant profiles. A selector change
   requires fresh qualification. Use this handoff for the next action and
   the goal brief for the overall completion criteria.

## Implement an opt-in experiment

Inspect `Rover/src/rover_navigation/python/authority.py` and
`authority_ros.py`, the authority launch, the gateway, and the current
authority tests. The core owns the command checks. The ROS adapter reads
the local clock, forwards the original message and publishes zero on
revocation. The existing callback trace is
`Rover/tests/navigation/trace_authority_selector.py`.

- Keep immediate rejection as the default. Enable the experiment explicitly
  in the isolated test configuration. Limit it to the armed, selected
  autonomous track source with a bound action and a valid advancing clock.
  Only an otherwise eligible command exactly 1,000,000 ns ahead qualifies.
  This is one tick of the current 1,000 Hz validation fixture. Reject other
  future stamps through the original path. Preserve normal inactive-source
  behavior and existing validation for all other sources and control requests.
- Capture the original message, receipt monotonic time, generation, source,
  action and phase fence. Allow one pending command. Keep its original stamp
  and payload. Never refresh the command watchdog or heartbeat while waiting.
  A conflicting selected command must invalidate the pending command and
  follow the stop path. Handle explicit stops and revocation immediately.
- Return from the command callback. Use event-driven clock confirmation and
  a steady deadline. Check the actual selector clock after its update is
  applied. An independent /clock subscription alone cannot prove this.
  Inspect the installed Jazzy time source before choosing the integration.
  Avoid blocking, busy waiting, private API dependencies and a second clock
  authority. Serialize release and invalidation. If the design needs a
  broader change, present it for review.
- At release require elapsed steady time strictly below 2,000,000 ns and
  local ROS time at or beyond the stamp. Recheck the full original age
  guard, source, generation, action, fences, ordering, heartbeat, feedback
  and watchdogs. Keep the original receipt time for timeout accounting.
  Forward the original message exactly once. A timer firing late must never
  release an expired command. Record actual timer dispatch and zero-output
  delay separately from the deadline. Python scheduling cannot guarantee
  an exact physical stop time.
- Clear pending state on expiry, rewind, invalid clock, cancellation,
  terminal acknowledgment, handover, revocation, malformed inputs, shutdown
  or any loss of authority. Prevent a late callback from releasing an old
  generation. Preserve the existing stop and fault reporting. Record
  receipt, clock application, decision, output and expiry on one steady
  timebase. Keep the original guard at the actual forwarding decision.

## Verify before motion

Start with deterministic tests and an isolated ROS fixture with a synthetic
output sink. Test the measured 581,250 ns delay, same-tick arrival, both event
orders, exactly 2 ms, late callback, no update, skipped tick, pause, rewind,
stale evidence, expired heartbeat, conflicting or duplicate command, invalid
stamp, cancellation, handover, shutdown and re-arm. Check the original
message, one release at most, zero on fault and original watchdog timing.
Exercise the default strict path and unchanged manual, scripted and Spin
behavior. Use synthetic authority only in the isolated fixture. Keep the
real rover simulation disarmed during diagnostics.

Use the existing `thirsty_easley` Jazzy container. Verify its identity and
entry state against the delivery handoff. The previous session restored it
stopped. Use an isolated build and verify which selector executable and
Python module actually load. From the container workspace, source
`/opt/ros/jazzy/setup.bash` and
`/workspaces/Payload26_27/Rover/install/local_setup.bash`, then source the
isolated test overlay as appropriate. From `/workspaces/Payload26_27/Rover`
run the relevant existing tests, including
`python3 -m pytest -q tests/navigation/test_authority.py tests/navigation/test_authority_ros.py`.
Inspect the integration fixture before running it. Keep runtime trials serial
and avoid concurrent builds, tests or replay during simulation.

For live observations, inspect
`Rover/artifacts/navigation/d-command-timing-20261226T003100Z/run.py`
and `analyze.py`. Use fresh copies and output paths. The historical script
pins the old 59 identities and must reject changed source. Record new hashes
and explain the intended differences. Keep the existing four profiles and
the original clock, IMU, LiDAR, estimator, geometry, gateway and command
contracts. The disarmed controller fixture bypasses the actual arm path,
so use its results for timing evidence only. Preserve the earlier zero-stamp
startup failure and investigate any recurrence.

If the experiment passes, bind the exact selector implementation, launch
setting and procedure into the strict runner's qualification identity.
Verify a changed setting or binary invalidates old scores. Use the Phase 2
report's stationary commands as templates in a new artifact root. Require
one fresh complete aid-off control and two aided stationary passes, with the
original scorer, all four profiles, unique partitions, domain 219 and seed 42.
Keep the 150 ms age and 256-sample limits and the original full windows.
Record all attempts and stop on unresolved faults. A stationary pass cannot
demonstrate an armed release or clear the controller startup risk.

Before edits, snapshot tracked and untracked changes, vendor state, prior
artifact identities and original candidate logs. Preserve all prior failures.
Save per-trial generated logs, restore the originals and verify preservation
and container state at closeout. Never reset or clean the checkout or reuse
an output directory. Update the delivery handoff and report the measured
results, remaining uncertainties and exact next decision. Pause the goal
before driving. A new first-lane attempt requires separate approval.

## Message for the paused agent

```text
Resume the existing Navigation D goal from
docs/rover_docs/navigation_component_d_selector_timing_handoff.md.

I approve the opt-in selector experiment described there. For one otherwise
valid armed track command exactly one simulation tick ahead, allow a single
pending command for less than 2 ms of steady time. Require actual local
clock confirmation and all original checks before forwarding it once.
Preserve the original receipt time and stop on timeout or invalidation.

Implement and test this in isolation. Keep the real simulation disarmed.
If it passes, bind the exact configuration and run fresh stationary
qualification as described. Preserve all evidence and report any failure.
Pause for my review before any driving test. Keep the goal incomplete.
No turns, full route, production default change or E/F/G work.
```
