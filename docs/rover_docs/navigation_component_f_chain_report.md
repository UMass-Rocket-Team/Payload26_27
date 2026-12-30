# Navigation F · Executive through gateway

December 30, 2026. **The full disconnected gate is partial.** The
executive now controls the independent selector through ROS. Renewal
loss and obstacle cancellation passed. The feasible detour and nominal
continuation failed the existing progress and action deadlines. D remains
partial. The [saved checkpoint](navigation_component_f_fresh_agent_handoff.md)
verification passed again, including all seven wheel hashes.

## Implementation

The [executive](../../Rover/src/rover_navigation/python/executive.py)
uses the [ROS authority client](../../Rover/src/rover_navigation/python/executive_ros.py)
to send source selection, goal-bound arm, renewal, revoke and terminal
requests. The client runs in the executive process. It tracks local
evidence and observes selected commands for liveness. The separate
[selector](../../Rover/src/rover_navigation/python/autonomous_ros.py)
owns the actual authorization and is the sole publisher to
`/rover/cmd_vel`. The existing gateway owns
`/diff_drive_controller/cmd_vel`. The executive waits for the remote
arm and terminal acknowledgements. A subsequent goal needs new stopped
evidence after remote selection. A changed map requires a fresh grant.

The [chain fixture](../../Rover/tests/navigation/f/test_chain.py) uses
real Nav2 actions, the test-only UUID-aware controller server, guarded
perception and the existing C++ planner binding. A recording subscriber
is the sole downstream consumer. The fixture integrates only the gateway's
limited output at 10 ms intervals, including the ramp after withdrawal.
The synthetic feedback holds the last output for at most 500 ms in ROS
time. The [earlier executive fixture](navigation_component_f_process_report.md)
integrated accepted candidates directly. The gateway ramp makes the two
experiments materially different.

## Results

| Case | Evidence |
| --- | --- |
| Renewal loss | Trials 6 and 9 passed. In trial 9 the executive stopped its callbacks 7.7 ms after the last renewal. Nav2 stayed active. The selector output first reached zero at 32.1 ms and the gateway at 91.4 ms. The selector logged authorization expiry. The first recorded zero after the 250 ms deadline arrived at 255.1 ms. No nonzero request arrived after expiry. |
| Obstacle on the first leg | Trials 6 and 10 passed. Trial 10 detected the obstruction 128.1 ms after injection. The first selector zero arrived 8.3 ms after detection. The gateway reached zero at 245.4 ms. The action was cancelled and terminal acknowledgement and stopped dwell completed at 414.3 ms. The executive reported BLOCKED with no bypass or subsequent goal. |
| Feasible detour | Trial 6 completed the pivot, then advanced 10.56 mm on the first leg in 3.00 s against a 50 mm minimum. The executive stopped in FAULT. Trial 10 turned 1.59° in 3.00 s against a 5° minimum and stopped on the first pivot. Neither trial reached rejoin. |

The 20 Hz gateway ramps at 0.30 m/s² and 0.75 rad/s². In trial 6
the first translation had 27 map changes in three seconds. The selector
requested up to 0.15 m/s. The gateway peaked at 0.01545 m/s and averaged
0.00377 m/s over 60 samples. In trial 10 the pivot had 27 map changes
in three seconds. The selector requested 0.5 rad/s. The gateway peaked
at 0.03764 rad/s and averaged 0.00935 rad/s in magnitude. A new map
withdraws the old target. The timing of each fresh request relative to
the gateway tick determines whether consecutive ticks can build speed.
The two successful obstacle trials demonstrate that progress varies
between runs with the same configuration.

Trial 10 recorded one nonzero Spin request 8.7 ms after the executive
detected the progress fault. The revoke acknowledgement arrived at
17.8 ms, and the first recorded gateway zero arrived at 50.0 ms. No
nonzero request was recorded after acknowledgement. The observation is
a subscriber receipt time, so the record cannot establish whether the
selector published that request before or after the executive detected
the fault. The remote action was cancelled and acknowledged.

## Corrections and retained failures

Trial 4 exposed a renewal arriving after terminal acknowledgement.
The client now stops renewing on the action result and drains the
outstanding renewal before requesting terminal acknowledgement. Trial 5
exposed a readiness race. The client starts a new stationary window
on remote selection acknowledgement. Trial 7 exposed executive callbacks
that remained active during the expiry injection. Trial 9 isolated the
injection from both selected-output and map callbacks. Trial 8 exposed
a publisher whose discovery name was still unknown. The fixture now
waits for the exact single publisher on each boundary.

The separate regression passed 348 tests with two stationary action
cases deselected. The gateway motion test passed. All trials remain in
`Rover/artifacts/navigation/f-chain-5Ilriu8e/`. Each chain recording
includes the executive transitions, service requests and acknowledgements,
selected and limited commands, synthetic pose samples and action results.
The Jazzy container was returned to stopped.

## Review decision

Keep the 250 ms command and authority budgets, 300 ms evidence bounds,
200 ms stopped dwell, progress thresholds and gateway limits. The
next decision is whether to investigate map withdrawal and gateway
tick alignment in a controlled disconnected timing experiment. A change
to the withdrawal policy or upstream control rates requires review.
The tests used synthetic feedback with no drivetrain or Gazebo. Physical
stopping, sensor-integrated D and G remain open.

## Reproduction

Run from the Jazzy container's Rover directory with the existing underlay.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=$(mktemp -d artifacts/navigation/f-chain-XXXXXXXX)
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_map_bridge rover_control rover_navigation rover_perception \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$out/install/local_setup.bash"
PYTHONPATH="$out/build/rover_perception:$PYTHONPATH" python3 -B -m pytest -p no:cacheprovider \
  -q --tb=short --basetemp "$out/actions" tests/navigation/f/test_chain.py
```
