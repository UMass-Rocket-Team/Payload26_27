# Component D — flat-world Gazebo demonstration using wheel odometry

Use this brief in the existing paused goal chat. The message at the end
authorizes the revised prototype scope when sent. The deliverable is a
repeatable autonomous route in a controlled, obstacle-free Gazebo world.
Record the original Point-LIO integration gate as open and retain its
scores. The user prioritizes working navigation over estimator accuracy
and simulation throughput.

## Why this is a useful shortcut

Read the [latest handoff](navigation_component_d_fresh_agent_handoff.md)
and [feedback report](navigation_component_d_feedback_report.md).
The zero-on-goal-entry plugin passed its tests and loaded in Nav2.
Five qualification batches stopped before driving. The 10 s wall window
requires at least 5 s simulated time. Several runs achieved 4.4–4.8 s.
The wheel aid also needs timely scan pairs. At 0.45× speed a 273 ms
simulation interval takes about 607 ms of wall time, already longer than
the 600 ms wheel history budget. Further slowing this configuration or
changing scan density would require new estimator qualification.

The [previous prototype](navigation_component_d_prototype_report.md)
drove two straight lanes with the distributed drivetrain. An offline
screen of the wheel twist journals suggests that wheel feedback may be
adequate for this fixture. In each of the two directories
`Rover/artifacts/navigation/d-prototype-20261228T161058Z-lane{1,2}/first-lane/`,
integrate the previous `wheel_odom.json` forward speed and yaw rate over
each consecutive stamp interval clipped to `summary.json`'s
`reference_stamp_ns` through `prototype_dwell.end[0]`. Start at the
origin with zero heading. Advance the position at the midpoint heading.
The resulting distances to (2.4, 0) are 21.1 and 33.5 mm. Using the
following sample instead gives 20.7 and 33.1 mm. These are estimates
from recorded twist, with no live controller feedback loop. The wheel
stream lacks receipt times and can misrepresent slip or rest. The
[earlier stop analysis](navigation_component_d_feedback_report.md#why-the-controller-kept-driving)
shows why independent offline physical checks are necessary.

## Build the simplest isolated demonstration

1. Use the existing flat world, distributed contact drive, Nav2,
   selector, gateway, zero-on-goal-entry controller and known-free
   fixture map. Reuse the current clock handling and test-only selector
   options. Use the current 0.65× target and 1 ms physics step initially.
   Retain the original command, timestamp, stop, progress, cancellation
   and freshness checks, including the six-second post-stop observation.
   Keep the existing opt-in final settling behavior limited to its
   approved single-lane scope. Do not extend it to transitions.
2. Add a separate test-only launch and runner using the existing
   `Rover/tests/navigation/authority_sim.launch.py` and
   `run_authority_sim.py` as templates. Explicitly set
   `imu_enabled=false`, `lidar_enabled=false`,
   `localization_odometry=false` and `experimental_distributed_drive=true`.
   Omit Point-LIO and body odometry from this fixture. Use the
   [drivetrain configuration](../../Rover/config/drivetrain/tracked_rover_controllers.yaml)
   with measured wheel position feedback, `open_loop=false`, and
   `enable_odom_tf=true`. Inspect the actual output topic before wiring
   it. If needed, remap the controller's odometry publisher to
   `/odom` in the isolated launch, or use one explicit, lossless
   relay preserving original messages, frames and stamps. Ensure one
   canonical source and one owner of `odom -> base_link`. No simulator
   truth, pose resets or command-derived odometry in the control loop.
3. Check the installed controller's actual topic, stamp, TF and QoS
   behavior. Require matched original stamps, correct frames, valid
   feedback and fresh stopped dwell before arming. Adapt the fixture's
   expected odometry owner in this mode only. Use the normal ownership
   checks for the selector and gateway. Verify all twelve contact joints
   and live controller parameters. A read-only disarmed readiness test
   must establish the new feedback path before motion. Keep the
   controller plugin and lifecycle checks from the latest handoff.
4. Use a separate wheel-prototype report and qualification check.
   Keep the existing IMU/Point-LIO scorers and all previous results
   intact. Record and verify the exact new source, installed binaries,
   launch, model, profiles, topics, parameters and procedure. Exercise
   missing/stale feedback, invalid TF or stamps, lost authority,
   cancellation and stop behavior in isolated tests. Run fresh disarmed
   windows with matched odometry and TF, full freshness and stationary
   feedback, zero outputs and no unexpected motion. Report coverage
   and measured real-time factor. Requalify any relevant change.
5. Run the original 2.4 m first lane, then a fresh confirmation if it
   passes. Verify live command ownership, full action completion, zero
   output, stopped dwell, no faults through the full observation period,
   and offline physical rest. Use the existing physical observer and
   offline scoring logic for actual displacement, cross-track, heading,
   stop timing and drift. Preserve the original accuracy comparisons.
   Report any accuracy misses separately from functional completion.
   A physical stop failure, unexpected motion, stale feedback, authority
   loss or failed action blocks progression. Preserve every failure and
   diagnose before another attempt.
6. After two successful lanes, verify isolated left and right 90° turns
   on the same configuration. Use the [pivot runner](../../Rover/tests/navigation/run_authority_pivot.py)
   as a template. Then run the original three-lane obstacle-free route
   with the explicit stop, align and translate sequence. Require all
   five translations and four turns, no skipped segments, verified
   intermediate and final stops, and no uncommanded motion. Confirm
   that a single-lane goal-entry plugin is appropriate for each segment
   before enabling it for the route. Use the existing stock controller
   for other segments if necessary. A changed procedure needs its own
   validation. Report the exact commands and results for each step.

The full route is the prototype milestone. Keep the result scoped to
wheel feedback in this controlled Gazebo fixture. Track the original
sensor-integrated D gate as outstanding. No default adoption or hardware
claim. Check disk capacity before launching. The VM had only about
1.2 GB free at the last check. Preserve the dirty tree and evidence.
Use fresh output paths, serial trials, distinct partitions and the
existing Jazzy container. Restore its original state at closeout.

## Message for the paused agent

```text
Resume the existing goal using
docs/rover_docs/navigation_component_d_wheel_demo.md.

I approve the revised Gazebo-only prototype scope. Use measured wheel
odometry and its TF as the sole navigation feedback on the flat,
obstacle-free fixture. Disable Point-LIO, IMU and LiDAR in this
isolated profile. Keep the original integrated D results open.

Prioritize a working route. Verify feedback and authority while
disarmed, then run the first lane and confirmation, isolated left
and right turns, and the full three-lane route in that order. I
authorize those stages conditionally on their prerequisites passing.
Report progress without pausing between successful stages.

Keep all command, freshness, stop and fault protections. Use simulator
truth only for offline scoring. Report accuracy misses separately.
Preserve all recordings and defaults. Check space before starting.
Stop failed runs, investigate before retrying, and ask me only for
a concrete blocker or a further change to the approved scope.
```
