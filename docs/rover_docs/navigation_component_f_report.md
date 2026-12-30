# Navigation F · Disconnected executive and selector

December 29, 2026. **The first disconnected gate passed.** The
[handoff](navigation_component_f_fresh_agent_handoff.md) checkpoint is still
at `9db2c29c1d52afddc827efe6adcd483a3326c3c9`. The saved E checks and all
seven wheel-stage hashes passed again. D remains partial. The [wheel-only
route](navigation_component_d_wheel_report.md) missed the 0.100 m objectives
with 1.204 m endpoint error and 1.040 m p95 cross-track error.

## Implementation

The [executive](../../Rover/src/rover_navigation/python/executive.py) consumes
a bound route and matched feedback. Readiness requires 500 ms of advancing
stationary evidence on both clocks and healthy dependencies. An explicit
start begins the route. The [segment tracker](../../Rover/src/rover_navigation/python/tracking.py)
has an opt-in supervised mode for post-acknowledgement settling and suspension
of a nominal translation. The executive freezes progress on obstruction, stops,
cancels and waits for the terminal result and a fresh 200 ms stationary dwell.
It requests a plan while stopped. A no-path result allows one retry on a
material map change within three seconds. A superseded or timed-out plan
faults. An obstruction on a committed detour stops with `BLOCKED`.

The executive uses a distinct UUID for each goal. It keeps the detour side
and corners, recomputes the outgoing tangent from the stopped pose and
checks the rejoin against the original segment. Only after a verified
rejoin does it record the bypass and resume the same segment. Each new
source selection also requires a fresh selector dwell before arm.

The [selector](../../Rover/src/rover_navigation/python/autonomous.py) wraps
CommandAuthority. The executive renews at 20 Hz in the fixture. A renewal
and a candidate must agree on authority generation, source, goal UUID and
map epoch and generation. The selector checks the original command, matched
pose and swept corridor. Map changes withdraw the grant and zero active
motion. A new grant requires fresh validation. The selector checks expiry
on its independent tick and before each candidate and renewal. It bounds
both receipt age and original issue age to prevent queued renewals extending
authority. Expiry latches a fault and clears the grant.

## Evidence

The [fixture](../../Rover/tests/navigation/test_executive.py) supplies the
clocks, synthetic odometry and TF, checked map results, planner results and
action outcomes. It records the selector output in memory.

| Case | Observed result |
| --- | --- |
| Executive stops renewing, fresh candidates every 50 ms | Last grant to zero 250 ms. Candidate at expiry rejected. Late renewal rejected. |
| Executive and command stream both silent | Timer published zero at 250 ms. A separate timer dispatched 1 ms late published zero at 251 ms. |
| Delayed renewal | Zero at 250 ms from original issue even when receipt was 100 ms later. |
| Detour | Four Spins and three translations, each with a verified stop. Rejoined at 0.75 m, accounted for the bypass, finished the original lane and verified final stop. |
| New obstacle on first leg | Zero on the injected map update, cancellation, stopped dwell and BLOCKED. No further leg or bypass. |
| Faults and handover | Old goal, generation and map conflicts rejected. Stale inputs, rewind, pause, missing terminal acknowledgement and no progress inhibited motion. Manual takeover suspended autonomy. |

The initial build ran before the registered test file existed. The first
test run passed 296 cases and failed two. Missing servers had interrupted
pose observation, invalidating the reference. Cancellation during settling
left the old endpoint check active. Both were corrected. The final combined
run passed **309 tests**, including **34 F cases**. The registered CTest
target also passed. Logs and the isolated overlay are in
`Rover/artifacts/navigation/f-disconnected-EE39P6mu/`, including
`log-build/`, `test1.log`, `test5.log` and `ctest2.log`.
The Jazzy container was returned to stopped.

## Reproduction

Run from the Jazzy container's Rover directory with the existing underlay.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
out=$(mktemp -d artifacts/navigation/f-disconnected-XXXXXXXX)
colcon --log-base "$out/log-build" build --base-paths src --build-base "$out/build" \
  --install-base "$out/install" --packages-select rover_navigation --executor sequential
source "$out/install/local_setup.bash"
python3 -B -m pytest -p no:cacheprovider -q --tb=short tests/navigation/test_executive.py \
  tests/navigation/test_{authority,tracking,reference,route,selector_clock_wait}.py
ctest --test-dir "$out/build/rover_navigation" -R '^test_executive$' --output-on-failure
```

## Review boundary

The timer and candidate events are serialized by the fixture. Zero timings
are controlled-clock results. Physical braking, real scheduling latency and
live map turnover remain unmeasured. The fixture supplies the outcome of
mirror and swept checks and a deterministic detour. It uses exact synthetic
pose matching and does not exercise the C++ planner, ROS action adapters or
the gateway. Manual takeover latches suspension. A resume interface remains
open. No production launcher or controller settings changed.

The next decision is whether to connect the C++ planner and propagate the
executing goal UUID through the checked command adapters in a disconnected
ROS test. That test should measure timer dispatch latency, map turnover
and delayed messages across action transitions before considering driving.
