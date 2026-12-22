# Simulated motor response: first review checkpoint

This is the retained first-checkpoint record. See the
[closeout validation](simulation_motor_response_closeout.md) for the subsequent
authorized 100 ms candidate and integration results.

December 21, 2026. **The 50 ms candidate fails the 100 Hz acceleration-capture
gate.** It substantially improves acquisition, but its remaining phase-dependent
impulse bias is too large for the criterion declared before recording. Defaults
remain unchanged. No localization smoke or lawnmower run was authorized by this
checkpoint, and neither was run.

## Installed behavior and implementation

The existing ARM64 Jazzy container has `gz_ros2_control` **1.2.20**, and controller
manager / hardware interface **4.50.0**. The demo package is not installed; its
matching release source was inspected and archived. The
[1.2.20 control plugin](https://github.com/ros-controls/gz_ros2_control/blob/1.2.20/gz_ros2_control/src/gz_ros2_control_plugin.cpp#L470-L522)
calls hardware writes in every PreUpdate, and controller reads/updates in
PostUpdate on the 10 ms control period. The
[stock hardware write](https://github.com/ros-controls/gz_ros2_control/blob/1.2.20/gz_ros2_control/src/gz_system.cpp#L774-L796)
places the held velocity target directly into `JointVelocityCmd`. The
[matching demo](https://github.com/ros-controls/gz_ros2_control/blob/1.2.20/gz_ros2_control_demos/src/gz_custom_system.cpp#L249-L266)
constructs its low-pass filter using controller `update_rate`, although its
write is called at physics rate. Its nominal filter settings cannot be assumed
to describe physical time correctly in this configuration.

The final experiment is the additive
[`rover_sim_response` Gazebo system](../../Rover/src/rover_sim_response/response.cpp).
The stock hardware plugin and all wheel interfaces remain intact. The new
system executes PreUpdate at priority 100, after stock priority 0 and before
Physics::Update. It approaches each stock target using
`applied += (1 - exp(-physics_dt / tau)) * (target - applied)`.
It takes timing directly from Gazebo UpdateInfo, skips paused/zero-duration
steps, and only touches the two front-wheel command components. Rear rollers
remain passive. This is an **uncalibrated kinematic lag**, not a measured motor,
current controller, torque limit, or electrical model.

The standalone simulation launch adds the plugin only when
`experimental_motor_response_tau_s` is explicitly set. The default `off` leaves
model expansion unchanged; `0` is a stock pass-through instrumentation control;
`0.05` is the tested candidate. The library resolves through its installed package
prefix. No vendor patch, source-model edit, C&C change, sensor change, estimator
tuning, or image rebuild was made. The localization/perception wrapper launches
do not yet forward this experimental argument.

## Capture contract and measured result

The [test README](../../Rover/tests/motor_response/README.md) declares the criteria
and reproduction commands. Each transition must have signed X impulse error
at most `max(0.01 m/s, 5% of |actual delta velocity|)`, both at published 100 Hz
and at every one of ten offline instantaneous phases. A stricter 0.005 m/s
physics integral check validates the oracle. Full-window residual, boundary
coverage, acquisition spacing, settled speed, callback cadence and wheel feedback
are checked separately. These are bounded input-fidelity criteria, not mission
or hardware acceptance tolerances.

Two complete **18 s simulation-time** stock/candidate pairs use request schedule
offsets of **3 and 7 ms**, fixed **1 ms physics**, original **100 Hz IMU**, and
stock **180x11 LiDAR**. Each includes settle, forward start/hold/stop, reverse
start/hold/stop, forward recovery, source silence, recovery, gateway exit,
controller timeout and final settling. Each sends the same 300 speed requests
through `/rover/cmd_vel`; the unchanged gateway is the sole downstream publisher.
Relative request stamp jitter between each pair reached 5 / 7 ms; the gateway
still uses monotonic wall time. These are identical requested scripts, not
bit-identical realized command traces. The strongest sampling comparison uses
each run's own saved physical trajectory at all ten phases.

| Measurement | Stock, phases 3 / 7 | 50 ms candidate, phases 3 / 7 |
|---|---|---|
| Actual forward velocity change | Approximately +0.300000 m/s | Approximately +0.300000 m/s |
| Published forward acceleration integral | Approximately 0 m/s | +0.273728 m/s |
| Worst published transition residual, absolute | 0.300000 / 0.300000 m/s | 0.026272 / 0.026272 m/s |
| Worst residual across ten offline phases | 0.729873 / 0.730112 m/s | 0.027703 / 0.027703 m/s |
| Worst physics-rate transition residual | <0.000000001 m/s | 0.000002937 / 0.000004931 m/s |
| Missing physics / published IMU stamps | 0 / 0 in each run | 0 / 0 in each run |
| Capture gate | FAIL | FAIL |

For the four ±0.30 m/s transitions, the published candidate signed residuals
are approximately **−0.026272, +0.026272, +0.026272, −0.026272 m/s** in order.
The tolerance is 0.015 m/s. Five of ten phases fail; the other five pass. At
±0.20 m/s, the candidate published residual magnitude is approximately
0.017514–0.017519 m/s, above the 0.01 m/s tolerance. The large stock worst-phase
overestimate is pulse aliasing, not an actual 0.73 m/s speed change.

Every final comparison window contains **18,001 physics rows and 1,800 published
IMU samples**, with exact 1 / 10 ms spacing, no duplicate or regressing stamps,
and all expected boundary-aligned samples present. Acquisition is drained for
at least 100 ms after the full window; this tail is retained. Native/ROS IMU
values match exactly at common stamps. The maximum physics/published
world-acceleration difference is below 1e-8 m/s² in the two final candidates.
Native orientation rotates the physics component into world axes; published
specific force is independently rotated and world gravity `(0,0,-9.8)` is added.
All orientation/truth use is offline. Native velocity is derived from fresh pose
slopes, not cached `base_link` velocity/acceleration components.

Both candidate traces contain **18,001 response callbacks at exact 1 ms spacing**.
There are 125 significant target changes, all 1 ms after control-cycle boundaries,
but **10,590 / 10,599 applied-velocity changes** across physics steps. The response
law matches its trace to recorded precision; fresh wheel feedback differs from
the applied velocity by at most 4.42e-9 rad/s. Thus the physical response really
spans multiple physics steps. Physics clears consumed command components before
PostUpdate, so their post-step zeros are not evidence that the command was zero;
[Gazebo physics source](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/physics/Physics.cc#L3860-L3865)
confirms that behavior. Contiguous physical X-acceleration above 1e-4 m/s² lasts
530–1,373 ms in the candidates, versus 1–41 ms in these stock captures. This
duration statistic covers the whole experiment, including timeout events.

The full-window candidate net impulse residual is below 1e-8 m/s. That does
**not** rescue the failed transitions: positive and negative acquisition biases
cancel when the rover starts and finishes stationary. Complete signed
transition results and all phases remain in each `summary.json`.

## Response and resource cost

Settling below uses native speed within 0.005 m/s of target continuously for
0.2 s. Stop displacement is signed travel from the named request/silence event
to that settling point, including relevant command ramp or timeout delay.
It is not a hardware stopping bound.

| Metric, phase 3 / phase 7 | Stock | 50 ms candidate |
|---|---|---|
| Forward start settling, s | 0.999 / 0.985 | 1.065 / 1.051 |
| Forward stop settling, s | 0.999 / 0.985 | 1.065 / 1.051 |
| Forward stop travel, m | 0.15688 / 0.15271 | 0.16819 / 0.16401 |
| Source-silence stop settling, s | 0.887 / 0.873 | 0.928 / 0.953 |
| Source-silence stop travel, m | 0.10934 / 0.10655 | 0.11680 / 0.12200 |
| Gateway-exit stop settling, s | 0.525 / 0.511 | 0.661 / 0.687 |
| Gateway-exit stop travel, m | 0.10121 / 0.09841 | 0.10505 / 0.11025 |
| Active wall duration, s | 18.017 / 18.010 | 18.023 / 18.038 |
| Real-time factor | 0.9991 / 0.9994 | 0.9987 / 0.9979 |
| Mean process CPU, % of one core | 71.26 / 70.47 | 71.64 / 72.69 |
| Peak summed process RSS, MiB | 720.32 / 719.84 | 720.96 / 720.25 |

All held speeds meet the
0.01 m/s steady-speed criterion. Source timeout remains 0.25 s and downstream
timeout 0.5 s. Unchanged settings do not imply unchanged stopping. Resources
include simulator, gateway and descendants, exclude the Python recorder, and
may double-count shared RSS. These short ARM VM captures are not hardware or
statistically controlled performance acceptance. LiDAR is active; Point-LIO
and the perception pipeline are absent from this isolated gate.

## Retained failures, verification and restart

Ignored local evidence is under `Rover/artifacts/motor-response/`:

- `stock-0`: original stock baseline. It missed the final IMU boundary callback
  because `/clock` arrived first; keep this incomplete-boundary failure.
- `candidate-50ms-0`: failed hardware-interface timestamp prototype. Read/write
  timestamps lagged/repeated, and skipping repeated write stamps caused jumps.
  Worst published residual 0.172993 m/s. Initial build logs and generated model
  survive; its superseded source/binary were not frozen before replacement.
- `physics-50ms-3`: Gazebo could not find the plugin library; this ran stock
  behavior and is **not candidate evidence**. Its source/binary snapshots survive.
  The launch now resolves an absolute installed library path, and the recorder
  requires a loaded response trace before any motion experiment.
- `stock-3`, `physics-50ms-3-loaded`, `stock-7`, `physics-50ms-7`: complete final
  matched-script comparisons. `instrumented-stock-7` verifies zero-lag operation:
  applied targets equal stock targets, the full cadence is 1 ms, and stock's
  missed-acceleration failure is preserved.

Recordings retain physics acceleration/pose/orientation/wheel feedback, native
and ROS IMU, acquisition and receipt times, requests/downstream commands,
wheel odometry, joint states, LiDAR stamp counts, resource samples, generated
models/worlds and all process logs. Final candidate and phase-7/control captures
include immutable input source/binary snapshots, hashes, versions and source
diffs; `stock-3` predates that addition. Each summary records the final scorer
hash because scoring fixes followed recording. No complete run is cropped into
a passing transition or renamed a pass. All capture processes exited zero,
with no forced cleanup. There were also retained build failures while checking
Gazebo dependency exports and the stock class's incomplete private-type header.

Fresh `colcon build` and `colcon test` covered `rover_control`,
`rover_localization`, `rover_perception` and `rover_sim_response`:
**179 reported tests, zero errors/failures/skips**, including four new
integration-math checks and their ament wrapper. This is package regression,
not runtime candidate acceptance. Point-LIO still defines no registered tests.
Default and candidate expanded models both passed `gz sdf -p` and `gz sdf -k`
(the existing `gz_frame_id` extension warnings remain). Removing only the added
candidate plugin yields an otherwise byte-equivalent parsed default model:
100 Hz IMU, 180x11 LiDAR, stock hardware and passive rear rollers are preserved.
`model-audit.json`, regression logs and copied test XML retain those checks.
`git diff --check` passed. Pause/reset, turning, uneven ground, localization
accuracy, perception integration and hardware motor fidelity are unvalidated.

No commits, pushes, dependency installation, default adoption or full-route
testing. Existing perception work remains intact. The next decision is whether
to characterize a slower uncalibrated actuator response, or separately design
high-rate acquisition with anti-alias filtering. Neither is accepted or started
by this checkpoint. Real motor measurements are still needed for calibration.
