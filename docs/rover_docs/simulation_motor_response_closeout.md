# Simulated motor response — final validation record

December 21, 2026. **CLOSED_WITH_ACCEPTED_LIMITATIONS — user accepted the measured
stock-LiDAR result as a pass.** The two-stage actuator
response passes acceleration capture, bounded stopping and smoke checks. Its
complete stock-LiDAR repeat passes all nine native checkpoints but reaches
**0.70016 m** pose disagreement, exceeding the predeclared **0.50 m** limit.
The user explicitly accepted this outcome ("that counts as a pass") after
reviewing the results. The 0.70016 m peak disagreement is an accepted limitation
for this simulation component. The original numerical assessment remains FAIL;
no threshold or scored recording is rewritten. No default is adopted. The
response remains opt-in and uncalibrated. The separate dense-profile failure
is outside this acceptance, as are hardware and autonomous-navigation readiness.

The user's "do all" authorized the remaining capture, lag, localization, full
route and documentation work after the [first checkpoint](simulation_motor_response_report.md).
Those checks are completed, with the failures below retained. Passing input
tests does not establish stable localization or hardware readiness.

## Implementation and unchanged contracts

The opt-in Gazebo response supports one pole or two equal poles. The final
candidate uses **two 50 ms poles**, giving 100 ms total mean lag. Its exact
held-target solution runs after the stock hardware write in PreUpdate, using
native physics time at 1 ms. The five analytic C++ tests cover step response,
time-step subdivision, monotonicity/reversal and zero-time/pass-through behavior.

Use `experimental_motor_response_tau_s:=0.05 experimental_motor_response_order:=2`
in the simulation/localization launch, or
`--motor-response-tau 0.05 --motor-response-order 2` in the perception test runner.
The historical plugin name `FirstOrderVelocity` remains compatible; `order=2`
selects the two-stage behavior. Defaults remain **off / order 1**.

Front-wheel velocity interfaces, passive rear rollers, gateway ownership,
canonical odometry/TF ownership, C&C rates/limits/watchdogs, IMU rate and
localization defaults remain intact. There is no effort backend, vendor patch,
runtime sensor filtering or restamping. The response is a kinematic experiment,
not calibrated torque/current/electrical motor dynamics. Model-derived geometry
and extrinsics remain unchanged.

The recorder now has depth-1000 best-effort IMU/odom/TF subscriptions to survive
brief observer IO stalls. Publisher and estimator QoS are unchanged. Effective
estimator parameters are queried asynchronously, with five-second retries;
metrics are retained before metadata assertions. These recording fixes do not
fill, interpolate or restamp missing messages.

## Capture and stopping gates — PASS

Criteria were declared in the [test README](../../Rover/tests/motor_response/README.md)
and frozen under `closeout/declared-inputs` before their results were read.
Every transition must meet `max(0.01 m/s, 5% of delta velocity)` at published
100 Hz and all ten offline instantaneous phases. The stricter physics integral
limit is 0.005 m/s. No acceptance threshold was relaxed after observing a run.

Two complete 18 s experiments cover forward/reverse start, hold, stop, source
silence, recovery, gateway exit and downstream timeout, at request offsets 3/7 ms.

| Two-stage measurement | Offset 3 ms | Offset 7 ms |
|---|---:|---:|
| Actual forward velocity change, m/s | 0.300000 | 0.300000 |
| Published acceleration integral, m/s | 0.299266 | 0.299266 |
| Worst published/all-phase residual, m/s | 0.00073432 | 0.00073431 |
| Worst physics integral residual, m/s | 0.000004408 | 0.000002340 |
| Physics / IMU rows | 18,001 / 1,800 | 18,001 / 1,800 |
| Missing acquisitions | 0 | 0 |

The remaining worst impulse error is approximately **0.25%** of the full speed
transition. The response trace agrees with its analytic law, and fresh wheel
feedback confirms the physical response spans successive physics steps.

Settling means speed within 0.005 m/s of target continuously for 0.2 s. Stop
travel includes command ramp or watchdog delay, measured from the named event.

| Two-stage response, both phases | Measured range | Predeclared bound |
|---|---|---|
| Forward start settling | 1.138–1.152 s | <=1.5 s |
| Normal stop from 0.30 m/s | 1.138–1.152 s / 0.18194–0.18614 m | <=1.5 s / 0.20 m |
| Source silence at 0.20 m/s | 1.006–1.023 s / 0.12788–0.13073 m | <=1.5 s / 0.16 m |
| Gateway exit at 0.20 m/s | 0.752–0.776 s / 0.11422–0.11902 m | <=1.0 s / 0.14 m |

All bounds and held-speed checks pass. These are provisional simulation limits,
not hardware stopping-safety limits. Normal stopping travel increases relative
to stock. The one-pole 100 ms candidate also passed capture/lag, but its larger
0.01368 m/s worst-phase bias and failed full route motivated the two-stage test.

## Integration and repeatability — original numerical gate FAIL

Smoke passes at **0.05849 m / 0.89874 degrees**, with complete 100 Hz IMU/TF
coverage. Full-route limits are <=0.50 m XY / 5 degrees throughout the script,
all nine existing native checkpoints (0.25 m / 0.25 rad), and zero conservative
footprint-overlap samples. The stock sensor is 180x11; IMU stays 100 Hz and
integration stays 0.01 s, with 0.5 m scan/map voxels.

| Complete route | Peak XY / yaw disagreement | Native checkpoints | Conservative overlaps | Outcome |
|---|---|---:|---:|---|
| Stock, buffered recorder | 18.27381 m / 14.77591° | 4/9 | 1,156 | FAIL |
| One-pole 100 ms | 4.23044 m / 13.22951° | 8/9 | 0 | FAIL; also two recorder IMU gaps |
| Two-stage first recording | 0.32351 m / 2.07332° | 9/9 | 0 | FAIL_METADATA; diagnostic motion only |
| Two-stage valid repeat | 0.70016 m / 1.94514° | 9/9 | 0 | FAIL XY accuracy |
| Two-stage + separate 360x41 profile | 0.52679 m / 6.12661° | 5/9 | 262 | FAIL; separate diagnostic |

The valid two-stage repeat covers **112.506 sim seconds**, with
**11,251/11,251 expected IMUs**, matching canonical TF stamps, maximum odometry
spacing 91.000001 ms, correct model selection and captured effective estimator
parameters. Every scored gate except XY accuracy passes. Its perception health
reports were HEALTHY only. This fails the original numerical localization gate;
the user subsequently accepted the measured outcome for component closeout.

The earlier stock retry also remains: 0.38621 m / 2.00524° and 9/9 checkpoints,
but 68 missing recorder IMUs, four unpaired TF stamps and a 364 ms odometry gap.
The subsequent complete stock record reproduces severe divergence. Results vary;
no favorable run is selected to claim stable accuracy. The predeclared
repeatability condition remains unsatisfied, so no further runs were sought
merely to obtain a passing result. The later user acceptance closes this
component with that limitation retained; it does not establish repeatable
localization accuracy within the original bound.

The dense run was recorded after the failed stock-LiDAR repeat as an isolated
constraint/workload diagnostic (`dense-diagnostic-plan.json`), revising the
earlier conditional plan explicitly. Only the established 360x41 sampling and
model-derived parser line count change; motor response, IMU and localization
voxel/covariance settings stay fixed. Its result does not replace stock acceptance.

## Offline inertial check and remaining diagnosis

Using unmodified acquisition stamps and Gazebo-published sensor attitude offline,
rotate specific force, add world gravity and integrate twice from the verified
stationary start. Peak XY errors are:

- Complete stock: **24.5603 m**.
- Two-stage first trajectory: **0.01120 m**; valid stock-LiDAR repeat: **0.01090 m**.
- Separate dense trajectory: **0.66221 m**, with 262 conservative overlaps.

For the two stock-LiDAR two-stage trajectories, gyro integration agrees with
native yaw within approximately 0.000170 rad. The small offline position errors
support investigating Point-LIO propagation, attitude/bias/gravity and LiDAR
corrections against these recordings. They use true simulated attitude, not the
estimator's attitude, and are **not estimator replay or proof that every IMU was
integrated**. Nothing derived from truth enters runtime control, estimation or TF.

The dense run's larger inertial mismatch remains unresolved. Contact-related
acceleration may be relevant, but conservative overlaps are not contact-force
proof, and the full-route high-rate passive acceleration observer was absent.
Command smoothing does not establish capture of all physical disturbances.

## Perception and resource characterization

The valid stock-LiDAR two-stage run ever confirmed 9/10 targets; the dense run
ever confirmed 10/10, but failed its native route. Selected visible near-field
confirmation counts retain all misses:

| Target | Stock sampling | Separate dense diagnostic |
|---|---:|---:|
| 80 mm cube | 254/616 | 662/665 |
| 40 mm-high block | 143/411 | 493/508 |
| 80 mm sphere | 131/311 | 293/293 |
| 20 mm pebble | 1/197 | 24/195 |
| Formerly hidden 150 mm box | 0/63 | 34/74 |

These are repeated observations along different realized trajectories, not
independent detection trials or a universal range result. Motor response does
not repair missing beam intersections. Classifier thresholds/support rules and
disabled costmap/footprint clearing remain unchanged.

| Workload | RTF | Mean CPU, % of one core | Peak summed process RSS |
|---|---:|---:|---:|
| Stock buffered route | 0.9964 | 133.16 | 1,178.84 MiB |
| Two-stage valid stock-LiDAR route | 0.9952 | 127.64 | 1,180.78 MiB |
| Separate dense diagnostic | 0.9900 | 133.48 | 1,195.81 MiB |

All broad development-host resource bounds pass. CPU excludes the Python
observer; summed RSS may double-count shared pages. These are short ARM VM
characterizations, not rover-compute acceptance or a controlled causal benchmark.
Dense health includes UNAVAILABLE/DEGRADED reports. Healthy stock/candidate
reports alongside pose failure again show that freshness is not accuracy.

## Verification, evidence and accepted closeout

Fresh four-package build/regression covered `rover_control`,
`rover_localization`, `rover_perception` and `rover_sim_response`:
**185 reported tests, zero errors/failures/skips**. This includes the five new
analytic response checks and four acquisition-math checks plus test wrappers.
Point-LIO defines no registered tests. Package regression is separate from the
failed runtime accuracy gate. `git diff --check` passes.

Default and two-stage expanded models pass `gz sdf -p` / `gz sdf -k`, with the
existing `gz_frame_id` extension warnings. Removing the opt-in response plugin
and normalizing each launch's temporary controller-file path yields identical
parsed geometry/sensors/hardware. Passive rollers and canonical ownership are
preserved (`final-model-audit.json`).

Ignored evidence is under `Rover/artifacts/motor-response/`, including
`physics-two-stage-{3,7}` and `closeout/`. Complete data, failures, partial
recordings, source/binary snapshots, source diffs, versions, scorer hashes,
commands, native/ROS poses, IMU values/receipt times, TF, raw clouds, diagnostics,
response traces, resource rows and plots remain available locally. A clean clone
does not contain those artifacts.

Retained tooling failures include diagnostic-byte serialization, an interrupted
stock route with unknown termination cause, and the first two-stage parameter
query failure. Its motion/streams survive, but summary metadata was incomplete;
`metadata-failure-summary.json` keeps it separate from accepted records. The
provisional work record is archived as `closeout/closeout-before-final.md`.
Earlier 50 ms failures remain in the first-checkpoint report and original data.

**Closeout:** no further work is required for this accepted simulation component.
The user acceptance is recorded separately under
`closeout/accepted-closeout/user-acceptance.json`; the earlier
`closeout/final-review/decision.json` remains the pre-acceptance assessment.

**Follow-up work:** investigate the live localization discrepancy using the
complete stock-LiDAR two-stage recordings. A separate physical-event sampling
investigation could resolve the dense run's inertial mismatch. These are not
remaining requirements for this closeout. Default adoption and real-motor
calibration remain unapproved. Pause/reset and uneven-ground behavior are not
validated by these runs. No autonomous avoidance or hardware safety is claimed.
