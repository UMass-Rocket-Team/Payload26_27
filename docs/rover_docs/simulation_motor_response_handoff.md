# Fresh-agent handoff — simulated motor response and 100 Hz IMU

Checkpoint: **December 21, 2026**. The authorized capture, lag, smoke and full
route checks are completed. Read the
[final validation record](simulation_motor_response_closeout.md) first; the
[initial report](simulation_motor_response_report.md) retains earlier failures.

## Current checkpoint — CLOSED_WITH_ACCEPTED_LIMITATIONS

After the first checkpoint, the user requested **"do all"** remaining work.
That authorizes the slower-response capture/lag checks, localization smoke,
complete route comparison and closeout documentation without another interim
review stop. Defaults remain stock. Read the
[closeout validation record](simulation_motor_response_closeout.md) for current
results. A two-stage motor response (two 50 ms poles) passes capture, lag and
smoke checks. Its complete repeat passes all nine native checkpoints with no
IMU/TF gaps, but peaks at 0.70016 m XY error, above the unchanged 0.50 m gate.
**The user accepted this measured result as a pass on December 21, 2026**
("that counts as a pass"). The component is closed with the 0.70016 m peak
XY disagreement retained as an accepted limitation. The original numeric scorer
continues to report FAIL against 0.50 m; its thresholds and records are unchanged.
Defaults stay stock and the response remains opt-in. The 100 ms
first-order route failed at 4.23 m. The separate 360x41 diagnostic also fails:
0.52679 m / 6.12661 degrees, 5/9 native checkpoints and 262 conservative overlaps.
All failures remain. Final four-package regression reports **185 tests, zero
errors/failures/skips**. The original stopped container state is restored after
validation. See the closeout record for full evidence and limitations.

The two stock-LiDAR two-stage trajectories have approximately 11 mm peak error
when their recorded acceleration is integrated offline using true simulated
attitude; live localization disagrees by 0.3235 / 0.7002 m. The first trajectory
has a retained metadata-query failure and is not an accepted complete pass.
Live estimator propagation/attitude/bias/gravity and LiDAR updates remain
follow-up investigations; they do not block this user-accepted component closeout. The dense trajectory
also has 0.662 m pure-inertial error with physical-overlap observations; native
physics-rate acceleration around those events remains an unresolved diagnostic.

## Previous review gate — 50 ms candidate rejected

The additive `rover_sim_response` system uses native 1 ms physics callbacks,
after the stock hardware write, and preserves the wheel velocity interface.
Two complete 18 s stock/candidate comparisons at request offsets 3 / 7 ms
showed actual +0.300000 m/s velocity change but only +0.273728 m/s integrated
from the published 100 Hz candidate acceleration. Worst transition residual
was 0.026272 m/s; worst among ten offline phases was 0.027703 m/s, above the
predeclared 0.015 m/s tolerance. Five of ten phases fail. Physics-rate integration
agreed with native motion within 0.000005 m/s. Complete final windows have no
missing physics or IMU acquisitions. Smoother acceleration alone is insufficient.

Default model, sensor rates, localization, C&C, LiDAR and perception policies
remain unchanged. The new standalone-launch argument is
`experimental_motor_response_tau_s:=0.05`; its default is `off`. New runner and
scorer live in `Rover/tests/motor_response/`. These are test-only; this candidate
is not accepted. Stopping time/distance increased; see the report. Failed timing,
library-load and boundary-capture explorations remain under ignored
`Rover/artifacts/motor-response/`, alongside final source/binary snapshots.
Fresh four-package regression reported 179 tests with zero errors/failures/skips;
default/candidate SDF validation passed. These do not override the failed capture
gate. The development container's original stopped state was restored afterward.

**STOP for review.** No localization or lawnmower test followed the failed gate.
The next choice is a separately reviewed slower uncalibrated response candidate
or a separately designed high-rate acquisition/anti-alias option. Do not adopt
the 50 ms candidate, change sampling phase to obtain a pass, or infer hardware
100 Hz adequacy. The original investigation plan and prior evidence follow.

## User direction and objective

The user asked whether simulated acceleration bursts could be sustained so
that a 100 Hz IMU captures them, and whether 1,000 Hz would be excessive for the
real rover. Investigate a more realistic simulated actuator response, keeping
100 Hz as the initial target. Preserve current defaults until a candidate has
measured evidence and has been reviewed.

Real motors and inertia usually spread velocity changes over time. Acceleration
need not be constant: it approaches zero at steady speed, and contact events can
still produce sharp spikes. Neither 100 Hz adequacy nor 1,000 Hz hardware cost
has been established. Do not present either as a hardware conclusion.

The key distinction: **commands already ramp gradually; the simulated wheel
velocity interface can still apply each requested increment almost instantly.**
Making the command sequence longer alone does not address that mechanism.

## Read first

1. This document for the next task and its boundaries.
2. [Detection/pose diagnosis](perception_detection_diagnosis.md), especially the
   1,000 Hz diagnostic and matched-input inertial comparison.
3. [Localization validation](localization_validation.md), section
   **“2026-12-03 — D2 gradual ramps, confirmed IMU sampling aliasing.”**
4. [Perception restart checkpoint](perception_fresh_agent_handoff.md),
   [original lawnmower report](perception_lawnmower_report.md) and
   [experiment commands](../../Rover/tests/perception/README.md).
5. [Complete shared record](terrain_perception_handoff.md), containing the
   original user design and prior component decisions. Preserve that history.

## Evidence already established

**Gradual ramps still missed acceleration.** Earlier requests increased speed
by 0.01 m/s every 0.1 wall seconds, held speed, stopped gradually, then reversed.
A passive observer sampled the actual IMU entity's `LinearAcceleration` every
1 ms physics step. All 360 significant pulses occurred at 1, 2 or 3 ms modulo
the 10 ms control period. Phase-zero 100 Hz samples missed all of them. Published
IMU samples matched the native instantaneous component at those sampling times.
This isolated acquisition aliasing, rather than bridge corruption or absent
physical acceleration. A 1,000 Hz diagnostic captured the pulses and integrated
to the actual approximately ±0.30 m/s velocity changes.

**New matched-input evidence supports the same diagnosis.** Using a saved
1,000 Hz trajectory and native orientation offline, pure inertial integration
had approximately 0.252 mm peak XY error. Instantaneous 100 Hz subsampling at
ten phases produced 2.396–15.732 m peak errors. Averaging ten body-axis samples
before emitting 100 Hz gave approximately 2.673 mm. This was **not Point-LIO
replay**, and no runtime averaging implementation exists. Frame, timestamp,
attitude, covariance, gap handling and filter delay remain unvalidated.

**Live localization improved with 1,000 Hz, but remains diagnostic.** One
112.596-second scripted lawnmower run with stock 180×11 LiDAR reached all nine
native route checkpoints and peaked at 0.243 m canonical/native XY disagreement.
It also had a TF rejection and DEGRADED intervals. Bag receipt at 1 ms spacing
does not prove every sample was integrated by the estimator.

**Perception has a separate sampling limitation.** A test-only 360×41 LiDAR
profile at 100 Hz IMU confirmed all ten targets at least once and reached all
nine native checkpoints, but canonical/native disagreement still reached
1.139 m. Small-object misses remained. Stock LiDAR remains 180×11. Do not treat
motor response as a fix for missing LiDAR beam intersections.

Keep the original failed route: 112.135 simulation seconds, 9.345 m native
travel, 8/10 targets ever confirmed and 18.308 m peak pose disagreement. No run
demonstrated autonomous obstacle avoidance or hardware stopping safety.

## Current files and contracts

| File | Role / verified setting |
|---|---|
| `Rover/models/test_diff_drive_xacro.urdf` | `gz_ros2_control/GazeboSimSystem`; front wheel velocity commands, passive rear roller feedback |
| `Rover/config/rover_control/cnc.yaml` | Gateway 20 Hz; linear speed ±0.30 m/s, acceleration ±0.30 m/s²; angular speed/acceleration ±0.75 rad/s and rad/s² |
| `Rover/src/rover_control/cpp/motion.hpp` | Acceleration-limited commanded output using monotonic elapsed time, catch-up capped at two nominal gateway periods |
| `Rover/config/drivetrain/tracked_rover_controllers.yaml` | Controller manager 100 Hz; DiffDriveController; wheel radius 0.0275 m, separation 0.109 m; downstream timeout 0.5 s |
| `Rover/launch/simulation/view_rover_launch.py` | Model expansion and run-owned temporary sensor world; inspect for an opt-in experiment hook |
| `Rover/launch/robot_model.py` | Shared model expansion |
| `Rover/launch/localization/calibration.py` | Model-derived extrinsics |
| `Rover/launch/localization/point_lio.launch.py` | IMU integration interval derived from configured IMU rate |

Preserve these contracts:

- `/rover/cmd_vel` → C++ gateway → `/diff_drive_controller/cmd_vel`
  (`TwistStamped`). The gateway is the sole downstream command publisher.
- `rover_body_odometry` owns canonical `/odom` and `odom -> base_link` in the
  localization launch. Wheel odometry stays independent.
- Ground truth and native traces are offline test evidence only. Never feed
  them to the command source, estimator or runtime TF.
- Initial comparison uses 1 ms physics, 100 Hz IMU and 0.01 s integration,
  stock LiDAR and stock localization parameters, including the 0.5 m voxel.
- Preserve passive rear rollers; do not restore mimic joints. Keep extrinsics
  model-derived. Do not change C&C rates, limits or timeout behavior to hide
  the sampling issue.
- Perception remains 5/15 mm ground/traversable thresholds and two distinct
  candidate points within 40 mm. Costmap clearing and footprint clearing stay
  disabled after the documented false-clear experiment.

## Original investigation plan, one gate at a time

### 1. Inspect installed actuator behavior

Check current git status, installed `gz_ros2_control` version/source and the
actual control/physics callback cadence before editing. Trace where velocity
targets reach the simulated joint. Establish whether a proposed response model
would update each 1 ms physics step or only each 10 ms controller write.

Official Jazzy documentation describes direct velocity application and custom
`GazeboSimSystemInterface` plugins for actuator dynamics, including a low-pass
example, `gz_ros2_control_demos/GazeboCustomSimSystem`:

- [Command-interface behavior](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html#notes-on-the-command-interface)
- [Custom simulation plugins](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html#advanced-custom-gz-ros2-control-simulation-plugins)

Verify the example against the installed version. A filter applied only at
controller writes might leave sharp physical increments. The documentation
example is a starting point, not proof of a fix.

### 2. Build one opt-in response experiment

Once asked to continue, implement the smallest reversible test that preserves
the external wheel velocity command contract. Investigate caching targets at
the controller rate while the simulated actuator approaches them at physics
rate. Prove the actual physical response spans multiple physics steps.

Use an opt-in model/plugin or launch-owned generated model; leave the default
model unchanged. Clearly label provisional response constants or torque
limits as uncalibrated until motor/drive measurements exist. Avoid installed
vendor patches. If an effort-controlled motor model or another backend is
necessary, explain the architecture choice and obtain user direction before
changing the controller contract.

Do not stretch or fabricate IMU messages. Filtering already-zero 100 Hz
measurements cannot recover acceleration lost before publication.

### 3. Prove the acceleration capture before a full route

Compare stock and candidate with identical requests and settings. Exercise
forward start, hold, stop, reverse start, hold and stop. Record the complete
simulation-time interval, including settling and command/timeout transitions.
Use repeats or phase checks so a favorable sampling alignment cannot masquerade
as an adequate response model.

Capture actual IMU component acceleration at physics rate with a passive
test-only observer, native pose/orientation, wheel feedback, commands and
published 100 Hz IMU. Earlier separately requested `base_link` ECM velocity and
acceleration components could be stale; do not use their long integrals as truth.

Measure:

- Pulse duration, phase and acceleration area at physics rate versus sampled
  100 Hz data, with orientation/gravity handled explicitly.
- Integrated sampled acceleration versus actual velocity change across each
  transition; include signed residuals and complete interval coverage.
- IMU acquisition spacing, gaps, timestamps and observer completeness.
- Response lag, achieved speed, settling and stopping distance, including a
  command timeout. Unchanged timeout parameters do not imply unchanged braking.
- Wall/simulation duration, real-time factor and resource cost.

Set and explain numerical comparison tolerances before calling the candidate
a pass. A smoother plot, fresh messages or HEALTHY diagnostics alone cannot
establish capture accuracy. Do not change physics step or sampling phase just
to evade the missed pulses. Report this bounded experiment and stop for review.

### 4. Validate integration after that checkpoint

After review, run a localization smoke test and then the complete scripted
lawnmower route. First hold LiDAR/configuration constant between stock and
candidate. Evaluate the 360×41 perception profile separately afterward; do not
combine new motor dynamics, denser scans and higher IMU rate in one causal test.

Compare native/canonical pose throughout the run, native route checkpoints,
near-field obstacle coverage, health, TF/input gaps, CPU, RSS and real-time
factor. Keep complete failed runs. Scripted route completion is not obstacle
avoidance, and healthy input diagnostics do not establish localization accuracy.

If realistic motor response is insufficient, an explicit next option is
high-rate internal acquisition with anti-alias filtering and 100 Hz output.
That needs its own signal/timestamp contract and validation; it is not already
implemented. [IMU filtering/decimation background](https://www.analog.com/en/resources/analog-dialogue/articles/optimizing-mems-imu-data.html).
Hardware rate selection ultimately needs actual sensor bandwidth/filtering,
compute and latency measurements.

## Environment and restart commands

At the original handoff: branch `feat/perception`, HEAD `b063020`; existing dirty changes
include perception test tools and diagnosis reports. Inspect and preserve them.
Container `7568f46f9e2f` (`thirsty_easley`) was **exited** for the original
documentation task. The continuation started it for testing and restored its
stopped state. Recheck its state. Host is an ARM64 development VM with four
vCPUs and approximately 5.9 GiB RAM, not the rover's compute acceptance platform.

For ROS execution, start the existing container or reopen the Dev Container.
Inside it:

```bash
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
```

No Docker rebuild was required by the diagnosis changes. A new custom compiled
plugin will need an appropriate package build; establish its dependencies first
rather than assuming an image change is necessary.

Existing runner example, from sourced `Rover/`:

```bash
python3 tests/perception/run_validation.py \
  --stage mixed --scenario smoke --bag \
  --output artifacts/perception/motor-response/NEW-STOCK
```

Use a unique output name. **The perception runner still has no motor-response
CLI flag.** The standalone simulation launch and dedicated motor-response runner
now have opt-in controls; see their README. This smoke sequence alone does not
cover the full forward/reverse integration gate above.
Inspect its current command timing before reusing it.

Existing dense-profile route reproduction, after the appropriate gate:

```bash
python3 tests/perception/run_validation.py \
  --stage lawnmower --scenario lawnmower \
  --lawnmower-heading-script --no-debug-clouds \
  --lidar-config tests/perception/fixtures/lidar_sampling_360x41.yaml \
  --output artifacts/perception/motor-response/NEW-DENSE-CONTROL
python3 tests/perception/score_lawnmower.py \
  artifacts/perception/motor-response/NEW-DENSE-CONTROL
```

The heading script uses canonical odometry, not truth, and has no obstacle
avoidance. Scoring supports debug-off runs but cannot attribute preprocessing
versus classification without those category streams.

For affected package regression after implementation:

```bash
colcon build --base-paths src \
  --packages-select rover_control rover_localization rover_perception \
  --executor sequential
source install/local_setup.bash
colcon test --base-paths src \
  --packages-select rover_control rover_localization rover_perception \
  --executor sequential --return-code-on-test-failure
colcon test-result --verbose
```

Include any new plugin package explicitly. There is no `rover_description`
colcon package. Point-LIO has no registered tests. The previous three-package
regression reported 174 tests without failures/errors/skips; that is package
regression evidence, not runtime or hardware acceptance.

## Evidence locations and preservation

Artifacts below are ignored local files and will not accompany a clean clone:

- `Rover/artifacts/localization/d2-acceleration/`: earlier ramp helpers,
  `observer/observer.cpp` and usable `ramp-physics-bound/` trace.
- `Rover/artifacts/perception/lawnmower/run-4/`: original complete failed route.
- `Rover/artifacts/perception/diagnosis/lawnmower-360x41/`: dense scan, 100 Hz IMU.
- `Rover/artifacts/perception/diagnosis/lawnmower-1000hz/`: stock scan, 1,000 Hz IMU.
- `Rover/artifacts/perception/diagnosis/imu-sampling-comparison.json` and
  `compare_imu_sampling.py`: matched-input inertial diagnostic.
- `Rover/artifacts/perception/diagnosis/source-manifest.json` and
  `environment-final.json`: archived source/evidence hashes and environment.

The older `capture_ramp.py` helper must be inspected before reuse and runs from
the **repository root**, unlike the perception runner. Its retained observer
and build dependencies may need rebuilding. Preserve failed exploratory traces.
The headless Gazebo shim is
`Rover/tests/localization/fixtures/headless-bin/gz`; it must preserve the current
controlled-world lifecycle rather than replace the perception scene.

The diagnosis evidence occupied approximately 4.5 GiB, with about 8.8 GiB free
at the last check. Recheck disk before more bags; do not delete retained evidence
or overwrite old manifests. Save candidate inputs, source hashes/diff, versions,
commands, acquisition timestamps, full metrics and failure explanations under
a new run directory. The failed 50 mm localization voxel candidate reached
extreme divergence; do not reintroduce it as a fix.

## Ready-to-copy fresh-chat request

> Read `docs/rover_docs/simulation_motor_response_handoff.md` and
> `simulation_motor_response_closeout.md`. Two 50 ms motor-response poles pass
> input capture and stopping gates at 100 Hz. The user accepted the complete
> stock-LiDAR repeat with 0.70016 m peak XY disagreement and closed this component
> with accepted limitations on December 21, 2026. The original 0.50 m scorer
> still reports FAIL; preserve it and all failed recordings. Defaults remain
> stock, and the separate dense profile remains rejected. No further work is
> required for this closeout. Default adoption, localization diagnosis and
> hardware calibration require their own scope; do not reopen them automatically.
