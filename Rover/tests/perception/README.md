# Controlled perception validation (F)

Run inside the existing Jazzy/Harmonic container, from `Rover/`:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
```

The dedicated world uses the original model, sensors, Point-LIO, canonical body
odometry and C&C. The default viewing/localization world remains `rover_flat.sdf`.
All world overrides retain the `rover_flat` world name for the existing bridge
and spawn contracts. No native pose is supplied to runtime perception or TF.

## Interactive inspection

```bash
ros2 launch launch/perception/validation_sim.launch.py rviz:=true \
  publish_filtered:=true publish_categories:=true publish_stats:=true \
  publish_ground_reference:=true
```

This starts existing keyboard C&C. Use `input_mode:=scripted` and `script_path`
for existing wall-time scripts. The preset's displays can each be enabled in
RViz. Debug publications and the nominal model-plane marker default off and can
be enabled independently of RViz. The translucent 4 m plane follows `base_link`;
it is **not a fitted surface or pitch/roll compensation**. HEALTHY diagnostics
describe freshness/validity, not detection accuracy. Clearing remains disabled.

The checked-in world has boxes, two spherical profiles, an occluding group and
separate localization landmarks. Its JSON companion lists exact collision
dimensions/poses. Other deterministic placement sets can be generated:

```bash
python3 tests/perception/validation_world.py /tmp/f-scene.sdf \
  --stage borderline --phase-deg 1
ros2 launch launch/perception/validation_sim.launch.py world:=/tmp/f-scene.sdf
```

## Serial experiments

Always use **new** output folders. Run probes serially, without unrelated
simulations/builds/RViz during a performance pair. The headless fixture isolates
DDS/Gazebo and intercepts only the run-owned temporary sensor-world copy.

```bash
python3 tests/perception/run_validation.py --stage baseline --phase-deg 0 \
  --scenario stationary --output artifacts/perception/f-new-large-0
python3 tests/perception/score_validation.py artifacts/perception/f-new-large-0
```

Repeat with phase 1, then stage `borderline`. `mixed` supplies the demonstration
field. Each geometry/offset is one placement; repeated scans are stability
observations. Matching uses known collision volumes expanded 5 mm, excludes the
ambiguous floor band at world Z≤5 mm, and interpolates acquisition-time native
pose. This is geometric matching, not simulator object-ID segmentation. Support
variants are **offline diagnostics**; production remains two distinct coordinates
within 4 cm and 5/15 mm height thresholds. The 8/18 cm diagnostic radii bracket
nominal two-degree beam spacing at 2/5 m and can merge unrelated surfaces.

```bash
python3 tests/perception/run_validation.py --mode baseline --stage mixed \
  --scenario smoke --output artifacts/perception/f-new-localization
python3 tests/perception/score_validation.py artifacts/perception/f-new-localization
python3 tests/perception/run_validation.py --mode integrated --stage mixed \
  --scenario smoke --output artifacts/perception/f-new-integrated
python3 tests/perception/score_validation.py artifacts/perception/f-new-integrated
python3 tests/perception/compare_validation.py \
  artifacts/perception/f-new-localization artifacts/perception/f-new-integrated \
  --output artifacts/perception/f-new-pair.json
```

Both modes use the same world, acquisition configuration and simulation-clock
script prefix. The precise script interval excludes startup. Perception mode
enables debug streams to measure stages: this is the **debug-enabled workload**,
not minimum deployment overhead. Resources sample every 0.5 wall seconds; CPU is
percent of one logical core, summed RSS can double count shared pages, and
observer CPU/RSS is reported separately. One short pair cannot isolate causality,
establish memory stability or prove Pi feasibility. Inspect actual motion and
truth-relative XY/yaw error as well as rates/latencies.

## Failure evidence and recording/replay

Full raw/category/map CDR messages, acquisition/receipt timestamps, native poses,
canonical odometry/TF, diagnostics, per-scan counters, process samples and logs
are retained. `RECORDED_FOR_OFFLINE_SCORING` means collection completed; it is
**not a detection/marking acceptance pass**. All failed recordings remain intact.

The historical latest-cloud map gate is unchanged:

```bash
python3 tests/perception/verify_preprocessing_sim.py --scenario smoke \
  --with-costmap --check-health --output artifacts/perception/f-new-moving
python3 tests/perception/analyze_marking_delivery.py artifacts/perception/f-new-moving
```

The second command is a separate subsequent-map timing diagnostic. A later
occupied match can predate that cloud, so it does not prove per-cloud deposition
and does not supersede the original gate. Failures save their checked/matched
denominators and canonical transforms.

For a replayable archive, add `--bag` to a separate experiment (adds load; keep
it off for the matched pilot). It records sensors, clock, TF/odom, description,
diagnostics, filtered/obstacle/clearing streams and maps, **no command topics**.
It also records the optional categories and nominal-plane marker.

```bash
python3 tests/perception/run_validation.py --stage mixed --scenario stationary \
  --bag --output artifacts/perception/f-new-archive
ros2 bag info artifacts/perception/f-new-archive/bag
python3 tests/perception/verify_validation_archive.py artifacts/perception/f-new-archive
```

Stop the live simulation before archive playback. In an isolated domain, play
the recorded clock itself (no extra generated clock), and view with RViz using
simulation time. Do not start localization or another odometry/TF owner during
this inspection replay:

```bash
ROS_DOMAIN_ID=228 ros2 bag play artifacts/perception/f-new-archive/bag
ROS_DOMAIN_ID=228 rviz2 -d config/perception/validation.rviz \
  --ros-args -p use_sim_time:=true
```

This is archive inspection, not an estimator/perception replay-accuracy claim.
The verifier uses domain 228, checks replayed raw schema/frame/stamp/payload
against the archive, and observes TF/odom/clock/map/plane without running control.
Native truth is kept only in offline artifacts. Existing controlled fault,
clock reset, invalid observation, retention/eviction and unsafe pass-over tests
remain in `test_health_ros.py` and `test_costmap_ros.py`. The latter explicitly
preserves the unresolved clearing limitation; do not enable clearing to make
physical removal look successful.

## Full lawnmower movement follow-up

The test-only scene has ten targets beside three alternating 2.4 m passes,
spaced 0.8 m apart, including an occluded pair. It does not put an obstacle
directly in the commanded route or implement obstacle avoidance. Perception,
gateway limits, localization, scan pattern and disabled clearing stay unchanged.

```bash
python3 tests/perception/run_validation.py --stage lawnmower --scenario lawnmower \
  --lawnmower-heading-script --bag --output artifacts/perception/lawnmower/new-run
python3 tests/perception/score_lawnmower.py artifacts/perception/lawnmower/new-run
```

Use a new output folder. The runner isolates DDS/Gazebo and uses the existing
source/gateway with a test-only launch prefix. The heading-script fixture times
straight legs with the simulation clock and uses canonical `/odom` only to hold
headings and finish turns. It reads neither native truth nor perception and is
not installed as a production controller. `--lawnmower-feedback` instead follows
lane lines using canonical XY position; its preserved experiment exposed a
large localization/path error and must not be called a route pass.
`route-execution.json` retains exact phase boundaries and feedback checkpoints.
Native truth is used **offline** to check that the rover actually traced the
route: nine settled checkpoints, 0.25 m XY and 0.25 rad yaw tolerances. Collection
completion alone does not mean the physical route passed these checks.

`lawnmower-summary.json` reports actual path length, conservative padded-footprint
clearance, first detection, visible near-field confirmation counts, pipeline
rejections, and subsequent map representation. `lawnmower-events.json` keeps
every observed raw-stamp/target outcome. `lawnmower-results.png` shows the full
trajectory and detection timeline. Near field means <=1 m from the model-derived
padded footprint; this is not the earlier front-only approach distance.

The visibility oracle samples box/sphere surfaces against known static geometry
and the sensor's nominal FOV/range, independently of whether a scan beam hit.
Occluded periods are excluded from visible-miss denominators. This sampled
geometric oracle is not renderer object-ID labeling or a beam-intersection proof.
Repeated scans/encounters are not independent placement trials. Subsequent map
matches can reflect earlier occupancy, not necessarily that cloud's deposition.

Without `--lawnmower-feedback`, the fixture issues simulation-time requests only.
The original timed attempt under-rotated and drifted; it is retained as a failed
route, not a complete-pattern pass. An earlier point-chasing feedback attempt
was stopped and retained separately. The subsequent lane-following attempt
finished its script but failed the native-route check, with substantial XY
localization disagreement. See the lawnmower report for all attempts.

Inspect an archived run after stopping live simulations:

```bash
ROS_DOMAIN_ID=228 ros2 bag play artifacts/perception/lawnmower/new-run/bag
ROS_DOMAIN_ID=228 rviz2 -d config/perception/validation.rviz \
  --ros-args -p use_sim_time:=true
```

No command topics are recorded or played. This is inspection playback of the
recorded sensor/TF/odom/diagnostic/map streams, not an algorithm rerun.
# Detection diagnosis follow-up

`diagnose_detection.py OUTPUT` splits a scored lawnmower recording's visible
near-field misses into absent raw hits, no retained point above 15 mm and
insufficient distinct support. It uses native truth offline only. Run
`score_lawnmower.py OUTPUT` first to produce the event file. Full category
streams are needed for the detailed height/support diagnosis.

The `sampling` world has isolated boxes and two 20 mm spheres at fixed bearings.
Use it for stock/custom sensor comparisons, then score every observed raw stamp:

```bash
python3 tests/perception/run_validation.py --stage sampling --scenario stationary \
  --output artifacts/perception/sampling-new
python3 tests/perception/score_sampling.py artifacts/perception/sampling-new
```

`--lidar-config FILE`, `--imu-config FILE` and `--localization-sim-params FILE`
copy test inputs into the output directory; source configuration stays intact.
The launch derives estimator scan-line count and IMU integration interval from
the supplied sensor configuration. `--no-debug-clouds` keeps statistics but
disables optional filtered/category/plane streams. Use `score_sampling.py` for
debug-off sampling runs; the general F scorer needs category streams.
`score_lawnmower.py` can score raw/confirmed detection and native trajectory with
debug off, but cannot attribute missing confirmations to individual categories.
Bag recording also includes the private enriched and native estimator odometry
topics for diagnosis; command topics remain excluded.

An unset perception build type now defaults to `RelWithDebInfo`; explicit Debug
is honored. Debug/unoptimized timings cannot be treated as an optimized runtime
benchmark. No Docker rebuild is needed for this package build change.

The measured test-only 360x41 candidate is available without changing defaults:

```bash
python3 tests/perception/run_validation.py --stage lawnmower --scenario lawnmower \
  --lawnmower-heading-script --no-debug-clouds \
  --lidar-config tests/perception/fixtures/lidar_sampling_360x41.yaml \
  --output artifacts/perception/lawnmower-360x41-new
python3 tests/perception/score_lawnmower.py artifacts/perception/lawnmower-360x41-new
```

`fixtures/imu_sampling_1000hz.yaml` is a separate diagnostic, supplied through
`--imu-config`; it is not the production IMU profile. The two candidate profiles
were tested separately. See the [diagnosis report](../../../docs/rover_docs/perception_detection_diagnosis.md)
for missed-scan counts, native-route checks and rejected candidates.
