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
