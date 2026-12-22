# Terrain perception — fresh-agent handoff

**Motor-response closeout:** [CLOSED_WITH_ACCEPTED_LIMITATIONS](simulation_motor_response_handoff.md).
The user accepted the measured stock-LiDAR result as a pass on December 21, 2026.
The opt-in two-stage response passes 100 Hz capture/lag/smoke checks and all nine
native route checkpoints. Peak pose disagreement of 0.70016 m is an accepted
limitation; the original 0.50 m numerical gate still reports FAIL. Defaults
stay stock. The separate dense-profile route remains rejected. All failures
and 185 passing package tests remain in the
[final validation record](simulation_motor_response_closeout.md). No motor-response
closeout work remains. Localization diagnosis, perception coverage and any
default adoption are separate follow-up scopes.

Latest checkpoint: **Detection cause isolated; test-only 360x41 scan candidate
improved coverage and passed the scripted native route. Sensor defaults remain unchanged.**
Read [the diagnosis](perception_detection_diagnosis.md) first. The candidate
confirmed 10/10 targets at least once at 100 Hz IMU, with 9/9 route checkpoints
and HEALTHY-only active-window reports. Small-object misses, GPU edge errors and
1.139 m canonical-pose error remain. A separate stock-LiDAR/1,000 Hz IMU diagnostic
reduced peak pose error to 0.243 m; it is not adopted. Reject the 50 mm voxel
candidate. Original 18.3 m /8-of-10 failed recordings remain preserved. No
navigation/safety acceptance; the perception build now defaults to optimization.

## Read first

1. This file for the restart checkpoint.
2. [Detection diagnosis and tested candidates](perception_detection_diagnosis.md);
   [original lawnmower follow-up report](perception_lawnmower_report.md);
   [Component F report](perception_component_f_report.md) for current results/flags;
   [experiment commands](../../Rover/tests/perception/README.md);
   [Component E report](perception_component_e_report.md) for health history;
   [Component D report](perception_component_d_report.md) for the conservative map.
3. [Complete shared record](terrain_perception_handoff.md): contains the **entire
   original user-supplied design verbatim**, approved A–F plan, decisions,
   experiments, failed attempts and detailed reproduction instructions.
   Its latest checkpoint supersedes historical stop/status notes lower down.
4. [Approach experiment](perception_approach_experiment.md) and
   [B investigation](perception_component_b_investigation.md) for sensing limits.

## Working agreements

- Work component by component; report results and stop for review at each gate.
- Keep future reports short: main takeaways and material flags. Preserve the
  existing long A report and complete shared record.
- Within **1 m** is the user's safety priority. Far-range error around 5 m is
  less important because measurements improve on approach. This is not blanket
  acceptance of near-field accuracy or stopping safety.
- Preserve existing launchers, manual/scripted C&C and failed recordings.
  No autonomy, automatic stopping, architecture/backend changes or threshold
  relaxation without the corresponding user direction.
- If context gets low, stop and produce another concrete handoff. Do not keep
  implementing through context exhaustion. No agents/delegation were requested.

## Workspace and current state

- Host: `/home/adi-sath/Payload26_27`; ROS workspace: `Rover/`.
- HEAD verified: **`b063020`**, `Feat additional testing`.
  Earlier A–F work is committed there; the new lawnmower fixtures/reports are
  uncommitted. Check current status before editing.
  Check `git status` before editing; preserve all existing changes.
- Existing Docker container: **`7568f46f9e2f`**, `thirsty_easley`, verified
  **exited** at handoff. It mounts the checkout at `/workspaces/Payload26_27`.
- Run ROS/Gazebo in that container. Inside `Rover/`, explicitly source
  `/opt/ros/jazzy/setup.bash` and `install/local_setup.bash`. Use colcon
  `--base-paths src`. No container rebuild or dependency upgrades are needed.
- Nav2 costmap/lifecycle: **1.3.14**; rclcpp: **28.1.22**. No installed packages
  were patched. Source, config and docs remain on the host checkout.

## A–C checkpoint

- Model uses design-team body **225×85×85 mm**. Approved provisional tracks:
  55 mm rollers, 150 mm roller-center/contact span, 20 mm width, 2 mm side gaps,
  10 mm chassis clearance. Contact-area figure remains ambiguous; do not infer
  dimensions from it. Geometry/mount authority is the expanded URDF/config.
- A validates raw PointCloud2, finite/range gates [.05,10] m, full model self-mask
  and acquisition-time TF. Outputs preserve original point records and stamps.
- B uses the model-derived nominal body ground plane: normal +Z, offset
  **.0525 m**. It does not compensate for physical pitch/roll; plane validity
  does not prove the rover is level.
- C thresholds: **5 mm ground tolerance / 15 mm traversable height**. Obstacles
  require **two distinct nearby candidate coordinates within 4 cm**, including
  self once. Duplicate records cannot invent support. No accumulation/clustering.
- `/perception/obstacle_points` marks confirmed evidence. `/perception/clearing_points`
  is currently empty. Other categories and preprocessing stats are optional.
  Per-scan debug stats remain separate from E's continuous health contract.
- Simulation wheel TF now uses the tested **100 Hz** robot-state-publisher
  setting. Keep the existing Point-LIO/IMU production settings unchanged.

## Sensing findings to retain

- Stock simulated scan: **180 horizontal × 11 vertical**, ±45° vertical, 11 Hz;
  a provisional grid, not a validated physical Unitree L1 scan pattern.
- Static tests missed 80 mm-high blocks at 1 m, 40 mm at .5 m and 20 mm at .25 m
  in both tested placements. Missing beam intersections precede classification.
- Two full approaches of an **80 mm cube**, .1 m/s, **1.5→.5 m front-to-near-face
  clearance**, first confirmed at **.710/.714 m**. Both had **31 consecutive
  unconfirmed scans (~2.8 s) inside 1 m**, then zero subsequent misses.
  This is late first detection; stopping margin remains unverified.
- D's loaded approach reproduced confirmation at **.716 m**, then no misses.
- Raw floor sampling error and fixed-plane tilt remain separate limitations.
  The high-density sensor experiment was diagnostic only, not adopted.
- The normal script source uses wall time; early experiment drives stopped
  short when Gazebo slowed. The retained test-only `sim_clock_command_source.py`
  launch prefix times just the experiment sequence with simulation time.
  It uses no ground truth and preserves the original gateway/control limits.

## D implementation and open flags

- Opt-in A–D launch: `Rover/launch/perception/terrain_sim.launch.py`.
  Standalone map launch: `costmap.launch.py`; settings: `config/perception/costmap.yaml`.
- Stock Nav2 obstacle/inflation layers, rolling **12×12 m**, **2 cm** resolution,
  odom/base_link, full model-derived swept footprint (including tracks/markers),
  **1 cm padding / 20 cm inflation**, provisional scaling 10.
- `footprint_geometry.py` shares A's primitive authority, encloses wheel sweeps
  and is independently tested at 19 wheel angles. Current unpadded hull spans
  225×130.2 mm. No copied operational footprint dimensions.
- Source origin is `lidar_link`; acquisition stamps/coordinates remain original.
  Broad source AND layer Z bounds avoid secondary odom-height clipping.
  Positive **.3 s observation persistence** bounds buffered measurements:
  Nav2 zero persistence retains its last cloud indefinitely. Occupied grid
  cells themselves persist through missed/empty observations.
- **Clearing gate unresolved:** a deliberately unsafe ROS control reproduced
  a high ray clearing a short obstacle in XY while passing above it in 3D.
  Production ray clearing AND footprint clearing are disabled. Removed objects
  stay marked until window eviction; **no observed free space is claimed**.
  Do not silently enable rays or adopt voxel/custom layers. The original plan
  explicitly allows this conservative prototype with a documented limitation.
- **Measured cadence:** ~10 Hz updates; ~3.3 Hz publication despite configured
  5 Hz. Live test checked **92/92 recent marking cells**, ~1.02 m rolling travel,
  71 maps / 213 update observations. This is not a hard real-time/Pi guarantee.
- **Shutdown fix:** stock standalone and a simple host crashed during destruction.
  GDB located `rclcpp::CallbackGroup::~CallbackGroup()`. The minimal
  `src/rover_perception/cpp/local_costmap.cpp` host completes lifecycle cleanup,
  explicitly removes/releases the protected callback group before its executor,
  destroys the node, then shuts ROS down. Final managed/direct/live paths exited
  cleanly. Revalidate ownership behavior when upgrading dependencies.
- No live Gazebo physical-removal/occlusion, alternate-bearing, prolonged-run,
  hardware or safety acceptance. Rotation, drift and persistence use ROS controls.
  E adds passive freshness diagnostics and clock-reset latching below.

## Earlier D validation and evidence

- Four packages built; full workspace regression passed. After four final
  configuration rejection cases were added, the complete perception package
  was rerun. Consolidated result: **144 reported tests, zero errors/failures/skips**.
  This includes wrappers; it is not 144 independent simulated scenarios.
- Ignored evidence: `Rover/artifacts/perception/component-d/`:
  `workspace-build.log`, `workspace-tests.log`, `perception-tests-final.log`,
  `workspace-results-final.log`, `approach-live-1/`, `contracts-1/`–`contracts-4/`,
  `shutdown-debug/`, version-tagged upstream sources and `source-manifest.json`.
- Earlier evidence: `Rover/artifacts/perception/component-c/`, including
  `approach/run-2/` and `approach/sim-clock-2/` (full valid approaches), with all
  original failed/short drives retained separately. Do not crop or relabel them.
- These ignored artifacts are available locally, not guaranteed in a new clone.
  Manifests describe their verification checkpoint; documentation can advance.

## E implementation and review flags

- `/diagnostics` publishes `perception/pipeline` (required overall contract) and
  `perception/costmap`: STARTING, HEALTHY, DEGRADED, UNAVAILABLE. Default steady
  liveness warning/unavailable thresholds: **.300/.500 s**. Reports repeat at
  ~1 Hz and on state/reason transitions. Validity rejection degrades immediately.
- Monitor raw receipt, successful processing, original acquisition age/frame,
  validity/point counts, nominal plane/classification, observation delivery and
  actual completed stock-layer updates. A valid empty C output can be healthy.
  All-invalid raw data cannot. HEALTHY is not detection/pose accuracy or safety.
- `local_costmap.cpp` remains a host for the **stock** obstacle/inflation layers.
  Clock dispatch, guarded ingress, stock observation callbacks and map updates
  run serially. No custom/voxel layer or installed package patch was added.
  Its nonblocking lifecycle activation reports missing clock/TF through health;
  initial unknown publication is not an update. Protected Nav2 API use is pinned
  to the installed versions; revalidate lifecycle/ownership on dependency changes.
- Public C topics stay unchanged. The host checks schema/frame/stamp/finite
  range and acquisition TF, using a bounded 32-message admission queue, before
  forwarding original records to `/perception/costmap_input/{marking,clearing}`. Do not publish there externally.
  Positive observation persistence and clearing-disable rules remain enforced.
- `updates_total` counts completed `LayeredCostmap::updateMap` calls using a
  validated localization pose. `observations_total` counts audited ingress
  batches associated with a current stock layer, after its initial ROS-time
  grace interval; **not individual callback receipts or independent scans**.
  Main health requires progressing counters and preserves reported ages.
  Periodically republished old maps/status cannot alone refresh health.
- Stale input, paused ROS time and unavailable TF freeze layer updates and the
  rolling window, retaining occupied cells. Fresh valid input/TF recover normal
  outages. A rewind, including one between scans, **latches UNAVAILABLE until
  the full perception/localization bringup is restarted**. No auto restart or
  automatic stopping. This follows `rover_body_odometry`'s existing convention.
- The final controlled tests cover clockless startup, empty outputs, raw loss,
  bad frame/schema, all-invalid/delayed data, acquisition/localization TF loss,
  interrupted C-to-map delivery, suspended map process, repeated stale map
  publication, recovery, pause/reset, rejected marking, retention and log
  suppression. Check the latest shared record for final counts/evidence paths.
- **Final validation:** four-package workspace build/regression followed by
  final perception rebuild/regression: **160 reported tests, zero errors,
  failures or skips** (includes wrappers). `component-e/health-release-controls/`
  and `colcon-results-release/` preserve final controls/results.
- **Near-field approach:** `component-e/approach-final/` is a complete recording
  pass, 1.500→.497 m clearance, 130/130 marking cells matched, ~1.02 m rolling
  travel. First confirmation .712 m; 31 unconfirmed scans inside 1 m, then no
  later misses. Each health source has 22 HEALTHY reports plus startup/fault
  intervals. No all-healthy, detection-accuracy or stopping-safety acceptance.
- **Live flag:** final `component-e/live-smoke-corrected/` passes rolling checks
  but fails the recent-marking audit. All confirmed points were at sensor ranges
  5.337–7.628 m. Cause/checked denominator remain unresolved; never call it a
  pass or treat the separate approach as fixing it. The original
  `live-smoke-1/` and misleadingly named `live-stationary-final/` are retained
  failed earlier checkpoints. Early wait-vs-age and pending-replacement mistakes
  were fixed without changing the approved .300/.500 s or 5/15 mm thresholds.
- Deferred: mixed-motion/far-field integration resolution, clearing acceptance,
  physical clock reset/full-localization restart verification, prolonged/Pi/hardware/safety
  acceptance, and process watchdog. Consumers must require `perception/pipeline`
  and independently check its diagnostic receipt freshness.

## F implementation and review checkpoint

- User explicitly authorized F: **"now move onto F"**. New launch:
  `launch/perception/validation_sim.launch.py`; source world/geometry manifest:
  `worlds/perception_validation.{sdf,json}`; RViz: `config/perception/validation.rviz`.
  Default world unchanged. The optional model-derived plane is visualization,
  not fitting/compensation. RViz is a test dependency; runtime perception does
  not require it. World overrides must retain name `rover_flat` for bridge/spawn.
- New `tests/perception/validation_world.py`, `run_validation.py`,
  `score_validation.py`, `validation_metrics.py`, `compare_validation.py`,
  `analyze_marking_delivery.py`, `verify_validation_archive.py` and README.
  Experiment scripts are test-only. Production thresholds/support stay fixed.
- New oracle checks cover rotated boxes/spheres/floor ambiguity, acquisition-pose
  interpolation and world/oracle separation. Workspace regression: **164 reported
  tests, zero errors/failures/skips**. SDF and RViz/OpenGL/plugin startup checked.
- Two offset placements (0/1 degree) per geometry: 300 mm cubes detected at
  0.5/1 m, missed at 2/3/5/7 m despite raw/A candidate hits. 150 mm cube detected
  at 1 m, missed at 2/3/5 m. 80 mm cube detected at .5 m, no raw hits at 1/2 m.
  40 mm-high/80 mm-wide block detected at .5 m; 20 mm-high block at .5 m missed.
  Distances are center radius, not front clearance. See report for denominators.
- Offline support variants include .02/.04/.08/.18 m radii and 2/3 points.
  Larger radii recover some far candidates; **not adopted**. Need lead review
  before changing sensing/support policy. No blanket near-field acceptance.
- E failure reproduced in `e-moving-reproduction-1/`: **34/47** immediate cells
  matched. Canonical TF and exact miss rows now saved. Separate
  `delivery-reanalysis.json`: **298/298** in-window points represented by a later
  map within .35 s. Timing explanation supported for this recording, not proof
  of per-cloud admission/deposition. **Original gate remains failed**.
- Paired 15 s sim-clock mixed straight/turn pilot: **1.22 vs 1.62 cores** mean
  process CPU; summed RSS **1.02 vs 1.24 GiB**; RTF **.998 vs .993**. Debug streams
  enabled; observer ~.50/.54 core separately. Integrated callback median/p95/max
  **20.9/31.5/51.2 ms**, map updates ~8.7 Hz/publication ~4.6 Hz. Four TF rejects,
  three unpaired raw/result stamps and active-window health faults remain.
  Short pilot, not Pi/continuous health/memory-stability acceptance.
- Ignored evidence: `artifacts/perception/component-f/`; root
  `artifacts/perception/f-*.log` logs. `paired-1-{baseline,integrated}/` and
  `paired-performance.json` are the matched pilot with exact script boundaries.
  Earlier `pair-1-localization/` is exploratory and excluded (startup window).
  `baseline-shapes-phase0/` is the first far-only placement set, kept intact;
  final large studies use `large-near-far-phase{0,1}/`, small studies
  `borderline-phase{0,1}/`. Repeated scans are not independent trials.
- `archive-mixed-2/` preserves the complete 41.5 MiB SQLite archive. Isolated
  inspection replay passed: **165/165 raw clouds** retain schema/frame/stamp/data;
  TF/odom/clock/map/nominal-plane observed. `archive-mixed-1/` is an earlier archive
  without optional category/plane topics; preserved separately. No algorithm
  replay, command topic playback or accuracy acceptance.
- `source-manifest.json`, `environment.json` and `colcon-results/` preserve source,
  evidence hashes, installed binary hashes/versions and all final test XML.
- Archive fixtures are separate from the performance pilot. Failed recordings
  and all D/E evidence remain. Native truth stays offline; no command topics
  are recorded/replayed by the F archive fixture.
- F.3 remains partial: controlled faults, invalid/stale data, pause/rewind,
  retention/eviction and unsafe pass-over control rerun via regression. Mixed
  live straight/turn recorded. Live removal/reobservation, changed-mount and
  controlled-tilt integration, full reset/restart and prolonged runs remain.
  Clearing/pass-over acceptance stays unresolved; production clearing disabled.
- Next action: lead reviews the **unmet 2–5+ m objective**, near-field misses,
  causal map-audit criterion and conservative clearing limitation. Do not lower
  requirements, alter production support/rays/backend, tune unrelated systems
  or add automatic stopping without direction. F has a reviewable checkpoint,
  not full milestone acceptance. No commits/pushes made.

## Latest lawnmower follow-up — December 21, 2026

- User requested a complete lawnmower movement/detection test. New test-only
  `lawnmower_scenario.py`, `lawnmower_command_source.py`, `score_lawnmower.py`,
  `test_lawnmower_scenario.py`; generator/runner support stage/scenario `lawnmower`.
  No production C++, sensors, localization/controller config or clearing change.
- Nominal route: three alternating 2.4 m lanes at 0.8 m spacing, four 90-degree
  turns/two lane changes, ten targets beside the intended collision-free path.
  Test prefix remains uninstalled and uses the existing source/gateway. No
  truth/perception steering input or obstacle avoidance/planner.
- `run-1`: timed turns under-rotated, failed native path. `run-2`: first feedback
  fixture was stopped for endpoint chasing, clean shutdown. `run-3`: corrected
  XY feedback completed but physical path failed, canonical XY error up to
  3.488 m. All recordings remain intact.
- `run-4`: final **112.135 s** full script, **9.345 m** native travel, timed legs
  with canonical-odom heading hold (`--lawnmower-heading-script`). Only **4/9**
  native settled checkpoints met 0.25 m/0.25 rad limits; max errors **.801 m /
  27.1 deg**. **199** conservative footprint-overlap pose samples; no contact
  force recording, no collision-free/avoidance acceptance.
- Critical: fixed-initial-alignment canonical/native disagreement up to
  **18.308 m XY / .533 rad (30.55 deg)**; direct final disagreement ~17.4 m.
  Exact localization/TF cause unresolved. Do not tune localization or replace
  sensing/backend without direction. Native truth stays offline only.
- Final run **8/10** targets confirmed at least once (six first during movement,
  two at initial settle). The **20 mm pebble** and **formerly hidden 150 mm box**
  never confirmed. The latter still missed in 61 geometrically visible <=1 m
  observations; fully hidden periods are excluded. Visibility is a sampled
  static-geometry/FOV oracle, not beam availability or rover self-occlusion.
- 65,424/65,424 checked confirmed target-point observations match subsequent
  estimated-frame maps within 500 ms. Old occupancy can match. This does **not**
  validate per-cloud deposition or world accuracy: pose itself is badly wrong.
  Prior immediate-map gate remains failed. Clearing stays disabled.
- Script interval: 1,234 raw/results, 1,233 valid and one acquisition-TF reject,
  no unpaired raw/result observer stamps. Health includes faults; not always
  healthy. RTF .889 with debug+bag enabled, not a paired/Pi benchmark.
- Fresh perception build/regression: **91 reported tests, zero errors/failures/
  skips**. Consolidated workspace XML totals 170 with older other-package
  results; do not call that a new full-workspace run. Fixture+F oracle direct
  checks: 8 passed. No Docker rebuild/dependency installation needed.
- Evidence: ignored `Rover/artifacts/perception/lawnmower/run-{1,2,3,4}/`, root
  `lawnmower-*.log`. Main final files: `lawnmower-summary.json`,
  `lawnmower-events.json`, `route-execution.json`, `lawnmower-results.png`,
  native/canonical pose traces, full CDRs and bag. Final archive 373.9 MiB,
  158,060 messages; playback not repeated in this follow-up. Source/evidence
  manifest, environment/binary hashes and current perception XML are retained.
- Reproduce with a new folder, inside sourced Rover container:
  `python3 tests/perception/run_validation.py --stage lawnmower --scenario lawnmower --lawnmower-heading-script --bag --output artifacts/perception/lawnmower/new-run`,
  then `python3 tests/perception/score_lawnmower.py artifacts/perception/lawnmower/new-run`.
- Next review priority: diagnose canonical-pose divergence before trusting maps
  or odom-driven navigation, then visible near-field sensing/support misses.
  This request did not authorize autonomous planning, automatic safety stopping,
  requirement relaxation, localization tuning or clearing redesign. Container
  restored to original stopped state; no commit/push.

## Restart commands

Host: start the existing container only if needed, then enter its ROS workspace:

```bash
docker start 7568f46f9e2f
docker exec -it -w /workspaces/Payload26_27/Rover 7568f46f9e2f bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
```

Inside the sourced container, as needed (do not repeat all checks just to orient):

```bash
colcon build --base-paths src --executor sequential
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
ros2 launch launch/perception/terrain_sim.launch.py
ros2 topic echo /diagnostics
python3 tests/perception/verify_preprocessing_sim.py --scenario stationary --with-costmap --check-health --domain 230 --output artifacts/perception/e-new
```

Use new output folders and run live probes serially. Preserve canonical
`rover_body_odometry` ownership of `/odom` and `odom→base_link`, and the sole
gateway publisher to `/diff_drive_controller/cmd_vel`. Ground truth stays
test-only/offline. Restore a container you started to its original stopped state.

## Detection diagnosis closeout — December 21, 2026

- Full report: [detection diagnosis](perception_detection_diagnosis.md).
  Additive helpers: `diagnose_detection.py`, `score_sampling.py`, `sampling`
  world, input-copy flags and debug-off scoring. Sources remain test-only.
- 360x41 profile: `tests/perception/fixtures/lidar_sampling_360x41.yaml`.
  Reproduce with `run_validation.py --stage lawnmower --scenario lawnmower
  --lawnmower-heading-script --no-debug-clouds --lidar-config
  tests/perception/fixtures/lidar_sampling_360x41.yaml --output NEW_FOLDER`,
  then `score_lawnmower.py NEW_FOLDER`. Run inside the sourced container's Rover/.
- It confirms all ten objects at least once; visible near-field cube/sphere
  confirmations improve to 617/617 and 311/311. Pebble remains 28/203, block
  347/489. All 1,237 observed acquisition stamps valid; all active-window health
  reports healthy. Native checkpoints 9/9; canonical error still 1.139 m.
- Larger scan profiles failed freshness. A 50 mm scan/map voxel candidate diverged
  to 33.17 km and is rejected. Preserve all failures. Diagnostic health cannot
  establish position accuracy.
- Separate 1,000 Hz IMU/stock LiDAR run: 9/9 checkpoints, peak XY error 0.243 m,
  one TF rejection and degraded intervals. It does not fix stock scan coverage.
  Same-input inertial sampling study: instantaneous 100 Hz phases peak 2.396–15.732 m;
  ten-sample body-axis means at 100 Hz peak 2.673 mm, full-rate peak 0.252 mm.
  This is offline kinematics with native orientation, not an estimator replay
  or a runtime fix. Consider a defined acquisition/averaging contract only after
  review; production remains 100 Hz. Combined dense-scan/1,000 Hz not tested.
- Perception CMake defaults to RelWithDebInfo when unset; explicit Debug honored.
  Fresh control/localization/perception regression: 174 reported tests, no
  failures/errors/skips. Point-LIO has no registered suite. No Docker rebuild.
- Local ignored evidence: `artifacts/perception/diagnosis/`, including configs,
  full events, bags, failed runs, plots and manifests. Sensor/classifier/
  localization/clearing defaults remain unchanged. Do not promote the candidates
  or claim range, immediate-map deposition, hardware or stopping acceptance.
