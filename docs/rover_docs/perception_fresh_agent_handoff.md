# Terrain perception — fresh-agent handoff

Checkpoint: **Component F infrastructure and initial validation implemented;
stop for lead review of unmet detection/clearing gates.** No production support,
threshold, clearing, localization or C&C policy was changed. Read the F report
and latest shared-record checkpoint; F is not fully accepted.

## Read first

1. This file for the restart checkpoint.
2. [Component F report](perception_component_f_report.md) for current results/flags;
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
- HEAD verified: **`e7f289d`**, `Feat perception testing and other features`.
  A–C and approach work are committed there; D, E, F and these handoffs are uncommitted.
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
