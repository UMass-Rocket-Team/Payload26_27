# Terrain perception: implementation record and complete design handoff

Updated: December 21, 2026. Repository: Payload26_27; ROS workspace: Rover.

Fresh context: start with [perception_fresh_agent_handoff.md](perception_fresh_agent_handoff.md).
This shared record remains the complete original design and implementation history.

## Current checkpoint — detection diagnosis and test-only improvement

The user requested investigation of missed obstacles and map-position error.
Read [the diagnosis](perception_detection_diagnosis.md). Sparse 180x11 sampling
and missing/isolated above-threshold returns explain the measured detection
failures. A 360x41 debug-off candidate, retaining 100 Hz IMU and all classifier
rules, confirmed 10/10 targets at least once and passed 9/9 native route
checkpoints over 112.475 sim seconds. All active-window health reports were
HEALTHY; small-object misses and 1.139 m pose error remain. It is test-only.
A separate 1,000 Hz diagnostic peaked at 0.243 m pose error; production stays at
100 Hz. A 50 mm voxel trial diverged severely and is rejected. Build optimization
is now the perception package default; explicit Debug remains available. Fresh
three-package regression: 174 reported tests, zero errors/failures/skips. Preserve
all original failures; range, clearing, map-admission and safety gates stay open.

## Previous checkpoint — lawnmower integration failure recorded

The December 21 request authorized a complete scripted lawnmower/detection test.
Read [the follow-up report](perception_lawnmower_report.md) and latest checkpoint
below. The final full script detected 8/10 targets, but native route checks
failed and canonical-pose disagreement reached 18.3 m XY. No production policy
or localization tuning was changed. Stop for review of pose accuracy and
near-field coverage before claiming navigation readiness.

## Previous checkpoint — F validation ready for review

The lead's **"now move onto F"** authorizes the approved F work. Additive
controlled scenes, visualization, offline scoring and resource measurement are
implemented. Read [the F report](perception_component_f_report.md) and the latest
F checkpoint below for measured results and review flags. Production thresholds,
clearing policy, localization and C&C stay unchanged. Detection range and
clearing remain explicit acceptance gates; do not silently relax them.

## Previous checkpoint — E implemented; review required before F

The continuation request authorized Component E. Read
[perception_component_e_report.md](perception_component_e_report.md) and the
[latest E record](#component-e-implementation-and-review-checkpoint--december-17-2026).
Passive diagnostics and freshness guards are implemented. Final near-field
approach checks pass (130/130 marking cells); the corrected mixed-motion smoke
still fails its far-field marking audit and remains an explicit integration flag.
At that historical checkpoint, threshold relaxation, clearing redesign, automatic
stopping and Component F work awaited direction; the later request authorizes F
validation only.

## Previous checkpoint — D conservative prototype implemented

The latest request, **"ok next component"**, authorized D after the approach
follow-up. D adds the approved stock Nav2 rolling map and inflation architecture.
Read [perception_component_d_report.md](perception_component_d_report.md).

- Full model-derived footprint; 12×12 m, 2 cm grid, odom/base_link, 1 cm padding,
  20 cm inflation. Marking persists through missing detections.
- Clearing gate remains unresolved: the mandatory synthetic control reproduced
  a projected high ray erasing a short obstacle. Clearing and footprint clearing
  are disabled. No observed free space is claimed; removed objects persist.
- Gazebo A–D approach: all 92 checked marking cells matched; rolling center
  followed ~1.02 m. Update cadence ~10 Hz; publication ~3.3 Hz versus configured 5.
- Four-package workspace build/regression and map/lifecycle contracts passed.
  Installed Nav2 standalone shutdown crash was reproduced, backtraced, and fixed
  by a minimal host with explicit callback-group cleanup. Stock layers unchanged.
- Stop for review before E. No automatic stopping/navigation, voxel backend,
  clearing acceptance, Pi/hardware acceptance or continuous health claim.

## Previous checkpoint — requested moving approach completed

The latest request was to drive toward the rock from 1.5 m to 0.5 m and check
whether detections ever arrive, distinguishing isolated from repeated misses.
See [perception_approach_experiment.md](perception_approach_experiment.md).

- Two complete 0.1 m/s approaches against the 80 mm cube: first confirmed at
  0.710 / 0.714 m front clearance; zero further misses to ~0.5 m.
- Inside 1 m, each had 31 consecutive unconfirmed scans (~2.8 s) before acquisition.
  Main issue is late first detection; stopping margin is not yet accepted.
- All 226 approach scans had raw and obstacle outputs observed and reason `ok`.
  Original failed/incomplete harness attempts remain preserved.
- The reproducible approach uses a test-only simulation-clock source wrapper.
  No production source, gateway, sensor, threshold or support setting changed.
- No D implementation or safety acceptance. Review detection/stopping margins
  using this follow-up; previous stationary omissions remain true.

## Previous checkpoint — C implemented; near-field simulation sensing blocker

The lead authorized progression: **"thats fine move on unless there's a major
blocker"**. C is implemented and verified; a major sensing gap was reproduced.
Read [perception_component_c_report.md](perception_component_c_report.md).

- Accuracy within 1 m is the priority; 5 m is early awareness.
- C: 5/15 mm height thresholds, two distinct candidate points, experimental
  4 cm support radius; original measurements/context preserved; no free-space
  inference from missing/unconfirmed/below-ground points.
- Four-package build; 126 reported colcon tests without failures. Separate
  Python regression 131 passed / 11 expected GUI skips. 280 category partitions checked.
- The stock simulated scan misses 80 mm-high blocks at 1 m, 40 mm-high blocks
  at 0.5 m and 20 mm-high blocks at 0.25 m in both tested angular placements.
  Raw matches and ray geometry expose missing measurements, not a C support bug.
- RSP's tested 100 Hz setting is applied. Sensor grid and fixed plane remain.
- **Stop before D. Resolve/review near-field simulation sampling coverage.**
  Clearing output is intentionally empty until D validates pass-over semantics.
- HEAD remains `c202bf8`; investigation/C changes are uncommitted. Original
  A-F text below remains verbatim, SHA256
  03538cfa5cdae3665a83fd7e126420faefba3a1449668577e28ca0ea027f542f.

## Initial assignment and authority (history)

The software lead clarified that the supplied design-team geometry is the latest
available: body length 225 mm, width 85 mm, height 85 mm; track contact length
approximately 150 mm. Contact area approximately 4,000 has unconfirmed units and
unconfirmed total/per-track meaning. Clearance and climbing ability remain TBD.
These supersede the older simulation body dimensions, not the still-unknown
mechanical details.

Lead instruction (verbatim):

> the provided rover geometry is what is the most up to date from the design team. Update the simulation model, test everything else works and fix whatever needs to be adjusted from there. Then revisit this component A plan. If you are about to run out of context, don't proceeed, stop, give a handoff for another agent with fresh context. Save this entire perception piece as a md file in the docs session that you and other agents can continuously reference. Capture all the existing information provided to you initially

Initially authorized: preserve this full handoff; update the simulation geometry and
necessary dependent configuration/tests; run regression checks; repair resulting
regressions within that scope; revisit Component A's plan. Perception A-F is not
yet implemented. Preserve explicit component review gates. No commit, push, merge,
PR, autonomy, localization tuning, or estimator repair is authorized.

## Session status and restart instructions

- Starting checkout: clean main, commit 5d3c088.
- No AGENTS.md was found in the repository or its checked ancestor paths.
- Host has Docker but no ROS, colcon or pytest. Last inspected project container:
  7568f46f9e2f (thirsty_easley), stopped. Recheck current state before using it.
- Historical December 7 baseline in localization_component_g_report.md: scoped
  build passed; 94 sensor/localization tests passed with 11 opt-in lifecycle skips;
  full colcon suite had one C&C logging assertion failure plus its CTest wrapper.
  These are historical results, not a fresh all-green baseline.
- Preserve the accepted localization drift, delivery and startup limitations.
- Lead approved the geometry placement proposal: retain provisional roller diameter 55 mm,
  track width 20 mm, side gaps 2 mm, chassis clearance 10 mm; move track assemblies
  below the taller chassis and interpret 150 mm nominal contact span as the
  front/rear roller-center distance. Do not infer dimensions from contact area.
- If context is nearly exhausted, stop implementation and append exact completed
  work, commands, outcomes, pending processes/questions and next steps here or in
  a linked restart handoff. Do not silently continue into A.

## Component A plan proposed before the geometry correction

This is a proposal, not an accepted implementation. Revisit after geometry tests.

1. Modular C++17 preprocessing node directly consumes raw /lidar/points.
2. Validate dimensions/layout/XYZ, distinguish invalid clouds from rejected points.
3. Sensor-relative Euclidean range: sensor minimum (currently 0.05 m), proposed
   10 m cap; no downsampling, accumulation or outlier rejection.
4. Measurement-time TF; retain original coordinates/header, source point indices,
   physical sensor origin and transformed base_link points. No latest-TF fallback.
5. Proposed finite model-derived exclusion volumes cover visual and collision
   primitives, including decorative tracks; moving geometry follows its real
   link. Proposed 1 mm padding is configurable and remains unapproved.
6. Optional filtered debug cloud and counters/timing; unusable observations are
   not evidence of free space.

Proposed new files (none implemented):

```text
Rover/src/rover_perception/CMakeLists.txt
Rover/src/rover_perception/package.xml
Rover/src/rover_perception/cpp/perception_node.cpp
Rover/src/rover_perception/cpp/cloud_preprocessing.cpp
Rover/src/rover_perception/cpp/self_filter.cpp
Rover/src/rover_perception/include/rover_perception/scan.hpp
Rover/src/rover_perception/include/rover_perception/cloud_preprocessing.hpp
Rover/src/rover_perception/include/rover_perception/self_filter.hpp
Rover/config/perception/perception.yaml
Rover/launch/perception/model_geometry.py
Rover/launch/perception/preprocessing.launch.py
Rover/launch/perception/preprocessing_sim.launch.py
Rover/tests/perception/test_cloud_preprocessing.cpp
Rover/tests/perception/test_self_filter.cpp
Rover/tests/perception/test_model_geometry.py
Rover/tests/perception/test_preprocessing_ros.py
Rover/tests/perception/verify_preprocessing_sim.py
docs/rover_docs/perception_component_a_report.md
```

Reuse existing model expansion/localization bringup and installed dependencies;
no additional system dependency proposed. Gate A covers malformed schemas,
strides/byte order, nonfinite XYZ, range boundaries, self-mask versus adjacent
external points, source identity/timestamps, acquisition-time missing TF,
empty/all-invalid clouds, existing-config-only translated/rotated mounts and
concurrent localization. Report point counts, scans/drops, median/p95/max
processing timing, environment, failures and limitations before review.

## Original supplied handoff (complete, verbatim)

The text below is preserved without deleting requirements, references, numerical
starting values, uncertainties or deferred decisions. Later dated decisions above
and appended records clarify status; retain the original for traceability.

---

UMass Rocketry — Rover Terrain Perception
Coding-agent implementation handoff
Date: December 16, 2026
Status: Design discussion complete. Implementation not yet performed by this handoff.
Repository: Payload26_27, Rover workspace
Milestone: Terrain perception (perception portion of original MVP 3)
Target: ROS 2 Jazzy, Gazebo Sim, C++17, Raspberry Pi 5 (eventual deployment)
1. Instructions to the coding agent
Implement terrain perception incrementally: A → B → C → D → E → F. Stop after each component and obtain explicit approval from the software lead before starting the next. Do not interpret approval of this design document as approval to skip the component gates.

Before making changes:
1. Inspect the current checkout, branch, working tree, existing instructions, launch files, build conventions, model geometry, sensor contracts and tests. The repository may have changed since the snapshot reviewed during planning.
2. Read the relevant existing documentation (Section 3). Record baseline configuration and test status. Preserve unrelated changes and previously accepted limitations. Do not reopen localization investigations or tune localization unless separately authorized.
3. Propose Component A's bounded implementation plan, exact files to change, tests and any unresolved contract questions. Implement only the authorized component.
4. At the end of each gate, report changes, exact commands and test results, measurements, failures, limitations, remaining decisions and next proposed scope. Wait for lead approval.
Do not silently change requirements, overwrite existing interfaces, adopt new dependencies or materially change architecture when a test fails. Explain the failure, propose options and request approval. Do not claim hardware or mission readiness from simulation. Do not commit, push, merge or open a PR unless separately requested.

Decision hierarchy: Requirements explicitly approved by the lead are binding. Numerical starting values identified as provisional are configurable working defaults, not acceptance thresholds or mechanical facts. Proposed implementation details are recommended unless discovery shows a better approach; raise material deviations before proceeding.
2. Mission and scope
The UMass Rocketry rover is intended to autonomously explore a largely flat, potentially feature-poor desert for approximately 5–15 minutes. Command and control, sensor integration and local localization have been implemented. The next milestone is to make surrounding terrain actionable for navigation. Full global SLAM, autonomous navigation and mission planning follow later.
Initial objective
Given raw LiDAR observations, identify ground, small traversable protrusions and larger non-traversable objects. Represent confirmed obstacles in a rolling, robot-centered local costmap, with appropriate space clearing, inflation, uncertainty handling and health reporting. Demonstrate the pipeline while driving the rover manually or using existing scripted commands in Gazebo.
Approved scope and exclusions
- Assume flat terrain for the baseline.
- Use deterministic computational geometry, no machine learning.
- Use height thresholding relative to a fixed body-relative ground reference; no RANSAC or orientation compensation until evidence warrants further work.
- Permit small pebbles based on configurable provisional mechanical thresholds; avoid larger obstacles.
- Aim for reliable detection at 2–5+ m, conditioned on obstacle dimensions and actual scan resolution. Characterize the achieved detection envelope; this is a target, not a claim or a universal range requirement for every pebble.
- Require multiple nearby candidate obstacle points initially.
- Use the existing Nav2 obstacle and inflation layers with a rolling local costmap only. If 2D clearing cannot reliably handle pass-over rays, revisit voxel-based clearing explicitly.
- Reuse existing command-and-control, sensors, model and localization. No new velocity publishers, autonomous maneuvers, planner/controller selection, full Nav2 navigation bringup, global map, loop closure, coverage planner, terrain semantics, slip prediction, soil classification, slope/depression detection or emergency-stop implementation in this milestone.
- Passive health reporting only. Future autonomous navigation consumes it and inhibits motion when necessary.
Mechanical inputs (approximate, not final validated dimensions)
Property	Lead-provided planning value
Body length	225 mm
Body width	85 mm
Body height	85 mm
Track contact length	Approximately 150 mm
Contact surface area	Approximately 4,000 (assumed mm²; confirm units and whether total/per-track)
Full footprint including tracks	Derive from authoritative simulated geometry
Ground clearance / obstacle-climbing capability	TBD by final hardware and tests
LiDAR mount	Use existing authoritative model/configuration and TF
Body height, body width and track contact length do not establish the real traversable rock height or safe clearance. Do not tune mechanics-dependent thresholds against simulation as if final hardware were known.
3. Existing repository context and reference files
The following paths and interfaces were observed in the earlier repository snapshot; verify them in the current checkout before implementing.
- docs/rover_docs/dev_roadmap.md — original architecture, subsystem boundaries and MVP 3.
- docs/rover_docs/complete_localization_handoff.md, localization_component_g_report.md, localization_validation.md — localization contracts and unresolved limitations.
- Rover/config/localization/README.md — canonical odometry and TF.
- Rover/config/sensors/lidar.yaml, lidar_bridge.yaml, imu.yaml — sensor configuration and bridge.
- Rover/models/sensors/lidar_mount.xacro, lidar_sensor.xacro, Rover/models/test_diff_drive_xacro.urdf — geometry/model.
- Rover/launch/robot_model.py, localization/calibration.py, localization_sim_launch.py, cnc_sim_launch.py — model-derived transforms and reusable bringup.
- Rover/src/rover_localization/, Rover/src/rover_control/ — existing C++/Python packaging conventions.
- Rover/tests/localization/, Rover/tests/sensors/, Rover/scripts/checks/ — existing test patterns; reuse where appropriate.
Existing contracts from prior review:
Interface	Contract
/lidar/points	sensor_msgs/msg/PointCloud2, lidar_link, raw sensor observations
Simulated LiDAR	180 horizontal × 11 vertical samples, 11 Hz default, 0.05–20 m provisional range, zero injected noise baseline; grid approximation, not physical Unitree L1 scan pattern
/odom	nav_msgs/msg/Odometry, canonical Point-LIO-derived body odometry
TF	Existing converter alone publishes odom -> base_link; model publishes mounting transforms
Wheel odometry	Independent feedback diagnostic; not primary TF or fused automatically
C&C	Existing manual/scripted source and gateway; do not modify or bypass
Known localization constraints: sparse terrain drift, long-duration vertical/pitch drift, intermittent timing/delivery issues, uncalibrated physical behavior and unresolved continuous health policy. Earlier simulation reported sparse RMSE ~6.27 m and long-run final error ~14.12 m (dominated by vertical drift); these are characterization, not proof of planar mission accuracy. Do not introduce a fixed world-`odom.z` ground plane or assume a fresh pose is accurate. Do not absorb localization repair into perception. A later fresh transform can still have drift.
4. Architecture and interface contracts
```mermaid
flowchart TD
    L["Raw LiDAR /lidar/points"] --> A["A: Preprocessing"]
    T["Existing model TF"] --> A
    G["Authoritative contact geometry"] --> B["B: Fixed ground reference"]
    A --> C["C: Point classification + spatial support"]
    B --> C
    C --> M["Confirmed obstacle marking"]
    C --> Q["Qualified clearing evidence"]
    C --> U["Observed uncertainty / debug"]
    M --> D["D: Nav2 rolling local costmap"]
    Q --> D
    O["Existing odom -> base_link TF"] --> D
    D --> N["Future navigation (out of scope)"]
    A -. status .-> E["E: Health monitor"]
    B -. status .-> E
    C -. status .-> E
    D -. status .-> E
    E -. health .-> N
```
Recommended implementation: one modular C++ perception node for A–C and E; D hosted through existing Nav2 costmap infrastructure with an appropriate lifecycle. There is no requirement to serialize every intermediate result over DDS. F is testing/visualization infrastructure. Keep modules independently testable and debug publication optional.
Topic names (provisional; validate against current repository)
Interface	Type	Purpose
/lidar/points	PointCloud2	Existing raw input
/tf, /tf_static	TFMessage	Existing pose and extrinsics
/perception/filtered_points	PointCloud2	Optional preprocessing debug output
/perception/ground_points	PointCloud2	Optional ground debug output
/perception/traversable_points	PointCloud2	Optional small-protrusion debug output
/perception/obstacle_points	PointCloud2	Confirmed marking observations
/perception/unknown_points	PointCloud2	Observed uncertain/unconfirmed points for debug and downstream evidence
/perception/clearing_points	PointCloud2	Qualified observations for clearing; confirm semantics experimentally
/local_costmap/costmap	OccupancyGrid	Standard rolling costmap visualization/interface
/diagnostics (confirm conventions)	DiagnosticArray	Machine-readable perception health
Use standard ROS messages. Ground-plane model and classification internals need not be public topics. Preserve acquisition timestamps and frame identity. Use original LiDAR-frame coordinates for externally published observation clouds where practical so the actual sensor origin is unambiguous; retain transformed body coordinates internally with source indices. If publishing transformed points, explicitly supply the physical sensor frame/origin to costmap observation handling. Do not accidentally raytrace from base_link.
Proposed additive layout (not a mandate to restructure)
Rover/
  src/rover_perception/
    CMakeLists.txt
    package.xml
    cpp/
      perception_node.cpp
      cloud_preprocessing.cpp
      ground_reference.cpp
      obstacle_classification.cpp
      perception_health.cpp
    include/rover_perception/
  config/perception/
    perception.yaml
    costmap.yaml
  launch/perception/
  tests/perception/
  worlds/  # dedicated perception test scenario(s)
docs/rover_docs/  # design/validation records per existing conventions
5. Component A — Point cloud preprocessing
Responsibility: Clean raw data without deciding traversability. Preserve information that might correspond to a small obstacle.
Requirements and implementation
1. Subscribe directly to raw /lidar/points, independently of Point-LIO. Do not depend on registered or downsampled LIO clouds.
2. Validate PointCloud2 dimensions, field layout and XYZ representation; reject malformed clouds. Remove nonfinite XYZ and invalid ranges. Keep counters distinguishing individual rejected points from entire invalid clouds. A missing/invalid/all-invalid raw observation is not evidence of free terrain.
3. Filter by sensor-relative Euclidean range. Configurable lower and upper bounds; reuse authoritative sensor minimum (currently 0.05 m in sim). A 10 m initial processing cap is a proposed starting value; experimentally assess range, preserving full raw data for comparative analysis. Do not interpret 2 m as a minimum range. Near obstacles matter.
4. Use the existing mounting transforms at the scan acquisition stamp to calculate base_link-relative point coordinates. Do not duplicate any LiDAR extrinsic values in this package. Changing a mount translation or rotation in its existing config must automatically affect perception through the model and TF, with no other manual edits.
5. Self-filter using configurable 3D exclusion volumes based on full authoritative simulated rover geometry (body, tracks, relevant mounting pieces). Use minimal padding. Share the full footprint/geometry basis with Component D. Body-fixed bounds use base_link; a moving/mount-relative exclusion follows its actual link. Do not discard an infinite vertical column above the footprint or implement a broad radial blind zone. If model geometry cannot support the desired behavior, raise the question.
6. Recommended baseline: no voxel downsampling, radius/statistical outlier filter, intensity classification or scan accumulation. Use independent scans; Gazebo's current point clouds are instantaneous snapshots. Physical scanning/deskew is a deferred hardware question. Component C handles spatial support for obstacle evidence.
7. Use compatible sensor QoS verified from live endpoints; bounded queue and no stale backlog. Process incoming valid scans event-driven. Do not invent a newer stamp, use latest TF in place of missing measurement-time TF, or modify raw input for localization.
Output and tests
Return a filtered per-scan representation with original header, sensor origin, source point association, body-frame points, validity and rejection counters. Optional debug cloud.

Gate A tests: valid/invalid XYZ and schema, range boundary, self-mask vs nearby external points, translation and rotation mount changes with only existing config edits, timestamp preservation, missing TF, empty/all-invalid cloud, concurrency with localization. Report retained/rejected counts and timing. Stop for lead review.
6. Component B — Ground reference
Responsibility: Establish nominal ground height, not classify points.
Approved baseline
Use a fixed, horizontal body-relative plane in base_link. Derive the nominal support plane from the simulated model's track/roller/contact geometry in its nominal level configuration. Use authoritative model geometry and existing transforms rather than a copied set of dimensions. Validate the chosen support surface against Gazebo; no ground-truth dependency at runtime. If geometry is ambiguous or cannot provide a reliable nominal plane, stop and seek a lead decision rather than silently adding an independent manual offset.

If the body origin is h above the supporting surface, the nominal plane is z = -h. Represent it internally with normalized upward normal n and offset d in n·p+d=0 (for a horizontal plane n=(0,0,1), d=h). Signed height is n·p+d. Include frame, acquisition context and validity. Keep this interface adaptable to future plane estimation without modifying C.

Do not use a fixed odom/world Z reference, RANSAC, or pitch/roll compensation initially. LiDAR mounting height is not the body ground offset; A's model transform already accounts for mounting. A mounting-only config change must not require ground-offset changes.
Limitation and validation
The fixed plane assumes the rover remains approximately level. Height error from angular error is about distance × tan(angle): at 5 m, 0.1° ≈ 8.7 mm, 0.5° ≈ 43.6 mm, 1° ≈ 87 mm. Errors are therefore material at the requested range and proposed pebble threshold. Characterize stationary level, straight drive, turn, controlled pitch/roll, support-geometry change and changed sensor mount. Do not claim orientation robustness; a fixed reference is not able to detect all assumption violations. If results warrant compensation, report evidence and seek approval before introducing it. Stop for lead review.
7. Component C — Obstacle classification / traversability
Responsibility: Use B's ground-relative signed height to classify observations and confirm obstacle candidates geometrically.
Configuration and classification
All geometric quantities use SI units internally and in config. Starting values are reasonable provisional estimates only:
Parameter	Initial value / policy
Ground tolerance	0.005 m
Maximum traversable protrusion height	0.015 m
Minimum obstacle support	2 total distinct above-threshold points, including candidate
Neighbor radius	Configurable; choose a documented experimental starting value and characterize
Spatial support	Same scan; 3D proximity; no temporal accumulation initially
For finite signed height H, ground tolerance G and maximum traversable height T, validate 0 ≤ G < T:
- H < -G: unknown/observed ambiguity, not free.
- -G ≤ H ≤ G: ground.
- G < H ≤ T: traversable protrusion.
- H > T: obstacle candidate. Accept as confirmed only if its distinct nearby above-threshold candidate support meets configured count. Otherwise label unconfirmed, not traversable or clearing evidence.
Use deterministic comparisons; specify inclusive/exclusive boundary conventions as above. Avoid self-counting twice, duplicate returns and unrelated ground points counting as evidence. Use efficient spatial indexing or a small neighborhood search appropriate to measured cloud size; do not introduce costly object segmentation merely to support neighbors. Preserve actual measurements, not synthetic interpolated objects.

No mechanical threshold sweep during this milestone. Synthetic boundary tests are required; keep both provisional values fixed during detection experiments. The final design and physical traversal capability determine eventual thresholds. Revisit after mechanical/hardware tests.
Why spatial support must be experimented with
One isolated hit can be noise; lead requires multiple nearby points initially. But simulated horizontal sample spacing of 2° corresponds to roughly 70 mm at 2 m and 175 mm at 5 m. Vertical spacing is also coarse, so a small hazard may produce a single return. Support radius/count and range can trade false positives against missed obstacles. Test progressive candidate ranges/counts/radii and angular offsets, optionally compare a one-hit diagnostic baseline for measurement only. Do not silently switch the production baseline to single-point confirmation. Do not widen the radius arbitrarily to merge distinct objects. Report achievable envelope and missed hazards.
Outputs / acceptance
Confirmed obstacle cloud for marking; optional ground/traversable/unconfirmed debug streams; qualified clearing observations for D. Preserve original stamps and origin. Do not reinterpret missing, rejected, unsupported or significantly below-ground observations as free space. Object clustering, bounding boxes and ML are out of scope; D's footprint and inflation represent clearance, and future navigation plans paths.

Test threshold boundaries, valid negative heights, distinct support count/radius boundary, single isolated obstacle, multiple nearby candidates, widely separated candidates, empty cloud and parameter validity. Separate sensing failure from classification rejection. Report results and stop for lead review.
8. Component D — Rolling local costmap
Responsibility: Maintain an actionable, bounded local 2D representation of observations using existing Nav2 Jazzy costmap infrastructure.
Approved architecture
- Use stock Nav2 obstacle layer (2D) plus inflation layer and rolling window only. No SLAM/static map or map->odom dependency.
- Use odom as the costmap's global reference and base_link as robot frame. The rolling window follows rover position; cells representing stationary objects remain stationary in odom while within the window, subject to localization accuracy.
- Use full model-derived polygonal rover footprint, including tracks, not a circle or body-only rectangle. Share authority with A's self-filter geometry. Footprint collision checking and actual motion generation belong to future navigation.
- Verify the supported standalone costmap lifecycle launch in the installed Jazzy version. Use the minimum supported bringup or a minimal wrapper if needed; do not launch unrelated navigation behaviors or velocity publishers.
- Use distinct marking and clearing observation sources, preserving physical sensor origin and acquisition stamp. Verify Nav2's height filters, transformed coordinate semantics, obstacle/raytrace ranges and observation buffer behavior against the installed implementation. Avoid secondary absolute odom-Z clipping of legitimate classified points, especially given known vertical drift.
Provisional configurable map settings
Setting	Starting point
rolling_window	true
track_unknown_space	true
width / height	12 × 12 m (6 m extent along cardinal directions from center)
resolution	0.02 m (600 × 600 cells)
update / publish frequency	10 / 5 Hz initially
footprint_padding	0.01 m
inflation_radius	0.20 m (measured outward from occupied cell, not guaranteed extra body clearance)
cost_scaling_factor	Configurable; choose documented starting value
obstacle/raytrace ranges	Coordinate with processing cap/window and actual valid evidence
For detection tests at 7 m, enlarge the costmap window as required (e.g. 16 × 16 m) without claiming the larger size proves sensing capability. Benchmark resolution/rates at concurrent load. Padding/inflation are not final hardware safety margins.
Marking, clearing and persistence
Confirmed obstacle observations mark occupied cells. Valid geometric free-space evidence may clear cells; observations are not permanent merely because first marked. Use observation-based clearing and window eviction, not clearing by time expiry, missing scans, unsupported points, all-invalid returns, occlusion, or stale data. A known obstacle should persist during a transient missed detection. Do not replay stale buffered observations as fresh. Validate relevant freshness/observation-persistence settings.

Critical engineering gate: Stock obstacle layer projects rays into 2D. A higher 3D ray passing above a small rock may cross that rock's grid cell when projected, falsely clearing it. A lower/higher ray is not automatically proof the entire collision-relevant column is clear. Qualify clearing observations carefully based on relevant geometry. Do not indiscriminately feed arbitrary ground/high rays as proof of free space. Verify controlled pass-over, occlusion, removal and reobservation scenarios including short hazards. Also check footprint-clearing behavior so it cannot erase valid hazards incorrectly.

If stock 2D cannot satisfy reliable marking/clearing, stop and revisit the voxel layer with the lead, rather than accepting incorrect clearing. Voxel vertical range and resolution need validation given the small rover and odom-Z drift. If even that approach is inadequate, propose a thin dedicated layer, not an unauthorized rewrite. It is acceptable for a prototype to retain conservative obstacle evidence with an explicitly documented clearing limitation; it is not acceptable to report clearing as passed when it is not.
Unknown policy
Nav2's internal costs distinguish free (0), graded inflation, lethal (254), and NO_INFORMATION (255). Unknown is not a conventional high-cost graded cell. Keep unobserved space distinct from observed ambiguous/unsupported candidate points. Observed ambiguity must be treated more conservatively than unobserved space and must never clear existing occupied evidence. Do not automatically mark every isolated candidate lethal (that defeats C's support policy). Preserve separate uncertainty information; if a distinct graded uncertainty representation is needed beyond stock layers, raise a design decision rather than adding one silently.

Future navigation should prefer confirmed free space, permitting unobserved areas only when appropriate to exploration. A planner's allow-unknown switch alone does not guarantee this preference. Do not implement movement policy here.
Gate D validation
Verify model-derived footprint, initial unknown map, obstacle marking, inflation, stationary obstacle position under translation and rotation, vertical drift/height filtering, out-of-window eviction, false positive retention, occlusion, physical removal and valid reobservation, pass-over false clearing, stale/invalid input, range consistency and costmap update load. Stop for lead review.
9. Component E — Perception health
Responsibility: Lightweight passive monitoring integrated into rover_perception. No new commands or C&C modifications.
State model
- STARTING: waiting for usable prerequisite data/TF and costmap observations.
- HEALTHY: required observations and processing are fresh and valid.
- DEGRADED: abnormal timing/validity condition; explicitly identify the reason.
- UNAVAILABLE: required observations, transforms or costmap updates cannot be trusted or are not being produced.
HEALTHY means operational data health, not proof of detection accuracy or ground-plane validity. Sensor sparsity and fixed-plane assumptions remain limitations even in nominal state.

Configurable freshness timeouts: 0.300 s warning, 0.500 s unavailable. Validate and document actual behavior using receipt/processing liveness from monotonic time and acquisition stamps/TF from ROS time; do not compare unrelated clock epochs. Handle Gazebo pause, clock rewind, backlog and delayed acquisition explicitly. For a clock reset follow existing consistent epoch/restart behavior; do not invent fresh stamps.
Monitor and report
- Raw LiDAR receipt and valid scan age, frame, schema and valid-point ratio.
- TF availability at acquisition and freshness of required localization transform for D.
- Ground geometry/reference availability; classification success and point counts.
- Processing latency, drop/reject counters, costmap observation/update freshness. A periodically republished stale map is not fresh sensor evidence.
- Distinguish a legitimate empty obstacle cloud from failed perception or an all-invalid raw cloud.
Use standard DiagnosticArray periodically (~1 Hz starting point), immediate significant state transitions and transition-based warnings/errors rather than per-scan log spam. Include precise failure reasons and useful counters. A separate process watchdog is deferred; future consumers should detect total perception process failure through diagnostics freshness.

On invalid/stale observations, prevent their marking/clearing and report associated costmap staleness; preserve existing occupied information, do not reset to free. Resume only on fresh valid inputs and a valid epoch. Fail startup on invalid configuration rather than guessing. Do not restart unrelated subsystems automatically. Manual C&C remains unchanged; future navigation consumes the health contract and handles autonomous stopping.

Gate E tests: startup, healthy empty obstacle output, stale or missing raw scans, wrong frame/missing transform, malformed data, delayed acquisition, interrupted costmap observations, recovery, pause/reset, no stale marking/clearing, log suppression. Stop for lead review.
10. Component F — Visualization, testing and validation
All F decisions approved by the lead: Dedicated controlled test world; progressive experiments rather than exhaustive sweep; localization-only vs integrated performance comparison; stop for review after every component; ask before changing requirements or architecture after failure.
F.1 Visualization and test infrastructure
- Add dedicated Gazebo perception test world(s) with known collision shapes, positions and sizes (boxes, spheres/rock-like geometry, pebbles, walls, groups/occlusion). Leave original default world unchanged.
- Add additive bringup reusing existing model, sensors, localization and manual/script C&C. No complete autonomy bringup.
- Provide dedicated RViz config: raw/filtered/categorized clouds, ground reference plane, rover model/footprint, local costmap, TF and pose. Debug streams independently toggleable; not deployment dependency.
- Use deterministic C++ unit tests and targeted ROS/Gazebo integration checks per gate; reuse existing conventions. Record/replay relevant sensor/TF/odometry/diagnostic/costmap data where useful. Ground truth is test-only; never feed it to production perception.
F.2 Progressive detection study
Keep mechanical thresholds fixed at provisional 5/15 mm. Characterize geometry/sampling and spatial support rather than trying to optimize mechanical threshold values.

Candidate scenario dimensions (not full factorial):
- heights: 10, 20, 40, 80, 150 mm;
- widths: 30, 80, 150, 300 mm;
- distances: 0.5, 1, 2, 3, 5, 7 m, where relevant;
- several angular phases/offsets relative to scan rays, varied headings and target profiles;
- compare 2, 3 and other justified support counts/radii; optional one-hit diagnostic comparison only; assess range cap;
- first establish a detectable baseline with larger obstacles, then narrow to borderline/mechanically significant obstacles. Use repeated independent placements/offsets rather than treating identical stationary scans as independent trials; report denominators.
Record per scenario: target geometry/pose, sensor visibility and raw target-hit count, surviving A hits, C candidate and supported counts, marking result, detection rate, false-positive rate, false negatives and processing latency. Distinguish:
1. no raw target measurement (sensor limitation);
2. target measurements removed by A;
3. candidate/support rejected by C;
4. confirmed target not represented/retained by D.
Use known simulated geometry and test-only truth to score detections. Define matching tolerance and metric denominators explicitly. Report achieved envelope by geometry and distance, not a blanket detection range. If the target 2–5+ m is not demonstrated for relevant objects, explain why and request review; do not lower the target silently.
F.3 Integrated scenarios
Empty flat world, single rock, mixed obstacle field, straight motion, turning in place, changed mounting configuration (only existing config), controlled pitch/roll, temporary occlusion, physical removal and reobservation, pass-over clearing, invalid/stale sensors/TF, clock reset, rolling eviction and extended operation. Measure reference error versus distance for tilt. Use scripted trajectories where reproducibility helps. Pass-over clearing is a mandatory D/F gate.
F.4 Performance study
Run comparable, paired scenarios: baseline sensors+C&C+localization and integrated baseline+perception. Keep world, trajectory, duration, clocks, acquisition configuration and host resources as comparable as possible. Avoid concurrent broad sweeps contaminating results. Record:
- CPU utilization (per process and total), peak and trend RSS;
- incoming/processed scan rates and dropped/rejected scan counts;
- median/p95/max per-stage and end-to-end processing latency;
- costmap update/publication rate and latency;
- localization output/TF rate, timing/delivery and truth-relative error where available;
- simulation real-time factor, logging/debug configuration, relevant host environment.
Nominal 11 Hz LiDAR implies ~90.9 ms between scans; aim for sustained processing without backlog. This is a planning budget, not an experimentally accepted safety or absolute latency limit. Distinguish simulated time vs wall-clock throughput. Report tradeoffs and any material localization degradation; seek lead review before tuning unrelated systems. Development machine measures cannot establish Pi feasibility.
F.5 Deliverables / acceptance
Provide a runnable perception simulation, configuration, RViz preset, automated tests, experiment scripts/fixtures, reproducible commands and validation report including actual results, environment, limitations and deferred items. Record regressions and skips honestly; do not claim universal pass based on partial evidence. Stop for final review.
11. Milestone definition of done and review gates
Gate	Demonstration / deliverable
A	Clean raw observations, correct filtering and model-derived transform; mount-only config-change test
B	Model-derived nominal support plane, signed-height contract; characterized fixed-plane limitations
C	Correct threshold classification, multi-point confirmation; configurable parameters, support/range evidence
D	Rolling costmap, footprint, marking/inflation, evidence-based clearing; pass-over test or explicit unresolved gate
E	Passive health, diagnostics, freshness/fault tests; no stale clearing
F	Integrated demo, controlled detection envelope, paired performance report, all limitations and hardware backlog
Final review checklist:
- [ ] A–E gate reports approved individually.
- [ ] Dedicated perception bringup runs with existing C&C, sensor and localization infrastructure.
- [ ] Ground and protrusions classified correctly in baseline assumptions.
- [ ] Multi-point spatial confirmation parameters experimentally selected and documented.
- [ ] Measured reliable detection envelope reported against 2–5+ m target, including misses.
- [ ] Rolling local costmap correctly marks, retains, inflates and clears observations.
- [ ] 3D pass-over false clearing explicitly tested; no unqualified pass if unresolved.
- [ ] Sensor mount changes propagate without duplicated parameters.
- [ ] Health status reflects fresh valid observations, not merely published messages.
- [ ] RViz available; debug streams configurable.
- [ ] Paired performance and localization-impact measurements recorded.
- [ ] No unauthorized unrelated subsystem changes, autonomy behavior or global mapping.
- [ ] Remaining physical and mission acceptance gates documented.
12. Explicit deferred engineering backlog
Revisit with final physical rover and software lead:
1. Ground tolerance and maximum traversable height (5/15 mm are placeholders). Measure sensor noise, actual climb capability, clearance, traction, approach angles and material effects. Do not assert actual obstacle capability based on body height.
2. Final footprint, model-derived support geometry, minimal self-filter padding, mount calibration, inflation/clearance and track details.
3. Physical LiDAR variant, pattern, timing/deskew and detection envelope. Simulation grid pattern does not prove real detection.
4. Ground orientation compensation or RANSAC only after evidence from tilt/ground-reference tests; choose validated orientation source if necessary.
5. Hardware Pi 5 CPU/memory/thermals and combined runtime performance; physical sensor/actuation safety.
6. Existing localization accuracy, vertical/pitch drift, timing, continuous health and physical validation.
7. Future navigation's footprint collision checking and conservative treatment of observed uncertainty, preferred known space and allowed exploration of genuinely unknown space. Do not equate allow_unknown with a graded preference policy.
8. Global/persistent mapping, slope/roughness/ditch detection, semantic classification and mission coverage planning as separate future work.
13. Reference documentation
Original project planning: docs/rover_docs/dev_roadmap.md and project source rover_software_mvp_roadmap.md. The repository snapshot and discussion established the design; the coding agent should verify contracts in the current checkout.

Nav2 official Jazzy reference:
- Costmap 2D: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/
- Obstacle layer: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/obstacle/
- Voxel layer: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/voxel/
- Inflation layer: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/inflation/
- Environmental representation: https://docs.nav2.org/jazzy/getting_started/navigation_concepts/environmental_representation/
Next action for coding agent: Inspect current repository and prepare Component A's implementation plan and contract checks. Do not implement B or subsequent components until the lead reviews A's results.


## December 16 geometry-update baseline

Fresh checks before geometry edits, existing container 7568f46f9e2f:

- Existing sensor/localization command below: **94 passed, 11 skipped**, 0.83 s.
  Skips are the opt-in Gazebo lifecycle cases. The enclosing shell later returned
  1 because its final pgrep found no simulation processes; pytest itself passed.
- `colcon build --base-paths src --executor sequential --symlink-install
  --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS`:
  **3 packages finished**, exit 0; 13.6 wall seconds.
- Raw logs/command JSON: ignored `Rover/artifacts/perception/model-update/`.
- Container was started for these authorized tests; no image rebuild or install.

Sensor/localization baseline command, repository root inside sourced Jazzy:

```bash
python3 -m pytest -q Rover/tests/sensors \
  Rover/tests/localization/test_startup.py \
  Rover/tests/localization/test_truth_alignment.py \
  Rover/tests/localization/test_localization_resources.py \
  Rover/tests/localization/test_localization_scoring.py \
  Rover/tests/localization/test_localization_scenarios.py \
  Rover/tests/localization/test_localization_bag.py
```


### Geometry mapping approved by the lead

- Body collision/visual box: 225 x 85 x 85 mm; base_link remains body center.
- Existing provisional roller radius 27.5 mm and clearance 10 mm imply support
  plane 52.5 mm below base_link. Roller and tread centers would move to z=-25 mm.
- 150 mm nominal contact span maps to roller-center spacing 150 mm, so the
  capsule tread envelope would be 205 mm long (150+55 mm), not 150 mm overall.
  Actual collision support remains four rollers, not a continuous belt.
- Retaining track width 20 mm and side gaps 2 mm gives wheel-center separation
  109 mm and outer track width 129 mm (130.2 mm including decorative markers).
- LiDAR stand bottom would move from z=17.5 mm to z=42.5 mm (new chassis top);
  sensor center would become z=82.5 mm in base_link, x=75 mm unchanged.
- Spawn height must clear the lowest support surface; derive from the expanded
  model rather than leave the old 30 mm constant. Nominal support height 52.5 mm
  plus the existing 2.5 mm drop gives proposed spawn z=55 mm.
- Masses, friction, scan pattern/rates/ranges, C&C limits and localization tuning
  remain existing provisional values. Inertias recalculate from geometry.
- Update dimension-dependent sensor/calibration tests and wheel-validation
  expectations; avoid weakening validity/timing checks or rewriting old evidence.

The track interpretation and clearance are simulation choices, not design-team
mechanical confirmation. Contact area ~4,000 is retained unresolved.


### Lead decision and full pre-change regression

The lead explicitly selected: **"Use those provisional track dimensions and
placement."** The geometry mapping above is authorized for simulation. Clearance,
roller/track dimensions and contact-span interpretation remain provisional,
not verified hardware specifications. The 225 x 85 x 85 mm body and approximate
150 mm contact length are the supplied design-team inputs.

Fresh baseline colcon test: **66 tests, 0 errors, 0 failures, 0 skips**, exit 0.
The historical C&C logging failure did not reproduce; no root-cause fix is claimed.
Commands in sourced Jazzy + normal overlay, Rover working directory:

```bash
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
```

Elapsed wall time 126.1 s. Exact commands/logs are in the ignored model-update
artifact directory. A bounded pre-change rich-scene smoke capture is being run
with the existing test-only truth probe before source geometry edits.


### Implemented geometry and dependency adjustments

- Xacro body updated to 0.225 x 0.085 x 0.085 m. New named contact-span
  property 0.150 m; tread envelope length derived as contact span + track height
  (0.205 m). Track/roller centers derive from provisional ground clearance
  (-0.025 m relative to base_link). Masses/friction and two-drive/passive-rear
  arrangement preserved; inertias recalculate from changed geometry.
- Controller separation updated to 0.109 m; radius stays 0.0275 m.
- Existing LiDAR mount z changed to 0.0425 m, the new chassis top. Its center
  becomes (0.075, 0, 0.0825) m in base_link; mounting TF/extrinsics remain model-derived.
- Existing model helper now computes spawn height from nominal collision shapes
  (box/cylinder/sphere) and joint origins, with the existing 2.5 mm drop. Current
  spawn is 0.055 m. No runtime ground-reference/perception implementation added.
- Truth probe records the same model-derived spawn instead of stale 0.030 m;
  wheel probe checks current controller config plus its independent model checks
  instead of stale 0.094 m. Sensor/calibration expected transforms updated.
- Added test_rover_geometry.py: design dimensions, track span/clearance/controller
  agreement, drive/passive arrangement, mass/inertia, changed support geometry,
  rotated/translated collision primitives and invalid spawn input.
- Updated tracked_model.md and linked this record from dev_roadmap.md.

Fresh post-change unit result: **108 passed, 11 expected lifecycle skips**, exit 0.
Gazebo URDF-to-SDF expansion and `gz sdf -k` both pass for sensors disabled and
both sensors enabled. Existing sensor `gz_frame_id` extension warnings remain;
no schema failure. Three-package post-change build passes. Full colcon and live
checks are in progress; do not call runtime accepted until results are appended.

The pre-change rich smoke capture passed functional checks and shutdown;
artifacts are retained as baseline-integrated/ (no perception running).

### Revised Component A plan after geometry update

Keep the previously proposed files, data contracts and Gate A tests. Revisions:

1. Use the corrected expanded model as authority: full body, both decorative
   tread envelopes, collision rollers, hubs/markers and sensor mounting pieces.
   D must share that geometry basis. Collision-only masking misses visual belts;
   a body-only box or circular blind region is insufficient. Keep exclusion
   volumes finite and minimal; proposed 1 mm padding still requires A review.
2. Moving roller visuals follow actual link TF at acquisition time. Static
   chassis/track/mount geometry follows its real fixed chain. Sensor mount changes
   must propagate through the existing config/model/TF without copied transforms.
3. New nominal level ground-to-LiDAR-center height is 0.135 m (0.0525 m support
   offset plus 0.0825 m body-relative sensor height). This is simulation geometry,
   not hardware calibration or B acceptance. B's future support plane derives
   independently from contact geometry, not from LiDAR mounting height.
4. Repeat raw-hit retention and adjacent-obstacle tests using this geometry;
   earlier sensor/perception measurements from old geometry cannot establish the
   new detection envelope. With the unchanged 11-ring +/-45 degree scan, the
   first downward ring is 9 degrees: its ideal level-ground intersection is
   approximately 0.852 m from the sensor. Horizontal rays are about 135 mm above
   level ground. This analytic observation warns of sparse sampling of short
   objects beyond that distance; it is not a measured detection limit. Capture
   actual raw hits at A/F, preserve misses, and seek review before scan changes.
5. Existing provisional 10 mm chassis clearance and future provisional 15 mm
   traversability threshold are not a validated mechanical capability pair.
   Do not adjust either from simulation detection experiments.
6. Run A only after lead review of this revised plan and geometry checkpoint;
   do not begin B-F or tune localization. Maintain standard raw cloud origin,
   timestamp/source association, bounded sensor QoS and missing-TF behavior.


### Post-change full regression result

`colcon build --base-paths src --executor sequential --symlink-install
--cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS`:
3 packages finished, exit 0 (0.57 wall seconds; incremental build).

`colcon test --base-paths src --executor sequential --return-code-on-test-failure`
and `colcon test-result --verbose`: **66 tests, 0 errors, 0 failures, 0 skips**,
exit 0; 125.95 wall seconds. Both pre-change and post-change full suites passed.
This fresh result does not diagnose the historical intermittent C&C failure.

The existing host display setup initially failed because its stored display
cookie was stale; the sandboxed refresh could not lock the host authority file.
The existing `bash Rover/scripts/environment/prepare_display.sh` succeeded with
approved host access. It refreshed only the ignored project display credential;
no cookie contents were printed and no source display configuration changed.


### Paired short smoke characterization (no perception)

Environment: ARM64 development VM/container; ROS Jazzy; Gazebo 8.15.0;
ros_gz_bridge 1.0.25; controller_manager 4.50.0; gz_ros2_control 1.2.20.
These are the existing image's installed versions; no packages were changed.
Gazebo is provided by ros-jazzy-gz-sim-vendor (0.0.13), not standalone gz-sim8
Debian packages. The unsuccessful standalone package-name query is retained.

Both rich-scene smoke runs use seed 42, existing scripted C&C, source sensors,
unchanged localization settings and test-only truth. They ran sequentially.

| Quantity | Before geometry edit | Updated geometry |
| --- | ---: | ---: |
| Functional scenario and shutdown | PASS | PASS |
| Final native body height | 0.027499994 m | 0.052499996 m |
| Raw LiDAR receipts | 221 | 214 |
| Observed LiDAR acquisition rate | 11.0011 Hz | 11.0009 Hz |
| Raw IMU receipts | 2,010 | 1,916 |
| Whole observed IMU acquisition rate | 100.010 Hz | 98.518 Hz |
| Maximum observed IMU acquisition gap | 0.010 s | 0.300 s |
| Canonical odometry acquisition rate | 11.0001 Hz | 11.0001 Hz |
| Exact canonical odom/body-TF matches | 198 | 187 |
| Duplicate body TF stamps | 0 | 0 |
| Wheel acquisition rate | 49.9847 Hz | 49.9974 Hz |
| Whole maximum wheel gap | 0.029 s | 0.358 s |
| Maximum wheel gap after motion starts | 0.023 s | 0.030 s |
| Canonical 3D position RMSE | 0.012302 m | 0.011988 m |
| Maximum canonical 3D position error | 0.028385 m | 0.038860 m |

Original full-run gaps and truth-bridge coverage remain in captures. The new
smoke's startup IMU/wheel gaps are not cropped or called a cadence pass. The
short comparison does not attribute timing to model geometry, prove complete
estimator input integration or establish accuracy acceptance. Different observed
run lengths/counts reflect startup/shutdown and wall-time C&C scheduling; compare
reported rates/actual trajectories, not raw totals as equal-duration delivery.
No localization repair or timing tuning is undertaken. Historical sparse/long
vertical drift and timing/delivery limitations remain unresolved.

Native body truth confirms the new 52.5 mm nominal support offset at rest. That
validates this model placement only, not Component B's complete fixed-plane gate,
physical clearance/climbing ability, Pi performance or mission readiness.

Reproduction (repository root, sourced Jazzy and normal Rover overlay):

```bash
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/perception/model-update/YOUR-NEW-SMOKE \
  --domain 211 --scenario smoke --scene rich --seed 42 --profile-resources
```

The output directory must be new. Saved command JSON, full logs, original native
truth, expanded URDF/SDF, receipts, resources and measurements are under each
run directory. The compact comparison is smoke-comparison.json. These ignored
artifacts are local evidence and are not included in a source-only clone.


### Graphical lifecycle suite: retained failure

After refreshing the display credential, the complete opt-in lifecycle suite
ran against the updated sources: **10 passed, 1 failed**, exit 1, 86.43 s.
Failure: `test_launch_lifecycle[early-cnc]`; the GUI did not terminate during
initialization and launch escalated to SIGKILL (GUI exit -9). Other lifecycle
cases passed, including repeated view startup, sustained sensing, normal C&C,
sensor bridge exit, sensors disabled and the other early shutdown cases.

This matches the documented intermittent early-GUI-shutdown symptom in
lidar_milestone1_validation.md, but the failed full run remains failed. Logs:
`lifecycle-tmp/test_launch_lifecycle_early_cn0/launch.log` and
`updated-lifecycle.log` under the model-update artifact directory. Test validity
checks and launch termination logic were not changed. A single bounded baseline
comparison uses an isolated `git archive HEAD Rover` copy; it cannot overwrite
the current model. Its result is recorded below when available.

Reproduction:

```bash
ROVER_LIDAR_RUNTIME_TESTS=1 python3 -m pytest -q \
  Rover/tests/sensors/test_lidar_lifecycle.py \
  --basetemp=Rover/artifacts/perception/YOUR-NEW-LIFECYCLE-TMP
```

Use a new basetemp path; pytest can remove an existing path's contents.


The bounded pre-change early-C&C comparison passed: **1 passed, 10 deselected**,
2.55 s. Its source is the isolated tracked `5d3c088` snapshot. One pass cannot
resolve an intermittent failure or prove geometry causality either way. The
same early-C&C forced-GUI-kill failure is independently documented in the
November 19 accepted limitation (lidar_milestone1_validation.md, final ordered
shutdown section). Keep the fresh full lifecycle suite failed; no repeated
attempt was used to replace it with a passing result.

In both smoke runs the maximum observed IMU acquisition gap after motion began
was 0.010 s; the new run's 0.300 s gap occurred before motion. Whole-run numbers
above remain authoritative. No pose freshness or receipt count establishes
per-measurement integration or mission accuracy.


### Final motion integration and disposition

The updated rich-scene `maneuvers` probe passed functional checks and clean child
shutdown, exit 0, 43.40 wall seconds. It covers forward/reverse, positive/negative
turns and combined translation/rotation. Native truth travel was
1.736815 m; canonical 3D position RMSE was
0.010239 m. There were
377 exact body odometry/TF pose-and-stamp matches and
0 duplicate body stamps. Original per-segment
motion, sensor receipt counts, coverage and timing remain in updated-maneuvers/;
compact results are in maneuvers-summary.json. This is short functional
characterization, not mission/localization acceptance.

```bash
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/perception/model-update/YOUR-NEW-MANEUVERS \
  --domain 212 --scenario maneuvers --scene rich --seed 42 --profile-resources
```

Geometry and dependent configuration changes are complete for review. All
geometry-specific automated checks, three-package builds, 66-test colcon runs,
108-test updated unit suite, SDF checks and headless integration scenarios pass.
The complete graphical lifecycle run remains **10 passed / 1 failed** with the
retained early-C&C startup-shutdown limitation. No test was weakened, no failed
recording was replaced, and no intermittent-failure root cause is claimed.

Long-duration localization, hardware/Pi feasibility, physical clearance and
climbing capability, final track CAD, contact-area units/meaning, actual GUI
appearance, detection envelope and all A-F acceptance gates remain outstanding.
No perception implementation, scan-pattern/rate change, estimator tuning, new
system dependency, autonomy, commit, push, merge or PR was performed.

### Restart checklist after geometry prerequisite (history)

1. Read this current checkpoint, the lead's geometry authorization, revised A
   plan and complete original handoff. The lead has authorized the geometry
   prerequisite, not yet Component A implementation. Preserve the per-component
   review gates. Do not restart localization investigations.
2. Run `git status --short`; current work is uncommitted on main. Inspect the
   modified model/config/launch/test/docs files and new test_rover_geometry.py.
   Preserve unrelated future edits. No sub-agent delegation was authorized.
3. Recheck the existing development container state. Use the normal sourced
   Jazzy/Rover overlay, never historical experimental overlays. Do not rebuild
   images/install dependencies unless newly needed and authorized.
4. Evidence is ignored under Rover/artifacts/perception/model-update/:
   baseline-*/updated-* command JSON/logs; original captures; geometry-validation;
   smoke-comparison; maneuver summary; lifecycle-tmp failure log; isolated
   prechange-source snapshot and prechange-early-cnc diagnostic. Retain these.
5. The known early GUI issue is documented, not fixed. The revised A proposal
   includes full visual-plus-collision geometry and proposed 1 mm padding; seek
   A plan review before implementation. Contact area ~4,000 remains unresolved.
6. If nearing context exhaustion during later work, stop and append a dated
   handoff with actual changes, test results, active processes, pending user
   decisions and exact next action. Never silently continue through a gate.


### Final environment and process state

Validation is finished. The final process check found no simulator, control,
localization or VS Code server processes in the test container. Container
7568f46f9e2f was returned to its original **stopped** state with `docker stop`;
its image, source, configuration and volumes were preserved. No test processes
or user decisions are pending for this geometry prerequisite. The next action
is lead review of the geometry checkpoint and revised Component A plan.

`git diff --check`, syntax parsing of changed Python files and exact preservation
of the original supplied handoff passed. The ignored source-manifest.json records
SHA256 values for all 13 changed/new files. No changes were committed.


## Component A authorized — implementation in progress

The lead reviewed the presented revised plan and replied **"go"**. This authorizes
Component A only, including proposed 0.05-10 m range, depth-one best-effort input,
finite full-model self-mask with configurable 1 mm padding and optional debug
outputs. Implement A, validate and report, then stop before B. Preserve the prior
uncommitted geometry work and accepted GUI/localization limitations.

Implementation/testing evidence will be saved under the ignored
Rover/artifacts/perception/component-a/ directory. No delegated agents are used.


## Component A final restart handoff

A is implemented and its report is ready for lead review. See the report linked
at the top. New files are under Rover/src/rover_perception, config/perception,
launch/perception, tests/perception and docs/rover_docs/perception_component_a_report.md.
Preexisting uncommitted model/config/launch/test changes are the authorized
geometry prerequisite; preserve them. No sub-agents, commits, pushes or PRs.

Ignored evidence: Rover/artifacts/perception/component-a/. Preserve the failed
build/test attempts, corrected harness results, final package/workspace logs,
Python regression, all three live run folders, original raw/filtered CDR files
and scan-results.json. Stock/changed-mount maneuver runs preceded the final
post-processing epoch check; final-binary smoke and full regressions cover the
final code. No failed recording was replaced by a passing interval.

Start a continuation by reading the current checkpoint and A report, checking
git status, then responding to the lead's next direction. Do not repeat geometry
migration, reopen localization tuning, run broad sweeps or advance to B by
inference. Actual outstanding review items are TF/timestamp rejections, observed
callback gaps, timing outliers and provisional processing settings; sensor
sampling/detection, mechanical capability and Pi acceptance remain deferred.


A validation is finished. Full colcon: 88 reported tests, zero failures. Separate
Python suite: 114 passed, 11 opt-in GUI skips. Live functional checks passed with
all rejections/gaps/outliers retained; review the A report before accepting this
checkpoint. No test processes or tool sessions remain active. The container is
stopped again. Original handoff text and all 12 earlier geometry-prerequisite
file fingerprints are preserved; only this running handoff was intentionally
updated. All work remains uncommitted. **STOP before Component B; await lead review.**


## Component B authorization — December 16, 2026

Lead: "report is way too verbose. You can keep the existing one but for future
ones cut it down to only essential things or flags to know/main takeaways.
proceed with the next component"

This supersedes the historical stop-before-B checkpoint above. B is authorized;
C-F still require review. Keep subsequent reports concise.


## Component B restart checkpoint — December 16, 2026

Read the short B report first. The lead's request for concise reports applies to
future components; A's report remains unchanged. B is implemented; C-F are not.

Implementation: `Rover/launch/perception/ground_geometry.py` selects the four named
roller collision cylinders, follows nominal model transforms and verifies
coplanarity, spin-invariant contact and absence of lower collisions. Unsupported
support changes fail rather than introduce a manual offset. Launch supplies the
model-derived height; `ground_reference.hpp/.cpp` exposes normalized upward `n`,
`d`, body frame, original acquisition context, validity and `signed_height()`.
`Scan.ground` is assigned only after A's scan/time checks pass. Optional existing
scan stats expose coefficients and height extrema; this is not E's health API.

Validation: existing full-workspace build/test and Python regression passed.
`ground_sim_audit.py` adds native scene-pose offline scoring to the existing live
probe via `--check-ground`. Stationary/straight/turn support checks and command/TF
ownership pass for stock and changed mount. `verify_ground_tilt_sim.py` uses an
isolated world: level/contact variants settle under physics; tilted bodies are
held static to isolate the assumption. It uses stock scan resolution, direct
URDF body-to-sensor transforms, native pose within 50 ms (observed 2 ms), settled
height checks, complete retained cloud payloads and unfiltered floor residuals.
No truth stream enters perception, localization or canonical TF.

Evidence: ignored `Rover/artifacts/perception/component-b/`: workspace/package
logs; Python regression; `maneuvers/` and `changed-mount/` raw/filtered CDR, per-scan
results and native scene poses; `tilt-reviewed/` native protobuf clouds, poses,
URDF/SDF/world and measurements. Earlier `tilt/` decoder failure and `tilt-final/`
failed 2 mm ray assumption remain; `tilt-stock/` is the intermediate complete
characterization. These are characterization artifacts, not detection acceptance.
The unresolved native floor residuals (up to 73 mm in tilted/changed-mount
fixtures) must be considered before C's 5/15 mm provisional thresholds. Do not
silently compensate, change sensor resolution, or tune localization.

Reproduce in container 7568f46f9e2f, from `/workspaces/Payload26_27/Rover`, after
sourcing `/opt/ros/jazzy/setup.bash` and `install/local_setup.bash`:

```bash
colcon build --base-paths src --executor sequential
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
python3 tests/perception/verify_preprocessing_sim.py --check-ground --scenario maneuvers --output artifacts/perception/b-new-drive
python3 tests/perception/verify_preprocessing_sim.py --check-ground --changed-mount --output artifacts/perception/b-new-mount
python3 tests/perception/verify_ground_tilt_sim.py --output artifacts/perception/b-new-tilt
```

Use new output directories; probes reject existing ones. Run Gazebo probes
serially. The separate Python regression follows A's documented command plus
`Rover/tests/perception/test_ground_geometry.py`. C requires explicit approval.

Final B state: final package rebuild/tests pass; full result remains 113 tests,
zero failures. No test processes remain (`final-process-check.json` is empty).
The existing container is stopped again. A report and geometry prerequisite
fingerprints are unchanged; the original supplied handoff remains verbatim.
All work is uncommitted. **Stop before C for lead review.**


## Flag investigation checkpoint — December 16, 2026

Lead authorized "investigate" after the B flag explanation. Read
`perception_component_b_investigation.md` for the concise findings. Current HEAD
is c202bf8 (the lead committed A/B since the earlier checkpoint). No C work,
localization tuning, default sensor change or default TF-rate change was made.

Confirmed native ray error: installed gz-rendering 8.3.0 uses nearest sampling
from 128-pixel cube faces at stock 180×11 output. `analyze_ground_rays.py` models
the cube pixels and compares all retained floor rays against the known floor.
Baseline pixel-prediction p95 vertical mismatch is below 0.003 mm across the seven
cases; rare boundary/physics differences remain. Test-only 1440×11 output uses
512-pixel faces, improves level max to 1.6 mm, but changed-mount max is 18.4 mm.
No runtime point correction or high-resolution default was adopted.

Confirmed TF bottleneck: RSP actually reports publish_frequency=20 Hz. Traced
fresh wheel TF commonly arrives 51–66 ms after scan receipt; a longer outlier
also exists. Probe-only `--rsp-publish-hz 100` changes the temporary RSP instance
through its parameter service, records before/after rates, and ends with launch.
Both candidate runs retain only the first acquisition's missing-history TF
rejection. Startup/history and clock-age checks are preserved. The source launch
still uses its original implicit 20 Hz default; do not describe it as fixed.

Node changes are optional debug telemetry: per-frame TF waits/failing source,
latest available TF lag for diagnostics only, scan ages, filter/publication
phases, previous diagnostic-publication duration and previous callback duration
through publication. Latest TF is never used to process a scan. The older
processing_ms omits stats publication; original 384 ms cause remains unproven.
New traces did not reproduce it (new complete-callback max about 165 ms).
Timestamp rejects include negative arrival ages down to -328 ms and a separate
ROS-clock catch-up during processing. Clock/scan skew and rare stalls remain open;
no safety time limits were relaxed. Original missing callback counters confirm
four stock and three changed-mount internal scan omissions; preserve these data.

Tracked test utilities: `analyze_ground_rays.py`,
`analyze_preprocessing_timing.py`; existing live probe adds `--trace-timing` and
`--rsp-publish-hz`; isolated tilt probe adds `--horizontal-samples` and `--cases`.
These are test-only controls. All captured source configs/URDF/SDF/protobuf/CDR,
receipt traces, phase metrics and failed/previous recordings remain under ignored
`Rover/artifacts/perception/investigation/`. `run-summary.json` indexes five live
runs. `preinvestigation/` records the original node source and starting revision.

Reproduce from Rover in the sourced existing ROS container, using NEW folders:

```bash
python3 tests/perception/analyze_ground_rays.py artifacts/perception/component-b/tilt-reviewed
python3 tests/perception/verify_ground_tilt_sim.py --horizontal-samples 1440 --cases level pitch_05 changed_mount --output artifacts/perception/new-cube512
python3 tests/perception/verify_preprocessing_sim.py --check-ground --trace-timing --scenario maneuvers --output artifacts/perception/new-trace
python3 tests/perception/verify_preprocessing_sim.py --check-ground --trace-timing --rsp-publish-hz 100 --scenario maneuvers --output artifacts/perception/new-rsp100
python3 tests/perception/analyze_preprocessing_timing.py artifacts/perception/new-rsp100
```

Run Gazebo probes serially. Perception build and scoped regression pass (47
reported tests, no failures); optional diagnostics did not require a broad GUI
rerun. Next lead decisions: whether to adopt the tested 100 Hz simulation TF
setting, and which sensor sampling/accuracy strategy to evaluate before C.
Do not silently compensate real tilt or alter C's thresholds to hide errors.

Sampling flag for C: stock 11 vertical beams span +/-45 degrees (9-degree
spacing). Retained level-fixture floor points extend only about 0.95 m from the
body; the ideal nearest downward beam intersects ground about 0.85 m from the
sensor. Increasing horizontal samples improves cube precision but leaves those
vertical directions unchanged. Do not infer 5 m pebble visibility from this test.

Investigation is finished at this checkpoint. No ROS/Gazebo test processes
remain; container 7568f46f9e2f is stopped again. `preserved-defaults.json` verifies
seven model/default/A-report files match HEAD; the original full design text
remains exact. Investigation code/docs are uncommitted. Stop before C.


## Near-field priority and revised B follow-up — December 16, 2026

Latest lead direction (verbatim):

> sure you can revisit but at 5m we don't really care if there is much error, they will continue to be corrected as the rover moves closer to the object. We really only care about within 1m for the rover to stay safe

This supersedes a requirement for millimetre-level ground/pebble accuracy at 5 m.
Keep distant observations for early awareness; prioritize near-field acceptance
within 1 m. Preserve the original design as history. No runtime processing range
was truncated, confidence scheme selected, or clearing policy relaxed.

Re-scoring existing native captures (one retained scan per fixture case): stock
near-field floor residual maxima are 5.9 mm level, 8.0 mm changed mount, and
about 6.5 mm under held tilt. The fixed body-plane signed-height error reaches
21.9 mm under 1-degree tilt within 1 m. Higher-resolution control gives native
near-field maxima 1.6 mm level, 1.7 mm at 0.5-degree pitch, 2.2 mm changed mount;
its fixed-plane error still reaches 9.0 mm at 0.5-degree pitch. This supports a
near-field benchmark, not obstacle-detection acceptance or automatic compensation.

The diagnostic band is horizontal radius <=1 m from base_link, retaining the
original floor-ray selection of sensor-relative range >0.3 m and <10 m. It does
not cover the innermost region, prove angular obstacle coverage, or measure
clearance from the footprint. Final near-field tests should report footprint
clearance and sensor distance separately, including near-body blind spots.

Revised order: apply/validate the tested 100 Hz wheel-TF candidate; benchmark
known ground and small blocks at 0.25, 0.5 and 1 m, level and held pitch/roll;
check accuracy, enough support points, moving approach, latency and blind spots.
Resolve ground-reference/orientation handling where near-field evidence warrants
it, then revisit C. The 5/15 mm mechanical placeholders remain provisional.
Distant error alone does not require compensation or delay C. Fresh observations
must demonstrate correction on approach; missing returns cannot clear previously
occupied space. Overall safe operation also needs stopping margin/freshness,
beyond B's plane construction. No autonomy/stopping controller is introduced.

The offline analyzer now supports a reproducible diagnostic range band:

```bash
python3 tests/perception/analyze_ground_rays.py artifacts/perception/component-b/tilt-reviewed --body-radius-max 1 --output artifacts/perception/investigation/near-field-pixel-audit.json
python3 tests/perception/analyze_ground_rays.py artifacts/perception/investigation/cube512 --body-radius-max 1 --output artifacts/perception/investigation/near-field-cube512-audit.json
```

Evidence is ignored under the existing investigation folder, also including
`near-field-reassessment.json` from an independent calculation. The tracked
analyzer agrees with that rescore; its unchanged full-range metrics were checked
against the previous audit. No new Gazebo run or runtime/default change was
made for this scope revision. C remains unstarted; keep future reports concise.

Near-field reanalysis is complete; container 7568f46f9e2f is stopped again.
Original supplied text remains verbatim. Next work is the revised B follow-up.


## Component C implementation/restart checkpoint — December 16, 2026

Latest authorization: "thats fine move on unless there's a major blocker".
This superseded the historical stop-before-C gate; the near-field priority and
accepted B limitations were preserved. Implementation proceeded through C,
then stopped on a demonstrated near-field simulated-sensor coverage blocker.

Read the short C report for the essential results. Interfaces live in
`classification.hpp/.cpp`: labels Unknown/Ground/Traversable/Unconfirmed/Obstacle,
original header/origin, distinct support counts and counters. Comparisons are
H<-G unknown, [-G,G] ground, (G,T] traversable, H>T candidate. Candidates count
unique exact body-coordinate positions in a same-scan 3D radius, including self
once; a spatial hash checks 27 neighboring cells. Radius is inclusive, no
transitive clustering, ground support or temporal accumulation. Defaults: G=.005,
T=.015, minimum=2, radius=.04 m (experimental, ~35 mm beam spacing at 1 m).
No thresholds were swept and no single-hit confirmation mode was introduced.

The node classifies after A/B, then rechecks acquisition freshness before output.
Invalid/stale input emits no observation clouds. Valid empty/self-only scans
produce valid empty categories without claiming space is free. Original sensor
header/frame and full raw records survive extraction; B's sensor origin remains
available. Optional `publish_categories` adds ground/traversable/unconfirmed/
unknown PointCloud2 topics. `/perception/obstacle_points` publishes confirmed
records; `/perception/clearing_points` publishes zero rays because C's height
labels cannot qualify 2D column clearing. D must resolve pass-over/occlusion.
Existing scan stats include C counts and classification/publication timings;
this is not E's periodic health contract.

`view_rover_launch.py` now explicitly sets RSP publish_frequency=100 Hz, adopting
the earlier tested timing fix. No sensor pattern, geometry, IMU, Point-LIO,
clock limits, orientation compensation or command path was changed. Source
gateway and canonical odometry ownership remain validated in the live probes.

Tests: nine new C++ cases cover exact threshold/radius boundaries, negatives,
duplicates, 3D/local support, grid-vs-independent-brute-force behavior, invalid
configuration/context, empty scans and original-record extraction. Existing ROS
contract tests now verify all category payloads, changed mount, stale/missing TF,
invalid/no-valid-return suppression, valid self-only and classifier config errors.
Full colcon: 126 reported tests, no failures (includes wrappers). Separate Python
regression: 131 passed, 11 expected opt-in GUI skips. No new GUI/Pi acceptance.

Controlled tests reuse the existing launch-owned temporary world via an opt-in
hook in `tests/localization/fixtures/headless-bin/gz`. `perception_scenarios.py`
adds six known boxes; default worlds/localization probes are unchanged unless
PERCEPTION_NEARFIELD_PHASE_DEG is set. `classification_sim_audit.py` verifies
payload/category partition and heights, geometric target matches, no unmatched
near-field confirmed points in this fixture, and diagnostic 2/4 cm radii and
2/3 support counts. It also computes nominal and nearest-cube-pixel ray/box
intersections before the floor. The three missed target cases have zero such
intersections in both phases. Body stationary/level pose is test-truth-audited.

Two independent angular placements (0 and 1 degree) each detect 3/6 target
placements; repeated scans are only stability observations. Both miss the
80×80 mm target at body-center distance 1 m, 40×80 mm at .5 m, and 20×30 mm at
.25 m. All are inside 1 m clearance from the rover as well. This is a major
simulation coverage blocker to near-field safety claims; changing classifier
thresholds or support does not manufacture measurements. Do not silently adopt
single-hit marking, label missed hazards free, or move to D as an accepted sensor.
The existing eleven vertical rays are a simulation approximation, not verified
physical Unitree L1 behavior. Next work should review/benchmark vertical scan
coverage and computation under the 1 m priority, keeping mechanical thresholds
fixed. Real motion/tilt and stopping/safety acceptance remain later gates.

Ignored evidence: `Rover/artifacts/perception/component-c/`: build/test logs,
`nearfield-phase0-final/` (146 complete partitions), `nearfield-phase1/` (134),
full original raw/filtered/category CDR, per-scan results, commands, native scene
poses, original target reports and additive `classification-reanalysis.json`.
The earlier `nearfield-phase0/` failed only because the test oracle omitted the
end of an all-zero-command interval; it and its recordings are preserved. That
oracle was fixed and the stationary test rerun. Both final launches shut down
cleanly. Max measured classification time 5.3 ms; max measured pre-stats callback
99.5 ms, with debug streams enabled. One startup TF/history rejection per run
remains; no lossless-throughput or real-time guarantee is claimed.

Reproduce in the sourced ROS container from Rover, using NEW output folders:

```bash
colcon build --base-paths src --executor sequential
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
python3 tests/perception/verify_preprocessing_sim.py --scenario stationary --nearfield-phase-deg 0 --domain 222 --output artifacts/perception/c-new-phase0
python3 tests/perception/verify_preprocessing_sim.py --scenario stationary --nearfield-phase-deg 1 --domain 223 --output artifacts/perception/c-new-phase1
python3 tests/perception/classification_sim_audit.py artifacts/perception/c-new-phase0 --phase-deg 0
```

Run Gazebo probes serially. Offline reanalysis adds a report without replacing
original measurements. The separate Python regression uses the same established
A/B command; full commands/results are retained in component-c logs. No commit,
push, merge or deployment was performed. Future reports should stay concise.

Final cleanup: no test runtime processes remained; container `7568f46f9e2f`
was restored to its original stopped state. Component C is a reviewable checkpoint,
not near-field safety acceptance. Resume with the sampling blocker above; do not
start D until it is addressed. Original attachment remains verbatim exactly once;
Component A report is unchanged.


## Moving approach restart record — December 16, 2026

Requested experiment only; no production sensing or classification tuning.
The target is a static 80×80×80 mm cube, matching C's missed 80 mm case, placed
straight ahead at world X=1.6525 m. The 225 mm centered chassis starts at X=0:
front-to-near-face clearance is 1.5 m. Normal gateway requests of 0.1 m/s drive
one meter, followed by a stop. Actual native pose independently verifies start
within 2 cm of 1.5 m and settled end within 2 cm of 0.5 m. Ground truth stays
outside runtime perception, localization and motion control.

Two full bounded approaches:

| Evidence folder | Start/end clearance | First raw target match | First confirmed | Within-1-m initial misses | Misses after confirmation |
| --- | --- | --- | --- | --- | --- |
| `approach/run-2/` | 1.500 / 0.502 m | 0.774 m | 0.710 m | 31 ticks, 2.818 s | 0 |
| `approach/sim-clock-2/` | 1.500 / 0.495 m | 0.778 m | 0.714 m | 31 ticks, 2.818 s | 0 |

Both have 113 approach ticks, every one with raw and obstacle output observed
and reason `ok`. Empty obstacle clouds count as non-detections. Raw target
matches are initially classified traversable because the beam strikes low on
the block; confirmation follows when heights exceed the existing 15 mm
threshold. No per-frame accumulation or invented obstacle memory was added.
Repeated scans/runs of this one bearing/block are not broad safety coverage.
The earlier 1 m stationary miss remains true; motion eventually changes beam
intersection height. Required detection/stopping margin is unresolved, so no
D progression or safety acceptance is implied by this experiment.

Test-only changes:

- `perception_scenarios.py` adds one approach block only through the existing
  opt-in headless fixture. Its world is copied to `approach-world.sdf` before
  the launch-owned temporary world is removed. Source worlds are untouched.
- `verify_preprocessing_sim.py --scenario approach` records the existing raw,
  filtered and category CDR, stats, commands and offline native poses. A ROS
  launch prefix, filtered to `command_source`, invokes
  `sim_clock_command_source.py`. It reuses the original source and gateway,
  changing only script elapsed time to the ROS simulation clock. No pose input.
  Steady request refresh, header stamps, gateway ramp/timeout limits remain.
  Completion is detected from the wrapper's explicit log marker. Other
  scenarios retain their original source/timing and strict pairing checks.
- For approach captures, incomplete best-effort observer sets are listed in
  measurements rather than aborting before target scoring. Integrity checks
  apply only to complete category sets and explicitly count exclusions; the
  target continuity audit consumes ALL approach raw/obstacle observations.
- `approach_sim_audit.py` checks the actual fixture dimensions and world,
  interpolates original scan acquisition poses (linear position/Slerp rotation),
  transforms original points into world coordinates, and matches the block
  volume expanded 5 mm with world Z above 5 mm. This is target-region matching,
  not simulator object-ID truth. Nonfinite points are excluded from matching.
  Every moving scan is retained in `approach-timeline.json`, including failed
  processing or missing output; gaps in raw receipt create explicitly unknown,
  conservative missed ticks. Raw and confirmed continuity are separate. Miss
  duration includes one observed scan period, nominally 91 ms. Per-distance
  bins, first confirmation, initial and post-acquisition miss runs are saved.

All attempts remain under ignored `Rover/artifacts/perception/component-c/approach/`:
`run-1/` stopped at 0.536 m; after a duration adjustment `run-2/` reached 0.502 m.
`run-3/` and `run-4/` stopped early at 0.618 / 0.568 m as Gazebo slowed while
the existing source used wall time. They fail the endpoint gate and are not
counted as complete approaches. This motivated the test-only clock wrapper,
not a production command-source change. `sim-clock-1/` reached 0.501 m but the
original strict observer pairing failed on a late debug-stat/category gap at
22.182 s, after motion ended (~17.5 s). Its original failure and clouds remain;
the launch world was not retained, so no full replay acceptance is claimed.
`sim-clock-2/` passes recording, endpoint and clean-shutdown gates; its startup/
post-approach rejected and incomplete observer stamps remain in measurements.
They do not overlap the 113 approach ticks. Do not rewrite those failed results
or describe all six captures as passes.

Validation: controlled initial/isolated/trailing/empty miss-run checks and a
clock-sequencing control with unrelated wall time passed (`audit-controls.log`).
Model/ground pytest regression: 23 passed. Both complete runs were independently
rescored from original retained CDR, native poses, command stamps and saved
world using the CLI below (`approach-reanalysis.json`); agreement was exact.
Production implementation was not changed, so the earlier C build/workspace
regression remains historical evidence, not a newly rerun 126-test suite.

Reproduce serially in the sourced ROS container from Rover, choosing NEW folders:

```bash
python3 tests/perception/verify_preprocessing_sim.py --scenario approach --domain 229 --output artifacts/perception/approach-new
python3 tests/perception/approach_sim_audit.py artifacts/perception/approach-new
python3 -m pytest -q tests/perception/test_model_geometry.py tests/perception/test_ground_geometry.py
```

CLI replay adds `approach-reanalysis.json`, preserving original measurements
and `approach-summary.json`. Main valid folders are `approach/run-2/` and
`approach/sim-clock-2/`; the first uses the earlier wall-time source but achieved
the requested physical endpoints. Future reproduction uses simulation-clock
sequencing. No hardware, alternate rock sizes/bearings, slope, speed, obstacle
memory or stopping-policy acceptance is supplied by these two complete drives.

Approach cleanup: all test launches exited cleanly with no surviving children;
container `7568f46f9e2f` was restored to its original stopped state. Final source
and result fingerprints are in `approach/source-manifest.json` (ignored).


## Component D restart record — December 16, 2026

D follows the explicit latest progression request; older stop-before-D notes
above are historical. Previous late acquisition (~0.71 m) remains a limitation,
not newly accepted stopping safety. Component E has not started.

Implementation and configuration:

- `Rover/launch/perception/terrain_sim.launch.py` opt-in includes the existing
  A–C/localization/C&C simulation plus `costmap.launch.py`. Existing launchers
  remain separate; no velocity publisher, navigation server, static map,
  map→odom dependency or runtime truth input was added.
- The supported Jazzy costmap was inspected at installed Nav2 **1.3.14**;
  rclcpp **28.1.22**. `costmap.launch.py` starts a lifecycle-managed stock
  Costmap2DROS host at `/local_costmap/local_costmap`, publishing the standard
  `/local_costmap/costmap` OccupancyGrid, and a minimal Nav2 lifecycle manager.
  Manager autostarts, bond timeout is zero; passive health/recovery is deferred
  to E. This does not supply continuous sensor freshness assurance.
- `cpp/local_costmap.cpp` is a minimal host, not a new costmap implementation.
  Both stock standalone shutdown and a simple lifecycle-only wrapper crashed
  with exit -11. GDB identified `rclcpp::CallbackGroup::~CallbackGroup()` during
  Costmap2DROS destruction. The final host handles INT/TERM, completes
  deactivate/cleanup while ROS is alive, explicitly removes/releases Nav2's
  protected callback group before releasing its executor, then destroys the
  node and shuts ROS down. Both managed and direct lifecycle tests plus Gazebo
  now shut down cleanly. Revalidate this ownership workaround on dependency
  upgrades; no installed dependency source/binary was patched.
- `footprint_geometry.py` consumes A's exact `model_geometry.py` primitives and
  shared URDF transform convention. Fixed primitive XY bounds plus full
  continuous-joint sweeps form a conservative convex hull. Multi-moving-joint
  sweeps are rejected. Current 12-vertex unpadded hull spans 225×130.2 mm and
  includes tracks, mounts and marker overhang; no copied operational footprint.
  Independent primitive surface samples at 19 wheel angles, changed mounting
  and track positions validate containment/adaptation.
- `config/perception/costmap.yaml`: rolling 12×12 m (600²), resolution .02 m,
  odom global/base_link robot, unknown initially, update/publish requested
  10/5 Hz, footprint padding .01 m, obstacle + inflation plugins only.
  Inflation radius .20 m, provisional scaling 10; occupied evidence inflates
  into adjacent unknown, unknown is not itself an inflation source. Padding
  and inflation are not accepted hardware safety margins.
- Distinct original sensor-frame marking and clearing topics are configured
  with `sensor_frame=lidar_link`. Both source and layer absolute odom-Z filters
  are broadened to ±1e6 m so C's plane-qualified points are not reclipped by
  normal odom Z drift. Synthetic ±5 m checks pass.
- Source ranges derive from A's 10 m processing cap, with two cells (.04 m)
  discretization slack for Nav2; raytrace minimum derives from the sensor .05 m.
  Mark minimum is zero because C already applies the 3-D sensor-relative gate.
  Window clips observations outside ~6 m cardinal extent; this does not expand
  sensing range. A 7 m map experiment still needs a larger window/benchmark.
- `observation_persistence=.3` seconds is deliberately POSITIVE and bounded by
  A's max acquisition age. In inspected Nav2, zero means keep the last cloud
  indefinitely; it does not mean no retention. Positive age-based expiry
  prevents stale re-marking after rolling eviction/return. Existing occupied
  grid cells persist without observations. `expected_update_rate=.3` is an
  expected interval in seconds despite its parameter name; stock stale-buffer
  warnings and map publication are not E's health contract. Clock-reset/epoch
  recovery has not been accepted; a republished map is not fresh sensing.
- Launch validates frame/range/source roles, finite positive grid/rate/inflation
  settings, a prototype four-million-cell budget, positive bounded buffering,
  and rejects enabling clearing/footprint clearing or unrelated layer lists.
  C's unsupported/unknown categories remain optional separate clouds; D does
  not invent a new graded uncertainty layer or movement policy.

Clearing gate and validation:

`test_costmap_ros.py` directly exercises the installed Nav2 implementation and
final host. Initial map is wholly unknown. Tests cover marking, graded
inflation, retained obstacles across empty observations (missing/occluded or
removed target), high-ray immunity with clearing disabled, stationary odom
coordinates under translation/rotation, new rotated observations, ±5 m drift,
no footprint erasure, rolling eviction and return without stale resurrection,
delayed observation purge, fresh reobservation and no velocity publishers.

A separately labelled UNSAFE test-only configuration bypasses the production
launch guard and enables stock projected clearing. With both source buffers
current, a ray from sensor Z=.0825 m toward a point at Z=1 m clears a 30 mm
obstacle at X≈1 m despite passing above it. The test PASSES by proving this
failure mode, not by accepting clearing. Earlier control mistakenly let the
marking source become stale; Nav2's short-circuit current check then skipped
clearing, so that failed diagnostic was corrected and retained. A clear ray
must not be justified solely by its ground/high endpoint label.

The prototype deliberately retains obstacles with clearing and footprint
clearing disabled, as the original plan permits. It supplies NO free-space
claims. Physical removal/valid visibility-based clearing remains unresolved;
there was no Gazebo removal or occlusion acceptance run. Do not silently enable
stock rays, adopt voxel clearing or a custom layer, or claim the clearing gate
passed. Revisit qualification/voxel choice with the lead if extending clearing.

Live A–D evidence: ignored `Rover/artifacts/perception/component-d/approach-live-1/`.
Uses the existing 80 mm block and test-only simulation-clock approach at .1 m/s.
Start/end front clearance ~1.500/.496 m. First confirmation .716 m, zero further
misses over the approach, with raw/obstacle outputs observed on all 113 motion
ticks. `CostmapAudit` retains full grid CDR and publication/update receipts;
checks recent marking using canonical acquisition TF and the model-derived
sensor extrinsic, not ground truth. 92/92 checked recent on-map cells match
lethal cells within a two-cell matching neighborhood. 71 maps and 213 update
observations; rolling center travel 1.02 m. Final map: 8 lethal, 396 inflated,
359596 unknown, zero free cells. These repeated cell observations are not
independent detection trials or a terrain accuracy metric.

Observed wall update intervals: median .09998 s, p95 .10126 s, max .10671 s.
Wall map publication: median .29993 s, p95 .30150 s, max .30221 s; sim median
.294 s. Hence ~10 Hz updates but only ~3.3 Hz publication, despite configured
5 Hz. The inspected Nav2 publish condition quantizes publication onto update
cycles using a strict simulation-time interval comparison. This is a measured
cadence flag, not a hard real-time, Pi, sensor-freshness or load-limit claim.
All live children exit cleanly; canonical odom and gateway publisher ownership
checks remain. No live rotation, alternate bearing/rock size, prolonged operation
or hardware acceptance is claimed; rotation/drift/persistence use ROS controls.

Evidence root also retains version-tagged primary source snapshots,
`contracts-1/` through `contracts-4/`, `shutdown-debug/` GDB backtrace, build and
workspace logs. Failures and shutdown crashes were kept; do not relabel them.
`contracts-4/` verifies both corrected map controls; full current package tests
are also run through colcon. `test_footprint_geometry.py` includes geometry and
rejection controls for unsafe clearing/source roles, unsupported plugins,
invalid ranges, buffering, inflation, frame, grid budget and rates.

Reproduce in the sourced ROS container from Rover; choose NEW artifact folders:

```bash
colcon build --base-paths src --executor sequential
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
ros2 launch launch/perception/terrain_sim.launch.py
python3 tests/perception/verify_preprocessing_sim.py --scenario approach --with-costmap --domain 230 --output artifacts/perception/d-new
python3 -m pytest -q tests/perception/test_footprint_geometry.py tests/perception/test_costmap_ros.py --basetemp artifacts/perception/d-contracts-new
```

Run live probes serially. The optional `--with-costmap` audit is test-only and
preserves the existing A–C probe modes. Production runtime depends on stock
Nav2 costmap/lifecycle packages already present in the devcontainer, not on
debug clouds, native-pose audits, scipy or test tools. scipy is a declared test
dependency; numpy is already a runtime dependency for geometry.

Primary implementation references (1.3.14, copies retained with license):
[obstacle layer](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/plugins/obstacle_layer.cpp),
[observation buffer](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/src/observation_buffer.cpp),
[costmap lifecycle/update loop](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_costmap_2d/src/costmap_2d_ros.cpp).

Final D verification: full four-package workspace build and regression passed.
After the final four configuration rejection cases, the complete perception
package was rerun; consolidated colcon result: **144 reported tests, zero errors,
failures or skips** (includes test wrappers). These are not 144 independent
Gazebo scenarios. Final logs: `workspace-build.log`, `workspace-tests.log`,
`perception-tests-final.log`, `workspace-results-final.log`. No test runtime
processes remained. Container `7568f46f9e2f` was restored to `exited`. No commit,
push or deployment was performed by this agent. Baseline HEAD at finish is
`e7f289d`; prior A–C/approach work was committed externally during this turn.
D remains uncommitted. Final source/evidence fingerprints: ignored
`Rover/artifacts/perception/component-d/source-manifest.json`. Stop before E.

## Component E implementation and review checkpoint — December 17, 2026

Authorization: the lead requested continuing perception development using the
fresh-agent handoff. E is implemented for review. **Stop before F.** This is a
component checkpoint, not continuous runtime, detection or stopping acceptance.
The final corrected mixed-motion smoke has an unresolved marking-audit failure;
the separate complete near-field approach passes its recording/map checks.

### Contract and implementation

- Standard `/diagnostics` has `perception/pipeline` (overall required contract)
  and `perception/costmap`. States: STARTING/HEALTHY/DEGRADED/UNAVAILABLE in a
  `state` key; DiagnosticStatus levels OK/WARN/ERROR. Startup waits are bounded
  by the same .300/.500 s liveness thresholds. Invalid scan rejection degrades
  immediately. Reports repeat at ~1 Hz and on state/reason transitions; unchanged
  faults do not generate per-scan warnings.
- Receipt/processing liveness uses steady time; acquisition/TF checks use ROS
  time. Main diagnostics include raw frame, original last-valid stamp/current
  age, point-validity ratio (or not_evaluated), nominal ground/classification
  flags and counts, latency and reject counters. Counts/flags describe the last
  attempted/valid scan; stage ages determine whether that evidence is current.
  The nominal plane still does not establish physical pitch/roll validity.
- `perception_health.hpp/.cpp` share the state/report logic. `perception_node.cpp`
  monitors raw receipt and successful processing and consumes internal map
  feedback. Increasing map counters, validated report time and preserved
  evidence ages are required; periodic publication alone cannot refresh health.
  A valid empty obstacle output can be healthy; all-invalid raw cannot.
- `local_costmap.cpp` hosts the unchanged stock Nav2 obstacle/inflation plugins.
  Clock dispatch, ingress validation, stock observation callbacks and actual
  layered updates run serially, avoiding a concurrent clock reset/update race.
  Nonblocking lifecycle activation permits diagnostics/shutdown with no clock
  or TF. Initial unknown publication is not an update and is not repeatedly
  stamped before initialization. D's callback-group destruction order remains.
- Public C topics stay unchanged. The host validates schema/frame/stamp,
  sensor-config range/finite points and acquisition-time global TF, then forwards
  original records/stamps on `/perception/costmap_input/{marking,clearing}`.
  A bounded 32-message queue waits within the existing acquisition-age budget;
  no point accumulation/classifier change. Internal publisher depth matches the
  queue so a delayed batch is not overwritten immediately by an empty result.
  These internal topics are not an external input API.
- `updates_total` counts completed `LayeredCostmap::updateMap` calls using a
  validated canonical localization pose. `observations_total` counts audited
  ingress batches associated with a current stock marking layer, after its
  initial ROS-time grace interval. These are **not per-cloud callback receipts**.
  TF lookup wait tolerance (.050 s) is distinct from E's acquisition/pose-age
  admission bound (`max_scan_age_sec`, .300 s default). This distinction is
  covered by a delayed-but-valid 150 ms TF control.
- Clock progress, fresh admitted observations and a valid pose gate updates;
  missing/stale prerequisites freeze the rolling window and retain occupied
  cells. Positive stock observation persistence remains; clearing and footprint
  clearing remain disabled. Republished retained maps can therefore have a
  current publication stamp while data evidence is stale: use diagnostics.
- Normal loss/pause recovers with fresh valid data/TF in the same epoch. Any
  backwards clock jump, including one between scans, latches UNAVAILABLE until
  **full perception/localization bringup restart**, matching existing body odom.
  No automatic restart, watchdog process, C&C change or automatic stopping.
  Consumers must require `perception/pipeline` and check its steady receipt age.
- Host update/publication target rates use wall time; update timer supports up
  to 50 Hz. Configuration changes require restart. Protected lifecycle/executor
  APIs are version-sensitive: verified Nav2 1.3.14, rclcpp 28.1.22. No installed
  libraries, sensor pattern, mechanical thresholds or localization settings changed.

### Validation and honest limits

Four packages built and their workspace regression passed. Following the final
E fixes, perception was rebuilt and its complete suite rerun. Consolidated:
**160 reported tests, zero errors/failures/skips**, including wrappers, not 160
independent simulated scenarios. Final logs under ignored
`Rover/artifacts/perception/component-e/`:
`workspace-build-final.log`, `workspace-tests-final.log`,
`build-release-checkpoint.log`, `tests-release-checkpoint.log`,
`results-release-checkpoint.log`, `health-release-controls/`,
`colcon-results-release/`. `health-final-ingress/` also retains the explicit
150 ms TF regression. Earlier failed logs/results remain separately preserved.

Controlled tests cover startup without clock/TF, healthy empty output, raw loss,
wrong frame/schema, all-invalid/delayed data, acquisition/localization TF loss,
interrupted C-to-map delivery, a suspended map process, stale-map publication,
recovery, pause/rewind, retained cells/no rejected marking, configuration rejection
and transition suppression. Test clocks are paced near real-time so incoming DDS
messages cannot accidentally accelerate the time controls. These are ROS controls,
not physical sensor or full Gazebo reset/restart acceptance.

Final `approach-final/` is **PASS_APPROACH_RECORDING** for the whole run, with
252 raw observations, 251 valid outputs and one TF-rejected scan result. The
complete 80 mm-cube approach at .1 m/s covered 1.500→.497 m front clearance:
130/130 recent marking cells matched, 99 grids, 182 update observations and
~1.02 m rolling travel. Median update interval .119 s (~8.4 Hz); publication
.217 s (~4.6 Hz wall time). Startup gaps are retained (maximum map gap ~3.25 s),
not cropped. First confirmation .712 m; **31 unconfirmed scans (~2.82 s) inside
1 m**, then zero later misses. HEALTHY reports: 22 from each source, alongside
startup UNAVAILABLE and an observation-expiry fault/recovery. No all-healthy,
stopping-margin, mission-accuracy or Pi guarantee follows from this result.

Failed live records remain unchanged:

- `live-smoke-1/`: original moving run failed rolling-window auditing. Early E
  incorrectly treated the 50 ms TF **wait** as a pose **age** bound, and repeatedly
  published the initial uncentered unknown grid. Those implementation mistakes
  were corrected; later rolling checks pass. Not a previously passing run.
- `live-stationary-final/`: despite its historical filename, this is a **failed**
  earlier checkpoint (insufficient sustained updates), not final acceptance.
  Pending-scan replacement during TF latency was also fixed with bounded queuing.
- `live-smoke-corrected/`: the final binary's straight/turn smoke passes rolling
  checks but **fails recent-marking auditing**. It observed 228 raw/223 valid
  outputs and four TF rejections, 86 grids and 158 update observations; all
  children exited cleanly. The 134 confirmed points in 28 nonempty clouds were
  at sensor ranges 5.337–7.628 m; map lethal-cell maximum was 35. Both health
  sources reported healthy and faulty intervals. The checked/matched denominator
  was not saved before the audit assertion; **cause remains unresolved**. Do not
  infer a passing ratio or treat the separate near-field pass as fixing this run.

No audit threshold, classifier threshold, backend or clearing policy was relaxed
for these outcomes. No broad F visualization/detection/performance study began.
Remaining gates include this far-field marking flag, 3D clearing qualification,
late first detection/stopping margin, full simulation reset/restart behavior,
prolonged operation, localization impact and hardware. Ask the lead before any
architecture or acceptance-criteria change following the failure.

Reproduce serially in the sourced container from Rover, using NEW folders:

```bash
colcon build --base-paths src --executor sequential
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
ros2 launch launch/perception/terrain_sim.launch.py
ros2 topic echo /diagnostics
python3 -m pytest -q tests/perception/test_health_ros.py --basetemp artifacts/perception/e-controls-new
python3 tests/perception/verify_preprocessing_sim.py --scenario approach --with-costmap --check-health --domain 229 --output artifacts/perception/e-approach-new
python3 tests/perception/verify_preprocessing_sim.py --scenario smoke --with-costmap --check-health --domain 229 --output artifacts/perception/e-smoke-new
```

HEAD remains `e7f289d`. D/E are uncommitted; preserve their existing changes.
Source and evidence fingerprints are in `component-e/source-manifest.json`.
The original container is restored to stopped after validation. No commit/push,
remote message, package upgrade, backend change or deployment was performed.

## Component F validation and review checkpoint — December 17, 2026

The lead explicitly requested **"now move onto F"**. This authorizes the original
F validation plan, not a detection requirement change, new sensor pattern,
production support tuning, clearing backend change or autonomous stopping.
[Short F report](perception_component_f_report.md) contains the main results;
[experiment README](../../Rover/tests/perception/README.md) contains runnable
commands. **Stop for lead review: F acceptance remains incomplete.**

### Infrastructure and scope

- New `worlds/perception_validation.sdf` with a JSON collision manifest: boxes,
  spheres (rock/pebble profiles), an occluder/hidden box and separate localization
  landmarks. `tests/perception/validation_world.py` generates baseline,
  borderline and mixed scenes at explicit angular offsets. Original
  `worlds/rover_flat.sdf` is unchanged. Center radius is used for placement
  distances; do not confuse it with front clearance in the earlier approaches.
- New `launch/perception/validation_sim.launch.py` includes existing A–E,
  localization, sensors and manual/scripted C&C. A `world` argument passes through
  existing wrappers without changing their defaults. World name `rover_flat` is
  enforced to preserve existing spawn/bridge topic contracts. The test-only
  headless shim copies controlled geometry without injecting its old rich scene.
- New RViz preset has raw/filtered/all categories, nominal plane, model,
  padded footprint, local map, TF and canonical pose. Optional marker derives
  the existing model support height; it is a finite visualization of the
  nominal plane, **not fitting, truth or compensation**. Debug publication
  flags and RViz startup are independent. RViz remains a test dependency.
- Raw/category/map CDRs, acquisition/receipt traces, canonical TF/odom, native
  poses, diagnostics, process resources and source logs are saved. Native pose
  enters offline scoring only. A separate bag fixture archives all relevant
  visualization/sensor streams; **no command topics** are recorded or replayed.
  Inspection replay does not run localization or perception algorithms.
- New tests verify geometric matching for rotated boxes/spheres/floor ambiguity,
  acquisition-time pose interpolation and separation of scene geometry from
  sensor/truth plugins. Existing deterministic C++ classification/ground tests
  and targeted ROS map/health controls are retained.

### Progressive detection study

`large-near-far-phase0/` and `large-near-far-phase1/` each contain six 300 mm cubes
at .5/1/2/3/5/7 m center radius. Each phase is a separate placement, not an
independent scan trial. There are **12 placements total**. At each distance:

- .5 and 1 m: **2/2 placements detected**, every complete scored scan in each
  recording (85 scans at phase 0, 104 at phase 1). Four detected placements total.
- 2/3/5/7 m: **0/2 each**, despite raw hits surviving A and becoming C candidates.
  Phase 0 median hits: 4/3/2/2 respectively. Eight missed placements total.
  The unchanged 4 cm spatial support radius is narrower than far beam spacing.

`borderline-phase0/` and `borderline-phase1/` have **22 placements total** (11 per
phase; 20 placements have height above 15 mm). Every complete scored scan gives
these same placement outcomes (93 scans at phase 0, 86 at phase 1):

- 150 mm cube at 1 m: detected; at 2/3/5 m: raw/A candidates but no support.
- 80 mm cube at .5 m: detected; at 1/2 m: no raw target measurements.
- 40 mm high ×80 mm wide at .5 m: detected with two candidates; three-point
  support would reject it. 40 mm high ×150 mm wide at 1 m: no raw hits.
- 20 mm high ×80 mm wide at .5 m: no raw hits. The 10 mm high ×30 mm wide control
  also has no raw hits and is below the mechanical obstacle threshold.
- Six of the 20 above-threshold placements were confirmed; 14 were missed.
  These are selected deterministic placements, not an unbiased population rate.

Matching: known collision volume expanded 5 mm, world Z>5 mm, native
acquisition-time pose interpolation. It is a geometric region match, not object
ID. Reports retain raw/A/candidate/confirmed/unconfirmed/traversable counts,
per-scan outcomes, missing observer pairs, unmatched points and map results.
Repeated scans measure stability, not placement independence or confidence.

Offline diagnostics compare radii .02/.04/.08/.18 m and support 2/3. The .08/.18 m
radii bracket nominal two-degree sampling at 2/5 m; larger radii can merge
unrelated surfaces. On the measured 300 mm cubes, .08 m recovers 2 m and .18 m
recovers 3/5 m, but neither recovers 7 m. This is diagnostic only: **no production
parameter was changed**. The relevant **2–5+ m requirement remains unmet**.
Near-field beam omissions and the previously recorded late first confirmation
inside 1 m also remain material. Review sensing/support policy before changing it.

The first far-only scene `baseline-shapes-phase0/` is preserved (four targets,
all unsupported); adding near controls produced the separately named recordings
above. Stationary study windows initially began at source startup (8.05–9.43 s
for the nominal 8 s script); this does not create new independent trials. The
performance pilot below uses precise script boundaries and excludes startup.

### E moving-map investigation

`e-moving-reproduction-1/` reproduces the unchanged E audit failure: **34/47**
immediate cells match. The audit now saves checked/matched denominators, exact
miss cells, cloud/map stamp gaps and canonical transforms **before** the marking
assertion. Many failing comparisons select clouds only 1–65 ms before a map,
without establishing that that cloud reached an update/publication cycle.

A separate `analyze_marking_delivery.py` diagnostic checks each nonempty cloud
against subsequent maps, using the original acquisition-time canonical pose and
unchanged two-cell geometric tolerance. All **298/298 in-window points** are
represented within .35 s; median/p95/max first observed representation is
141/276/338 ms of simulation time. This supports update/publication ordering as
an explanation for this recording. Later occupancy can originate from earlier
measurements: **it does not prove per-cloud callback admission/deposition**.
The historical immediate gate remains failed; a causal criterion needs review,
not a silent change to the .95 threshold or production timing.

### Matched performance pilot

`paired-1-baseline/` and `paired-1-integrated/` ran serially with identical world,
sensor YAML, trajectory YAML, seed, environment, clock convention and observer.
Input equality is checked by `compare_validation.py`. Script timing is emitted
from its first simulation-clock evaluation to completion: **15.015/15.039 s**.
The test prefix changes only experiment timing/log markers, not production C&C.
No tests, RViz or bag recording ran concurrently with the pair. Integrated debug
clouds, stage statistics and nominal-plane marker were enabled.

Four-vCPU aarch64 development VM/container, ROS Jazzy/Harmonic, Ogre2 headless
software rendering. `paired-performance.json` has per-process CPU/RSS/trends,
host load, observer cost, rates, latencies and truth metrics. This is one short
pair, not causal isolation, long-run stability or Pi feasibility.

- Mean process CPU **1.2208→1.6226 logical cores**; median summed RSS
  **1.018→1.235 GiB** (+222.8 MiB). RSS sums can double count shared pages.
  Collector CPU **.502→.538 core** is reported separately, not hidden.
- RTF **.9977→.9927**. Incoming clouds and canonical odom/TF ~11 Hz simulated;
  wall rates ~10.97 baseline/~10.92 integrated. Integrated raw observer sees
  166 stamps, 163 results, 159 valid outputs and **four acquisition-TF rejects**.
  Three raw stamps lack observed results; do not invent an attribution or call
  them invalid geometry. Counter deltas and exact missing stamps are saved.
- Integrated median/p95/max ms: TF **3.38/13.31/51.07**, filtering
  **14.45/19.76/28.27**, classification **.587/1.080/1.632**; full callback
  **20.87/31.51/51.16**. Raw-receipt-to-result observer latency
  **22.49/32.78/51.50**. Previous-callback timers use their original result stamp.
  Callback timing below the 90.9 ms nominal scan interval does not prove
  uninterrupted delivery: freshness fault intervals occurred in the active run.
- Completed map update rate **8.73 sim /8.66 wall Hz**; publication median
  **.217 sim/.219 wall s** (~4.6 Hz). Layer update duration median/p95/max
  **.165/.452/.709 ms**. Subsequent-map target representation **6116/6116** checked
  point observations, with the noncausal limitation above. No free-space claim.
- Offline localization error uses one fixed initial SE(2) alignment, never
  fitted drift correction: XY p95 **64.68→67.06 mm**, maxima **67.35→68.49 mm**;
  yaw p95 **.01666→.01486 rad**. These comparable short results establish no
  mission accuracy, statistically attributed degradation or orientation robustness.
- Pipeline includes HEALTHY, DEGRADED and UNAVAILABLE reports. Saved reasons
  include acquisition TF, observation/clock/raw freshness and localization TF.
  Do not report an always-healthy benchmark. No unrelated tuning was attempted.

The earlier `pair-1-localization/` remains exploratory, excluded from the pair
because it used the startup-based window. Initial recordings are never cropped
or relabeled into later passing experiments.

### Validation, evidence and remaining review

Four-package build/regression: **164 reported tests, zero errors/failures/skips**,
including wrappers; logs `artifacts/perception/f-workspace-{build,tests,results}.log`.
New oracle direct check: 3 passes. Controlled SDF `gz sdf -k` passed. RViz loaded
its config/plugins and OpenGL 4.5 on the existing display, then exited on the
planned SIGINT timeout (124 is the timeout wrapper result). This is startup
validation, not human acceptance of every display/rendered point.

All new evidence lives under ignored `artifacts/perception/component-f/`, with
root `f-*.log` logs. Source/evidence manifest and final XML copies preserve this
checkpoint. Original D/E failures and source manifests remain untouched. Source
work is uncommitted; no commit/push was requested.

F status: infrastructure/deliverables are reviewable; detection study and
performance pilot are measured; F.3 and acceptance remain **partial**. Regression
reran fault, stale/invalid input, acquisition/localization TF, pause/rewind,
retention/eviction and deliberately unsafe pass-over controls. Live mixed
straight/turn was recorded. Existing B tilt and A mount evidence remains
historical, not a newly completed F integrated scenario. Live physical
removal/reobservation, integrated mount/tilt, full reset/restart and prolonged
operation remain deferred. Production clearing and footprint clearing stay
disabled; no replacement backend, free-space evidence, automatic stopping,
hardware or safety acceptance was added.

Review the unmet sensing/support objective, near-field omissions, causal marking
audit and conservative clearing limitation before choosing subsequent changes.

Archive validation: `archive-mixed-2/` contains a **41.5 MiB SQLite bag**, 19,784
messages over 19.906 wall seconds, with sensors, TF/odom, description, diagnostics,
map/footprint, categories and nominal-plane marker. No command topic is present.
Isolated domain-228 inspection replay at 2× passed: **165/165 raw clouds** retained
schema/frame/stamp/payload; TF/static TF/clock/odom/map/plane were observed. The
replay observer saw 60 maps and 29 plane markers. This verifies inspection
record/replay, not reprocessing or estimator accuracy. `archive-mixed-1/` is the
preserved earlier archive without optional categories/plane. Final package build
also passed after the optional dependency declarations. Container restored to
its original stopped state; source remains uncommitted for review.


## Lawn-mower movement and detection follow-up — December 21, 2026

The user requested **"try a complete lawnmower movement test and see if the rover
can detect ostacles on along the way"**. The [follow-up report](perception_lawnmower_report.md)
contains per-target results, all four attempts, exact commands and limitations.
The [test README](../../Rover/tests/perception/README.md#full-lawnmower-movement-follow-up)
has rerun/archive inspection commands. This checkpoint supersedes current-status
notes above while preserving the original design/history unchanged.

- Added a test-only scene/route (three 2.4 m lanes at .8 m spacing, four 90-degree
  turns/two lane changes, ten targets) and offline visibility/footprint/path audit.
  Intended corridors are conservative-clear; actual native motion is checked.
- Original timed requests failed because physical turns under-rotated; run-1 is
  retained. Run-2 was stopped for a point-chasing defect in the test driver;
  collection and launch shut down cleanly, partial data retained. Run-3 followed
  fixed lines via canonical position, completed but failed the physical route:
  XY pose error up to 3.488 m, 3.193 m final checkpoint error, 179 conservative
  footprint-overlap samples. Its ~74 s last leg also overshot while cross-track
  feedback tried to converge. Do not report these as full-pattern passes.
- Run-4 used **timed straight legs with canonical heading hold/turn completion**
  through a test-only launch prefix and the unchanged source/gateway. It reads
  no native truth/perception and is not installed as a production controller.
  Full script **112.135 simulated seconds**, **9.345 m native travel**.
- Only **4/9** settled native checkpoints met the declared .25 m/.25 rad bounds.
  Max checkpoint errors **.801 m /27.1 degrees**. There are **199** conservative
  padded-footprint-overlap pose samples (sphere80 and lane-2 box). No contact
  forces were recorded, so no proven collision count or avoidance acceptance.
- Canonical `/odom` vs native truth, using a single fixed initial alignment:
  max **18.308 m XY /.533 rad (30.55 degrees)**. Direct final pose comparison
  confirms ~17.4 m XY disagreement. Native body stays essentially level. Exact
  estimator/TF cause is unresolved; no unrelated localization tuning attempted.
- **8/10** target placements confirmed at least once: six first during motion,
  two during initial settle. The 20 mm pebble and formerly hidden 150 mm box
  never confirmed. Occluded/FOV-excluded periods do not count as visible misses;
  the formerly hidden box also lacked confirmation in its 61 visible-near-field
  samples (36 no raw hit, 25 height/support rejection). Pebble: 171 no raw hit,
  34 height/support rejection. Not unbiased independent trial rates.
- Visibility is independent sampled static-surface occlusion plus range/FOV,
  not beam availability/object IDs/rover self-occlusion. Near field means <=1 m
  from model swept footprint padded 1 cm, not prior front-only clearance.
  Raw/category matching uses the existing 5 mm volume band and Z>5 mm exclusion.
- **65,424/65,424** checked confirmed target-point observations have a subsequent
  occupied map match within 500 ms in the estimated frame. Earlier occupied
  cells can match. This establishes no individual callback deposition, truthful
  world placement or pass of the old immediate-map gate. The pose failure
  demonstrates why internal map matching and HEALTHY do not prove accuracy.
- Script-window observation: 1,234 raw/results, 1,233 valid, one acquisition-TF
  reject, no unpaired raw/result stamps. Pipeline health has HEALTHY/DEGRADED/
  UNAVAILABLE intervals. RTF .889 with debug and bag enabled; no paired/hardware
  performance or continuously healthy claim.
- Registered five new pytest cases for ray/occlusion geometry, nominal lane
  clearance, footprint gaps and endpoint/line behavior. Direct new+existing F
  oracle checks: 8 passes. Fresh scoped perception build/regression: **91 reported
  tests, 0 failures/errors/skips**, including wrappers. Consolidated XML totals
  170 with previous other-package tests; no fresh full-workspace rerun claimed.
- Full ignored recordings remain at `artifacts/perception/lawnmower/run-{1,2,3,4}/`
  plus root `lawnmower-*.log`. Final summary/events/PNG, native and canonical
  traces, CDRs, diagnostics, resources, bags and source manifests are retained.
  Final SQLite bag 373.9 MiB /158,060 messages. This follow-up did not replay the
  new bag; prior F replay acceptance is separate. Source/evidence SHA256 and
  current test XML copies describe this checkpoint, not future edits.
- Default world, original workflows, production C++/sensor/localization/C&C/map
  parameters, 5/15 mm thresholds, two-point 4 cm support and disabled clearing all
  remain unchanged. No Docker rebuild/dependency installation, automatic
  obstacle avoidance, production planner, safety stopping, commit or push.
  Existing container returned to original stopped state.

Next review: diagnose canonical-pose divergence before trusting costmap placement
or odometry-driven navigation, then address visible near-field sensing/support
coverage. The original 2–5+ m target, pass-over/clearing and hardware/safety gates
remain open. No failed run or fault interval was cropped into a passing result.

## Simulated motor-response validation — December 21, 2026

The user's "do all" authorized the remaining motor capture, lag, smoke and full
route checks. Read [the final record](simulation_motor_response_closeout.md).
An opt-in two-stage response (two 50 ms poles) passes unchanged 100 Hz capture
criteria at all ten phases, stopping bounds and localization smoke. Worst
controlled impulse residual is approximately 0.000734 m/s. Its valid complete
stock-LiDAR repeat passes 9/9 native checkpoints with no missing IMU/TF records,
but peak canonical/native error is 0.70016 m, above the provisional 0.50 m gate.
Integration remains open; defaults are unchanged. The separate 360x41 diagnostic
fails at 0.52679 m / 6.12661 degrees, 5/9 checkpoints and 262 conservative overlap
samples. Detection confirmation remains intermittent even when targets appear.

Offline integration using true simulated attitude gives approximately 11 mm
peak error on the two stock-LiDAR two-stage trajectories; this is not Point-LIO
replay or proof of individual integration. The dense trajectory has 0.662 m
inertial mismatch with physical-overlap observations; its cause remains open.
Complete failures, tooling/metadata failures and all prior recordings remain.
No obstacle thresholds, support rules, clearing policy, estimator defaults or
sensor defaults changed. Fresh four-package regression reports 185 tests with
zero errors/failures/skips. Package tests and HEALTHY diagnostics do not override
the failed runtime accuracy gate. Continue from the motor-response handoff.


## Motor-response accepted closeout — December 21, 2026

The user reviewed the final measured result and stated **"that counts as a pass"**.
This supersedes the open motor-response status in the preceding checkpoint:
**CLOSED_WITH_ACCEPTED_LIMITATIONS**. The accepted scope is the opt-in two-stage
response (two 50 ms poles), stock LiDAR and 100 Hz IMU. Its complete repeat has
9/9 native checkpoints, zero conservative overlaps and complete IMU/TF records;
0.70016 m peak XY disagreement is retained as an accepted limitation. The
original 0.50 m numerical scorer still reports FAIL; no thresholds, failed
recordings or prior assessments are rewritten. The separate 360x41 diagnostic
remains rejected. Defaults remain unchanged and no hardware or autonomous
navigation acceptance is implied. No further work is required for this component.
See the [final record](simulation_motor_response_closeout.md) for evidence and
separately scoped follow-ups.
