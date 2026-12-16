# Terrain perception: implementation record and complete design handoff

Updated: December 16, 2026. Repository: Payload26_27; ROS workspace: Rover.

## Current checkpoint — Component B ready for review

The lead authorized B with "proceed with the next component" and requested
short future reports. Read [perception_component_b_report.md](perception_component_b_report.md)
for results and flags. The existing A report and complete original design remain.

- B's plane is 52.5 mm below `base_link`, derived from roller collisions.
- Four-package build; 113 reported colcon tests without failures; separate
  Python regression 131 passed / 11 expected GUI skips. 624 live planes verified.
- Fixed-plane tilt and measured floor-ray errors matter for C's proposed 5 mm
  tolerance. A's TF drops, timing and localization limitations remain.
- Truth is test-only/offline; no classification or orientation compensation.
- Work is uncommitted. **Stop before C; await lead review.**
- Original A-F text below remains verbatim, SHA256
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
