# Component A — raw LiDAR preprocessing

December 16, 2026. Implementation authorized by the lead's **"go"** after review
of the revised plan. Component B and subsequent components are not authorized.
See [the full original design and decision record](terrain_perception_handoff.md).

## Review disposition

**Component A implementation and bounded validation are complete for lead review.**
Acceptance remains pending the lead's decision on the reported scan/TF/timing
limitations. Component B has not started.

- Full four-package build passed; full colcon regression: **88 reported tests,
  0 errors, 0 failures, 0 skips** (2 min 15 s).
- Separate sensor/localization/geometry Python regression: **114 passed,
  11 expected opt-in GUI lifecycle skips**, 0.68 s. These skips are not GUI passes.
- Stock and changed-mount maneuver checks, plus the final-binary smoke check,
  passed point/header identity, counter conservation, TF ownership and shutdown.
- Across the three runs, 1,047 filtered outputs were verified as original raw
  point records in original order, with unchanged acquisition headers/schema.
- Whole-run rejections, unmatched observations and timing outliers remain open
  limitations; these functional passes do not establish complete throughput.

Implementation follows the approved plan. Preserve existing
uncommitted geometry edits and the accepted GUI/localization limitations.

- C++17 modular core validates FLOAT32 XYZ schema/strides/endianness, filters
  nonfinite/range/self points and retains original headers, sensor coordinates,
  transformed body coordinates, physical origin and source indices.
- Full visual/collision model primitive extraction keeps real link frames,
  deduplicates identical geometry and refuses unsupported shapes/chains.
- Depth-one best-effort raw input; measurement-time TF for sensor and moving
  volumes; one 50 ms total steady-clock wait budget across the scan. No latest
  TF substitution. Input timestamp/age checks prevent stale backlog publication.
- Existing sensor configuration supplies the range minimum. Initial cap 10 m,
  self padding 1 mm. Debug filtered cloud and scan counters/timing are optional,
  disabled by default. Original point records and acquisition headers are retained.
- /perception/preprocessing_stats uses DiagnosticArray as optional per-scan debug
  telemetry. It is not Component E's continuous health/diagnostics interface.
- No ground reference, classification, obstacle/clearing outputs, costmap,
  autonomous commands or localization tuning has been added.

## Validation history retained

1. Initial CMake configuration failed from mixed target_link_libraries signatures;
   corrected to the repository's plain-signature convention. No dependency install.
2. Initial ROS harness used the default executor with an explicit context;
   corrected to an executor bound to that context.
3. ROS harness used ros2 run for the model publisher; stopping its wrapper left
   the child alive and contaminated the second mount case. Corrected to launch
   the existing binary directly, with separate test domains. Only test-owned
   orphan model publishers were stopped. Assertions were preserved.
4. Corrected ROS contract invocation: **4 passed in 8.80 s**, covering stock and
   config-only translated/rotated mounts, self/nearby external points, original
   bytes/stamps, malformed/wrong-frame/empty/all-invalid/stale input, missing
   acquisition-time wheel TF with a paused clock, recovery, and invalid config.

Raw build/test attempts are retained under ignored
`Rover/artifacts/perception/component-a/`. Complete package and live integration
results will be appended before review; do not infer acceptance from this checkpoint.

## Reproduction

In the existing sourced Jazzy development container, repository root:

```bash
source /opt/ros/jazzy/setup.bash
cd Rover
colcon build --base-paths src --packages-select rover_perception \
  --executor sequential --symlink-install \
  --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS
source install/local_setup.bash
colcon test --base-paths src --packages-select rover_perception \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_perception --verbose
cd ..
```

Start preprocessing alongside existing sensors/TF:

```bash
ros2 launch Rover/launch/perception/preprocessing.launch.py \
  publish_filtered:=true publish_stats:=true
```

Or use additive integrated bringup (existing keyboard/script C&C options apply):

```bash
ros2 launch Rover/launch/perception/preprocessing_sim.launch.py \
  publish_filtered:=true publish_stats:=true
```

Standalone debug output is an unorganized PointCloud2 in the original sensor
frame. A valid self-only scan can produce a zero-point debug cloud. Failed,
malformed, stale or all-invalid raw scans produce no observation cloud. These
streams must not be used as clearing evidence. No clearing interface exists yet.

Node configuration is startup-only/read-only. Mount changes use the existing
sensor YAML and a launch restart. Processing cap cannot exceed sensor range.
The default input age bound is 300 ms ROS acquisition time; a 50 ms configurable
future tolerance accommodates clock delivery. These are provisional input
admissibility settings, not validated health/safety thresholds. Full pause/reset,
continuous health, process watchdog and autonomous response remain E/later work.


## Package gate result

Final scoped build passed. Final scoped colcon test and verbose test-result:
**22 reported tests, 0 errors, 0 failures, 0 skips** (9.47 s package test).
The underlying cases are 8 C++ core cases, 6 geometry extraction cases and 4 ROS
executable cases; colcon also counts their four CTest wrappers. No physical or
Gazebo acceptance is implied by this package result. Live checks are in progress.


## First live integration checkpoint

Stock mount, existing rich scene and forward/reverse/both-turn/combined maneuver
script: **PASS_A_FUNCTIONAL_INTEGRATION**. Verified 406 filtered clouds against
original raw point records and headers. 385 canonical odometry/body-TF matches;
sole C&C downstream publisher remains command_gateway. Live LiDAR publisher and
A input are both BEST_EFFORT/volatile; discovery reports depth 0, while the
subscription implementation explicitly uses keep-last(1).

Observer received 417 raw scans and 415 scan-result messages: 406 usable outputs,
8 measurement-time TF rejections and 1 stale-after-processing rejection. Do not
call this complete lossless scan processing. Observer/callback counts have
startup/shutdown coverage differences; raw delivery is not estimator integration.
Rejected scans published no filtered evidence.

Valid-scan point totals: 803,880 input; 277,642 nonfinite; 0 below sensor minimum;
13,511 above 10 m; 109,620 self-filtered; **403,107 retained**. These totals exclude
rejected scans, whose original observations/results remain recorded separately.

Measured callback timing (debug enabled; unoptimized default CMake build):

| Stage | Median ms | p95 ms | Maximum ms |
| --- | ---: | ---: | ---: |
| TF resolution | 21.840 | 46.301 | 50.954 |
| Decode/filter | 18.435 | 21.748 | 38.391 |
| Callback to result | 40.484 | 64.138 | 371.225 |

All observations, including the 371 ms callback outlier and rejected scans, are
retained. The shared TF deadline is a software wait budget, not a hard real-time
OS guarantee. Callbacks include scheduling/publishing delays. No rate/TF tuning
or localization changes were made to remove these observations. The result
establishes the A data contract under concurrent load, not continuous throughput,
detection range, estimator accuracy or Pi feasibility.


## Mount-config-only live integration

The second maneuver run changed only a copy of the existing LiDAR YAML mount:
x=0.060, y=-0.010, z=0.0525 m; roll=0.1, pitch=-0.15, yaw=0.5 rad. The same
expanded model drives RSP, localization extrinsics and A's volume frames.
**PASS_A_FUNCTIONAL_INTEGRATION** with 426 output clouds verified byte-for-byte
as ordered original point records and headers, and 415 exact canonical odom/TF
matches. Both headless launches and all managed children exited cleanly.

Observer counts: 442 raw, 439 scan results, 426 outputs. Results include 12
measurement-time TF rejections and 1 stale-after-processing rejection. All
rejections and raw payloads are retained; these are not lossless-throughput passes.
Valid-scan points: 843,480 input; 288,060 nonfinite; 0 below minimum; 7,068 above
10 m; 73,698 self-filtered; **474,654 retained**.

| Stage | Median ms | p95 ms | Maximum ms |
| --- | ---: | ---: | ---: |
| TF resolution | 23.404 | 46.413 | 51.083 |
| Decode/filter | 20.013 | 22.238 | 48.943 |
| Callback to result | 44.341 | 65.310 | 89.648 |

The recorded raw acquisition rates remain approximately 11 Hz; filtered rates
and common-interval callback coverage are in live-summary.json. In each run, **2 independently observed raw scans within the scan-result
interval lacked a matching scan result**. Node cumulative receipts equal the
observed result-message counts, so these gaps are retained as observed callback
coverage loss, not hidden as startup-only differences. Their exact DDS/queue/OS
cause is not established. DDS queue replacements are not directly instrumented,
and this observer comparison is not proof of full sensor or estimator delivery.
Node receipt/processed/rejected counters and every scan result are preserved.

The 10 m cap removed measured returns beyond that range; full 20 m raw payloads
remain available for comparison. This quantifies excluded returns, not obstacle
recall or justification of a final cap. Near external points survive the
synthetic model/TF tests, including points directly above tracks and above the
chassis; isolated valid points survive A. Detection-envelope studies remain C/F.

### Configuration and scope notes

After the maneuver captures, the post-processing timestamp check was tightened
to reject a clock rewind/future epoch before publication. Executable tests now
also cover duplicate, future, zero and malformed acquisition stamps. The full
workspace regression and a final-binary smoke check validate this final version.
Full epoch-reset recovery and continuous health remain E, not accepted here.

No new dependency was installed: the package declares installed ROS standard
message/TF/rclcpp/Eigen and existing Python launch dependencies. The preexisting
sensor, localization and C&C production source/config remain unchanged by A.
Existing uncommitted geometry prerequisite changes are preserved separately.


Timing definition: processing_ms spans callback entry to scan-result construction,
including optional filtered-cloud publication on valid scans. It excludes the
stats message's own serialization and is not sensor-to-consumer latency. Rejected
scans have no filtered publication; their timing/outliers remain in the same
whole-run distribution. TF/filter stage durations use steady wall time.


## Final-binary smoke and regression closure

After the final post-processing clock guard, the smoke check passed with **215**
verified filtered outputs, **200** exact canonical odometry/TF matches and clean
shutdown. There were 229 raw observations and 225 scan results: 8 measurement-time
TF rejections, 2 stale/future/nonincreasing-stamp rejections and 215 valid scans.
There were **3** independently observed raw scans without a matching
result within the common interval. The generic timestamp rejection reason does
not isolate transport age from clock ordering; no narrower cause is claimed.

Valid scan totals: 425,700 input; 146,497 nonfinite; 0 below minimum; 7,209 above
10 m; 58,050 self-filtered; 213,944 retained. Callback median/p95/max:
**40.952 / 63.439 / 72.324 ms**. TF wait max 51.152 ms; decode/filter median
18.117 ms, p95 20.944 ms, max 41.961 ms. Full raw/result/timing data remain saved.

No broad GUI suite was rerun for A: its preexisting early-C&C shutdown failure
remains documented in the geometry prerequisite. The Python suite's opt-in GUI
skips are retained. Existing localization drift/startup/delivery limitations,
full health/clock-reset policy, physical LiDAR timing, actual detection envelope
and Pi feasibility remain deferred.

The nominal 11 Hz scan period (~90.9 ms) is a planning interval. Reported p95
callback times are below it, but explicit rejections, unmatched scans and a
371.225 ms maneuver outlier prevent a lossless/continuous real-time claim. No
unapproved sensor, TF publication-rate, localization or architecture tuning was
introduced to improve the report.

## Live reproduction and retained data

After sourcing Jazzy and Rover/install/local_setup.bash, from repository root:

```bash
python3 Rover/tests/perception/verify_preprocessing_sim.py \
  --output Rover/artifacts/perception/YOUR-NEW-A-STOCK \
  --domain 214 --scenario maneuvers
python3 Rover/tests/perception/verify_preprocessing_sim.py \
  --output Rover/artifacts/perception/YOUR-NEW-A-MOUNT \
  --domain 215 --scenario maneuvers --changed-mount
```

Each output directory must be new. The probe reuses tracked rich/headless test
fixtures, existing scripted input and the sole command gateway. It does not
publish velocity commands. Both perception debug outputs are enabled for these
measurements. Raw/filtered CDR files retain complete point payloads, including
nonfinite and >10 m raw returns; scan-results.json retains every observed result
at its original stamp. Decode with rclpy.serialization.deserialize_message and
sensor_msgs.msg.PointCloud2. Source-only clones do not contain ignored captures.

Additional regression commands used:

```bash
cd Rover
colcon build --base-paths src --executor sequential --symlink-install \
  --cmake-args -DCMAKE_CXX_STANDARD=17 -DCMAKE_CXX_FLAGS=-D_GLIBCXX_ASSERTIONS
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
cd ..
python3 -m pytest -q Rover/tests/sensors \
  Rover/tests/localization/test_startup.py \
  Rover/tests/localization/test_truth_alignment.py \
  Rover/tests/localization/test_localization_resources.py \
  Rover/tests/localization/test_localization_scoring.py \
  Rover/tests/localization/test_localization_scenarios.py \
  Rover/tests/localization/test_localization_bag.py \
  Rover/tests/perception/test_model_geometry.py
```

Package-only 22 reported tests include four CTest wrappers around 18 underlying
cases. Full-workspace 88 is likewise colcon's reported count, not a unique-case
count. The final guard's executable test expands the same parameterized test
functions rather than adding misleading counts for individual assertions.

## Next gate and decisions

Review A's correctness and measured limitations before authorizing B. Decide
whether the retained TF/timing/callback gaps are acceptable at this checkpoint
or require a separately bounded A investigation. The current policy rejects
unusable scans rather than substituting latest TF or treating absence as free.
The 10 m cap and 1 mm padding remain provisional simulation settings. No
mechanical threshold, final detection range or hardware capability is accepted.

If approved, B establishes the model-derived fixed body-relative ground plane;
no B code or subsequent component has been implemented here. No commits, push,
merge, PR, new dependency installation or localization tuning were performed.


## Final workspace state

All test-owned processes exited; a final /proc check found no simulator, model
publisher, perception, control, localization or editor-server processes. The
existing container 7568f46f9e2f was returned to its initial stopped state.

Whitespace/Python syntax checks and exact preservation of the original handoff
passed. All 12 geometry-prerequisite file fingerprints (excluding the deliberately
updated running handoff) still match the prior checkpoint. New source/docs and
the handoff remain uncommitted. Component A implementation is ready for lead
review; acceptance of the stated limitations and authorization for B are pending.
