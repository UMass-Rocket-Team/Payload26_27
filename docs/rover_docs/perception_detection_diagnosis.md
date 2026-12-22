# Detection and pose diagnosis — December 21, 2026

This follow-up investigates the complete lawnmower failure, preserving the
original recordings. Detection coverage, data freshness, localization accuracy
and route completion are separate checks. No obstacle thresholds, confirmation
policy, clearing policy, sensor defaults or localization defaults are changed.

## Measured detection cause

The classifier is following its configured rules. The input grid and the rule
are insufficient for some requested geometries. Stock sampling is 180 azimuth
directions (approximately 2 degrees apart) and 11 elevation directions (9 degrees
apart). Some small objects fall between beams. Points that do arrive must be
above 15 mm and have a second distinct candidate within 40 mm in the same scan.
Two-degree horizontal spacing is already approximately 35 mm at 1 m and 70 mm
at 2 m, before surface orientation. A visible object need not provide two such
measurements. Increasing the support radius cannot recover absent measurements.

The offline `diagnose_detection.py` separates the original final lawnmower
recording's visible scans with padded-footprint clearance <=1 m:

| Object | Confirmed | No raw hit | No measured point above 15 mm | Candidate lacks support within 40 mm | Processing/observer incomplete |
|---|---:|---:|---:|---:|---:|
| 20 mm pebble | 0 | 171 | 20 | 14 | 0 |
| Formerly hidden 150 mm box | 0 | 36 | 0 | 25 | 0 |
| 80 mm cube | 238 | 330 | 27 | 3 | 1 |
| 40 mm-high block | 171 | 171 | 22 | 31 | 1 |
| 80 mm sphere | 290 | 133 | 97 | 4 | 0 |
| Lane-1 150 mm box | 205 | 0 | 0 | 9 | 1 |

The pebble's 14 qualifying scans contained only one target candidate; the
nearest other qualifying point was 0.296 m away at the median. The formerly
hidden box's nearest required neighbor was 0.076 m away at the median. Lane-1
box misses were just outside the radius (median 0.0417 m). These are distinct
failure mechanisms, not a single missing-object software exception. Hidden
periods are excluded. The existing geometric oracle is approximate and omits
rover self-occlusion; no-raw cases are not individually proven renderer misses.

## Build correction

The installed perception package initially had an empty `CMAKE_BUILD_TYPE`.
In the first 720x91 test, filtering took approximately 492 ms at the median;
the unchanged processing deadline rejected the large scans. An optimized
`RelWithDebInfo` build reduced median filtering to approximately 3.65 ms in the
subsequent 720x91 sampling trial. Scenes differ between those two measurements,
so this is an observed timing contrast, not a matched performance benchmark.

The package now defaults to `RelWithDebInfo` when no build type is selected.
Explicit build types, including Debug, are honored. This corrects the accidental
unoptimized build; it does not supply missing measurements or establish that a
denser sensor can meet the freshness requirements. A ROS package rebuild is
needed to apply it; no Docker rebuild is required.

## Tested sampling fix candidate

The test-only [360x41 profile](../../Rover/tests/perception/fixtures/lidar_sampling_360x41.yaml)
uses approximately 1-degree horizontal and 2.25-degree vertical spacing. It
keeps the same mount, field of view, ranges, noise and requested 11 Hz rate.
Classification remains 5/15 mm, two distinct points within 40 mm. Production
still uses 180x11; no physical L1 scan-pattern claim is made.

Static comparisons used eight isolated objects, the same optimized build and
8-second stationary scripts. Two placements offset by 1 degree were used for
the larger debug-enabled candidates. Results include processing/observer gaps:

| Input / workload | Targets ever confirmed | Observed raw rate, sim Hz | Active-window pipeline reports |
|---|---:|---:|---|
| Stock 180x11, debug off, phase 0 | 3/8 | 11.00 | HEALTHY only |
| 360x41, debug off, phase 0 | 5/8 | 11.00 | HEALTHY only |
| 720x41, debug off, phase 0 | 6/8 | 6.01 | HEALTHY/DEGRADED/UNAVAILABLE |
| 720x41, debug on, phases 0/1 | 6/8 each | 4.66 / 6.45 | HEALTHY/DEGRADED/UNAVAILABLE |
| 720x91, debug on, phases 0/1 | 7/8 each | 3.33 / 3.24 | HEALTHY/DEGRADED/UNAVAILABLE |
| 1440x181, debug on, phase 0 | No complete command window | — | Localization freshness startup failed; interrupted |

Stock confirmed the 80 mm box at 0.5 m, 40 mm-high block at 0.75 m and 150 mm
box at 1 m. The 360x41 candidate additionally confirmed the 150 mm box at 2 m
and 20 mm sphere at 0.5 m in all 88 observed scans. It still missed the 20 mm
sphere at 0.75 m and 300 mm boxes at 3/5 m. The 720x91 candidate recovered the
second sphere, but failed freshness and still missed the 5 m box. Increasing
sample count without a runtime budget is therefore not an acceptable remedy.
The phase-1 stock debug run retained `FAIL_SHUTDOWN` after an optional marker's
rclpy teardown error; its observation data are reported, not relabeled a pass.

The 360x41 candidate then ran the full heading-held lawnmower with **100 Hz IMU,
stock localization parameters, debug clouds off and no bag recorder**:

- **112.475 sim seconds**, **9.249 m native travel**, approximately 11 Hz raw
  observations, RTF 0.973. All 1,237 observed raw/result stamps were valid.
- **9/9 native route checkpoints passed**, maximum 0.197 m checkpoint error,
  zero conservative footprint-overlap samples. These are scripted-route checks,
  not an autonomous avoidance or contact-force test.
- **10/10 targets confirmed at least once**, including the formerly hidden box
  and the pebble. Visible near-field confirmations: 80 mm cube **617/617**, 80 mm
  sphere **311/311**, 40 mm-high block **347/489**, 20 mm pebble **28/203**,
  formerly hidden box **28/67**. The pebble first confirmed at **0.936 m padded
  footprint clearance**. Small-obstacle intermittency is not resolved.
- Active-window health reports were HEALTHY only: pipeline 113, costmap 2,042.
  These counts are reports, not independent trials or duration percentages.
  Median complete perception callback was 4.71 ms; this is not a Pi benchmark.
- Canonical/native XY disagreement still reached **1.139 m / 3.76 degrees**.
  Better detection and passing route checkpoints do not establish accurate maps.

An extra marking-geometry audit found 1,703/513,509 confirmed near-field point
observations outside the existing 5 mm object matching band, versus 11/65,409
in the original recording. All candidate unmatched points were within 9.72 mm
of known objects (median 5.57 mm), consistent with the previously documented GPU
edge/reprojection issue. This is a geometric observation, not renderer object-ID
proof. Do not widen the oracle band or call these zero false positives. The
audit's near field is **body XY radius <=1.2 m**, distinct from the detection
table's padded-footprint clearance <=1 m.

## Localization evidence

The original final recording contains 11,214 active-window IMU samples at exact
10 ms acquisition intervals. Integrating recorded gyro Z agrees with native
yaw within 0.00361 rad (0.207 degrees); canonical yaw error reached 30.55 degrees.
During the first straight leg, the recorded world-oriented acceleration impulse
in X was approximately 0.000024 m/s while native speed increased to about
0.12 m/s. This independently supports the documented simulation acceleration
sampling problem. Native orientation was used only for this offline analysis.

Pose error grew to approximately 2.8 m by 55 s and 7.4 m by 60 s; first
conservative footprint overlap was at 61.848 s. Collision alone therefore does
not explain the onset. A large recorded acceleration spike near 61.96 s can
contribute later. Pure integration of these samples with native orientation is
not the running estimator and is not a prediction of its output.

Neither bad acceleration input nor sparse map constraints is individually
proven to explain the entire 18.3 m error. A test-only 50 mm scan/map voxel
candidate was evaluated and rejected after severe divergence. Do not adopt
smaller voxels as a claimed fix. The higher-rate IMU trial remains diagnostic;
production stays at 100 Hz and the matching 0.01 s integration setting.

The isolated [1,000 Hz diagnostic](../../Rover/tests/perception/fixtures/imu_sampling_1000hz.yaml)
kept the **stock 180x11 LiDAR and localization settings**, with the launch-derived
0.001 s integration interval. Its complete 112.596-second script traveled
9.251 m, passed 9/9 native checkpoints (maximum 0.152 m), and had zero conservative
overlap samples. Canonical/native error peaked at **0.243 m XY / 2.50 degrees**,
versus the earlier 18.308 m / 30.55 degrees. One acquisition-TF rejection and
DEGRADED health intervals remain. The bag contains 112,597 active-window IMU
samples with exact 1 ms acquisition spacing; this is recorder coverage, not proof
that Point-LIO integrated every sample.

This supports correcting acceleration sampling as a localization remedy. It is
one live run with a different realized feedback trajectory, not a matched
Point-LIO replay or general 1,000 Hz acceptance. Correcting position did not
repair stock perception coverage: the pebble confirmed in only 1/198 visible
near-field scans and the formerly hidden box in 0/63 (it confirmed farther away).
The smaller-voxel candidate's peak XY error was **33,170.9 m** and route checks
failed; all evidence is retained. Its mostly HEALTHY diagnostics demonstrate
why freshness is not an accuracy check.

A matched-input sampling check used **the same saved 1,000 Hz trajectory** and
native orientation in every case. Pure inertial integration peaked at 0.252 mm
XY error using full-rate samples; taking instantaneous 100 Hz samples at ten
different phases produced peak errors from **2.396 to 15.732 m**. Averaging each
complete ten-sample block in body axes and retaining 100 Hz output reduced the
peak to **2.673 mm**. This isolates acceleration aliasing in the recorded inputs
without changing the trajectory. It is not a Point-LIO replay or an implemented
runtime averaging node; native orientation was used for scoring. Sampling faster
and preserving interval acceleration when producing 100 Hz messages is therefore
a concrete next localization candidate if the 100 Hz output decision is retained.
Timestamp, frame, attitude-change, missing-sample and covariance behavior would
need an explicit contract and estimator/runtime tests before adoption.

## Recommendation and verification

Use 360x41 as the concrete **test-only perception improvement candidate** for
review. It improves sampling without weakening height/support requirements and
met freshness in the measured debug-off run. The 20 mm / 40 mm coverage gaps,
GPU edge errors, 2–5+ m objective and hardware workload remain open. Denser inputs
that fail freshness and the 50 mm localization voxels are rejected candidates.
The 360x41/1,000 Hz combination was not run. Any default adoption must preserve
the earlier 100 Hz decision or explicitly revise it after review.

Fresh regression covered `rover_control`, `rover_localization` and
`rover_perception`: **174 reported tests, zero errors/failures/skips**. These are
the three packages defining test suites; `point_lio` defines none. The command
also listed nonexistent `rover_description`; colcon warned and ignored that
name. No fourth package test run is claimed. The empty-build-type configure
selected `RelWithDebInfo` as intended. The old immediate-map marking gate and
clearing/pass-over gates remain unresolved; none of these runs supersedes them.

## Reproduction and evidence

Inside the sourced container, from `Rover/`:

```bash
colcon build --base-paths src --packages-select rover_perception --executor sequential
source install/local_setup.bash
python3 tests/perception/diagnose_detection.py artifacts/perception/lawnmower/run-4
python3 tests/perception/run_validation.py --stage sampling --scenario stationary \
  --output artifacts/perception/diagnosis/new-stock
python3 tests/perception/score_sampling.py artifacts/perception/diagnosis/new-stock

python3 tests/perception/run_validation.py --stage lawnmower --scenario lawnmower \
  --lawnmower-heading-script --no-debug-clouds \
  --lidar-config tests/perception/fixtures/lidar_sampling_360x41.yaml \
  --output artifacts/perception/diagnosis/new-360x41
python3 tests/perception/score_lawnmower.py artifacts/perception/diagnosis/new-360x41
```

`--lidar-config`, `--imu-config` and `--localization-sim-params` copy experimental
inputs into the recording and leave source defaults intact. `--no-debug-clouds`
retains statistics but disables optional category/filtered/plane streams for a
lighter workload. Debug-off unconfirmed observations cannot distinguish A from C
without retained/category points; the scorer labels them unconfirmed without
category streams rather than attributing them to height/support. This label was
clarified after scoring without changing counts or verdicts; the local
`label-clarification.json` records that change. The general F scorer requires
category streams; use the
sampling scorer for debug-off sampling trials. Each output directory must be new.

Local ignored evidence lives under `Rover/artifacts/perception/diagnosis/`.
Interrupted and shutdown-failed trials remain failures. Two static placements
are a sampling characterization, not general detection or stopping acceptance.
`diagnosis-results.json`, `unmatched-near.json`, `imu-sampling-comparison.json`
and per-run summaries preserve the numeric results. `source-manifest.json`
records source/evidence hashes; `environment-final.json` records aarch64,
installed versions, optimized build type and binary hashes. Recordings are local
and ignored, not guaranteed in a fresh clone. About 4.5 GiB of new evidence is
retained. All experiment processes exited and the container's original stopped
state was restored. No commits, pushes or default sensor/policy adoption.
