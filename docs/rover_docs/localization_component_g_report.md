# Component G — final review report

Updated December 7, 2026. **Characterization is assembled for final review;
mission acceptance remains unresolved.** Algorithm improvements were explicitly
deferred by the lead. No accuracy/resource threshold, dependency change or
degraded-driving policy is adopted here.

The scoped build passed. The initial workspace regression has **one C&C logging
assertion failure**, also counted through its CTest wrapper. One unchanged
diagnostic rerun passes, but its cause remains unresolved and the initial full
suite remains failed. The separate sensor/localization suite passes **94 tests**
with **11 expected opt-in Gazebo lifecycle skips**. Do not describe this as an
all-green regression checkpoint.

## Scope and evidence

| Stage | Measured disposition |
| --- | --- |
| G1 truth | Native Gazebo 3D body truth independently audited; one-way test bridge; truth never enters estimator/TF |
| G2 scenarios | Six short cases, profiler smoke and 900-sim-second straight baseline characterized; physical square closure absent |
| G3 scoring/resources | Full 3D absolute/RPE/heading/drift/coverage metrics, CPU/RSS and delivery observations; map eviction/backlog unmeasured |
| G4 selective replay | All 1,771 IMUs / 201 clouds in one bag reach fresh estimator callbacks; comparable short output; raw recording gaps retained |
| G5 faults | Drop/delay/wrong-frame and accelerated-input behavior characterized; wrong-frame output gating and stress callback loss unresolved |
| G6 report/regression | JSON/CSV and trajectories generated from hash-verified retained data; build passes, initial regression failure retained; stop for review |

Runtime measurements are from the ARM64 development VM, ROS 2 Jazzy / Gazebo
Harmonic. Point-LIO remains pinned to
`a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`, with approved patches 0001/0002/0003.
IMU stays **100 Hz / 0.01 s**; LiDAR stays **11 Hz**, without per-point time.
Sensor mounts/extrinsics come from the authoritative expanded model. C&C still
uses `/rover/cmd_vel` through the sole C++ gateway; the body converter alone owns
canonical `/odom` and `odom -> base_link`. Wheel feedback remains independent.

G6 began at clean commit `1b39cdf` (`Add testing for localization`), which includes
the preceding G work. Existing **85** production/config/dependency fingerprints
match the earlier baseline. G6 adds an offline report generator and documentation;
it does not change production code/configuration or rerun the long simulation.

## Accuracy and coverage

All errors use full 3D native body truth, original acquisition stamps, one initial
rigid alignment per independent frame at a common supported time, and the
existing **20 ms** interpolation bound. There is no trajectory fit. Unmatched,
prealignment and unsupported RPE samples remain counted in the machine report.

| Scenario | Actual travel (m) | LIO position RMSE (m) | Wheel position RMSE (m) | LIO final error (m) |
| --- | ---: | ---: | ---: | ---: |
| Rich stationary | 0 | 0.000234 | approximately 0 | 0.000236 |
| Rich maneuvers | 1.759 | 0.011025 | 0.057942 | 0.005370 |
| Rich nominal square | 2.774 | 0.013908 | 0.381833 | 0.002773 |
| Sparse maneuvers | 1.764 | 6.270074 | 0.056395 | 7.826403 |
| Featureless maneuvers | 1.756 | 0.239270 | 0.048328 | 0.366965 |
| Rich maneuvers repeat | 1.750 | 0.011494 | 0.056440 | 0.006241 |
| Profiler smoke | 0.559 | 0.009512 | 0.050731 | 0.009520 |
| Long rich straight | 130.055 | 7.034748 | 0.000224 | 14.123612 |

The nominal square's actual endpoint separation is **0.672 m**, with about
**288.884°** accumulated heading change. Timed square requests did not produce a
physically closed square, so closure-error coverage remains absent. Same seed,
world and script do not imply identical traveled motion: the existing command
source runs on wall time while physics uses simulation time.

Long observation covers **900 simulated seconds**. Maximum/final LIO error is
**14.126 / 14.124 m**, dominated by **+13.717 m** final height error; the native
body remains level. One-second LIO translation RPE RMSE is **0.019619 m** over
9,852/9,901 supported pairs. Wheel straight-line accuracy does not establish
turn/slip calibration or hardware accuracy. Sparse and featureless degradation
are retained, not relabeled as accuracy passes.

[Short XY trajectory projections](../../Rover/artifacts/localization/g6/report-final/short-trajectories.png)
and [long XY/XZ projections](../../Rover/artifacts/localization/g6/report-final/long-trajectories.png)
show received trajectories after the initial alignment. Axes differ by panel;
short plots show XY only, while reported errors remain full 3D. Connected samples
do not establish continuous delivery. Retained
[long position error](../../Rover/artifacts/localization/g3/long-position-error.png)
and [process resource plots](../../Rover/artifacts/localization/g3/long-resources.png)
provide the time-domain detail.

## Resources, delivery and fault boundaries

Long-run estimator CPU averages **40.926%**, with **54.983%** maximum one-second
sample and **173.273 MiB** peak RSS. CPU normalization is one logical core = 100%.
Gazebo CPU averages **61.175%**; recorder CPU **42.151%**, with about **1.25 GiB**
peak capture memory from retained raw evidence. Recorder final JSON serialization
is outside that capture-phase profile. Observed simulation real-time factor is
**0.963**. These are VM process measurements, not map size or Pi feasibility.
Actual travel/RSS do not prove map eviction; retained map points, confirmed
eviction, internal backlog and complete long-run estimator ingestion remain
unmeasured.

Long moving gaps reach **454 ms canonical**, **721 ms wheel**, and **740 ms ROS
truth**. Native truth remains 50 Hz. These later gaps are distinct from F's
accepted startup-only timing deferral. Sensor observer IMU/cloud gaps reach
**780 / 454 ms**. Clock-sampled freshness fractions omit intervals without clock
callbacks and are not continuous uptime. Latest-clock age also does not isolate
transport/processing latency or prove callback receipt.

G4's fresh replay receives all **1,771 recorded IMUs / 201 clouds**, with exact
observer sensor-field/point-byte identity, existing native callback counts and
final stamps, no rejection/resend/restamp. It emits **190 canonical estimates /
190 exact TF matches**. Replay versus recorded live position RMSE is **1.992 mm**
over 170 common samples. The bag itself has a **270 ms** IMU gap; six clouds
precede first output and five later cloud stamps have no output. Callback
delivery is not individual filter integration or a live-throughput guarantee.

G5's four three-wall-second stationary input faults preserve healthy raw sensors
and wheel feedback. Drop/delay makes estimate readiness unavailable. Invalid
IMU/LiDAR frames fail on-demand health, yet native/canonical outputs remain
fresh. Startup health is one-shot; there is **no continuous input-health/output
gate, command stop, fallback or approved recovery policy**.

One requested-10x replay achieves **3.468x** and receives only **1,753/1,771 IMU
callbacks**, despite complete independent observer receipt. All **201 clouds**
and **190 outputs** still arrive, with apparent age **0.005–0.110 s** against the
latest published replay clock. Fresh-looking output does not prove complete
ingestion. The short stress does not establish a hardware saturation limit or
identify a CPU/DDS/scheduling cause. No corrective tuning was undertaken.

## Final checks and reproduction

| Fresh G6 check | Actual result |
| --- | --- |
| Scoped C++17/assertions build | 3 packages finished, exit 0 |
| Scoped sequential colcon test | Exit 1; one unique `test_gateway_event_logs` assertion expects one timeout deceleration, observes two |
| `colcon test-result --verbose` | 66 reported tests, 0 errors, 2 failure entries (underlying case and CTest wrapper), 0 skipped |
| Separate sensor/localization pytest | 94 passed, 11 opt-in lifecycle skips, exit 0 |
| One diagnostic gateway-case rerun | 1 passed unchanged, full child output retained; initial failure remains unresolved |
| Evidence fingerprints / Python syntax / whitespace | Verified; no production changes |

The original failure is preserved in `g6/colcon-test*.log` and copied XML results.
The diagnostic rerun only captures child output after shutdown and uses the same
assertion/configuration. No gateway source/test assertion was changed, no broad
suite was repeated to obtain a green result, and no timing root cause is claimed.
G6's skipped opt-in lifecycle cases have earlier E/F evidence; they are not fresh
G6 runtime passes. GUI interaction was previously reviewed and is not rerun.

From the normal sourced Jazzy/Rover container, repository root:

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
cd Rover
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --base-paths src \
  --executor sequential --symlink-install \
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
  Rover/tests/localization/test_localization_bag.py
MPLBACKEND=Agg python3 Rover/tests/localization/report_localization.py \
  --output Rover/artifacts/localization/g6/report-NEW
```

The report generator requires retained G2–G5 evidence and G6 check files; it
rejects missing/changed evidence and requires a new output directory. It does
not synthesize measurements. See the [test README](../../Rover/tests/localization/README.md)
for exact scenario, selective record/replay and fault commands. Actual command
arrays/cwd, platform/package versions and measured exits/timings are saved in
`g6/checks.json`; source and output manifests accompany the artifacts.

Primary machine outputs are
[report.json](../../Rover/artifacts/localization/g6/report-final/report.json),
[scenario CSV](../../Rover/artifacts/localization/g6/report-final/scenario-metrics.csv),
[replay CSV](../../Rover/artifacts/localization/g6/report-final/replay-comparison.csv)
and [fault summary](../../Rover/artifacts/localization/g5/summary.json).
Bags, captures, figures and machine outputs remain Git-ignored local evidence,
so a source-only clone does not contain this measured dataset.

## Final review disposition

G's reporting work is ready for review. **Do not declare mission/hardware
acceptance or all regressions passed.** Outstanding criteria include the C&C
logging regression, mission accuracy/resource tolerances, sparse/long drift,
actual closed-path and map-eviction coverage, continuous health/output policy,
ingestion under stress, moving delivery gaps, calibrated covariance and physical
encoder/slip behavior, and Pi/outdoor measurement. D2 sampling/tuning and the
unadopted map/controller experiments remain deferred. Optional uneven terrain
was not tested. No next architecture, fallback, GPS/fusion, navigation or
mission-manager work is started. No commit, push, PR or merge is authorized.
