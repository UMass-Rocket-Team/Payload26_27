# Navigation D: disarmed wheel-aid qualification diagnosis

Later continuation: see the [bounded repair report](navigation_component_d_wheel_repair_report.md)
for the authorized startup, sparse-normal and executor changes and their current
validation. The diagnosis and failed attempts below remain unchanged.

December 23, 2026 (artifact timestamps are UTC). **D remains PARTIAL / not
accepted. No wheel-aid repair or motion acceptance is established.** The user
authorized continuation from the failed [first implementation gate](navigation_component_d_wheel_aid_report.md).
This checkpoint completes its bounded timing/input/geometry diagnosis and stops
before a revised admission/geometry candidate or any lane, turn or full route.

## Findings

There are separate startup and geometry problems. The input profile can fail
before any filter integration, without concurrent regression work. One complete
instrumented input window passed, but the raw-scan qualifier still rejected every
registration and applied no wheel updates. Therefore removing contention alone
does not establish a working candidate.

| Complete attempt | Result and scope |
| --- | --- |
| `candidate-v3-serial-1` | Existing five-patch v3 binary; **FAIL** at startup: `filter IMU buffer overflow`. No integration intervals or canonical samples. Its entire 100 s readiness timeout is retained. |
| `candidate-traced-1` | Timing-only diagnostic v1; predefined disarmed **input PASS**, 15.231–24.246 s. Geometry unavailable on all 85 attempts across the complete recording; zero updates. |
| `candidate-traced-2` | Timing-only diagnostic v2, adding cloud-receipt logging; **FAIL** at startup: `future IMU expired`. No integration intervals or canonical samples. Its entire 100 s readiness timeout is retained. |

Trials were serial in ROS domain 219, with unique Gazebo partitions and seed 42;
twelve driven rollers, motor response off, and the existing rich headless scene.
No compiler, patch regression or offline replay ran concurrently with a trial's
qualification attempt. No action servers were started, no action requests or
arm operations were issued, and recorded selected/downstream velocities were
zero. Truth and physics recordings remained passive/offline.

### Startup clock evidence

In `candidate-traced-2`, the first received IMU is stamped **0.995 s** while
the estimator's local simulation clock is **zero**. After that receipt, 1,492
completed main-loop spans still see zero clock, through **341.090209 ms** of
elapsed wall time. The clock then advances to 1.250 s. The first drain attempt
occurs **342.217375 ms** after receipt, exceeding the unchanged **150 ms**
budget. The first latched error is `future IMU expired`.

The main loop continues running during the wait. Across this attempt, maximum
main-loop duration is 6.634039 ms; no scan registration or filter integration
runs. This failure is an input-admission/clock-startup ordering problem, not
registration consuming the main thread. The runtime correctly withholds output
after its availability contract fails. The underlying DDS/time-source discovery
delay has not been uniquely isolated.

The original uninstrumented v3 retry instead reaches its filter-buffer limit
before producing odometry. Its binary lacks per-buffer and cloud-receipt traces,
so the exact triggering occupancy and sensor ordering cannot be reconstructed
from that attempt. Its receive-to-first-drain delay is only 0.163708 ms and
intake queue maximum is 8: distinguish the **filter buffer** from the separate
**intake queue**. This result does not establish the cause of the older v1
intake overflow under concurrent patch tests.

Receive/drain logs continue after an availability latch. Their counts do not
prove filter acceptance or integration. In particular, the later queue maximum
of 256 in traced attempt 2 is not its first latched failure.

### Passing input window and processing budgets

The full predefined window in `candidate-traced-1` lasts **9.015 s**:

- **9,016** native acquisitions, received and drained with no missing samples or
  duplicates; maximum native acquisition gap **1 ms** and zero future callbacks.
- Maximum ROS acquisition age **39 ms** and receipt-to-drain age
  **46.953398 ms**; intake maximum **38 / 256** across the attempt.
- **9,115** integration intervals cover the window exactly, with no negative
  intervals, gaps or overlaps. Maximum held-input age is approximately
  **1.000001 ms**. Interval count is not receipt count.
- The recorded filter-buffer maximum is **103 / 256**.

Across the complete attempt, registration takes at most **5.025113 ms** wall
time (1.028542 ms thread CPU in that span); filter-scan processing at most
**46.576066 ms**; and a main loop at most **48.549436 ms**. These measured
durations fit the fixed 150 ms budget in this run. They do not bound behavior
under other loads or explain the original uninstrumented overflow.

This PASS is the scorer's **input-fidelity** result, not overall wheel-aid
qualification. Geometry never becomes available and no observation is applied.
One receive at teardown has no corresponding drain in the complete recording;
it is outside the predefined input window. No whole-recording lossless
integration claim is made.

### Reproduced raw-scan rejection

An offline C++ probe invokes the **unchanged original PCL qualifier** and
separately inspects the same nearest-neighbor normal construction. SHA-256 checks
validate each decoded raw CDR against its retained cloud manifest. Every one of
the original **39** and new **85** registration attempts reproduces the recorded
match count exactly: **172 / 554**, approximately **31.05%**, below the existing
35% requirement (at least **194** matches).

For every inspected anchor, normal selection produces:

| Normal construction outcome | Points |
| --- | ---: |
| Eight-neighbor radius exceeds 0.75 m | 224 |
| Insufficient neighborhood rank | 68 |
| Neighborhood fails planarity | 90 |
| Usable normals | 172 |

At the identity linearization, the matched subset's normal-equation eigenvalues
are approximately **8.842, 15.314, 116.829, 145.987, 176.025, 772.020**. The
minimum/maximum ratio is **0.011453**, above the existing `1e-5` conditioning
guard. This diagnostic is computed independently of the original early coverage
rejection; it is **not** an accepted ICP solution or a qualified uncertainty
bound. It establishes that lack of directional support is not demonstrated by
this particular rejection. Normal-neighborhood support and coverage are the
measured immediate blocker.

The first pair's anchor is reconstructed as the latest recorded cloud at least
270 ms before its end; later anchors are the previous attempted ends. Exact
match counts reproduce, but original first-anchor identity was not logged.
These are stationary recordings, not qualification against sliding, slip,
dynamic objects or hardware noise. Neither the coverage nor conditioning guard
was lowered, and no velocity observation was injected offline or at runtime.

## Changes, verification and retained evidence

Runtime source changes are **diagnostic-only**, in a new ignored source/build/
install tree. They measure main-loop, callback-spin, drain, registration and
filter spans using steady time and thread CPU time; trace filter-buffer sizes;
and, in timing v2, log raw-cloud callback stamps. No scheduling, capacity, age,
normal-selection, filter-update or default policy changed. Instrumentation can
affect scheduling; the two diagnostic binaries are distinct from reviewed v3.

The existing three scan-motion GTests pass again, including translated geometry,
zero-wheel sliding evidence, and floor-only/missing-cloud rejection. Both timing
patches dry-run cleanly against the preserved reviewed source. All 124 recorded
registration attempts reproduce their match count. These checks do not qualify
a revised detector; none was implemented in this checkpoint.

The first isolated build unintentionally used parallel compiler jobs despite
package-level sequential execution. It was stopped under memory pressure; its
log is retained. Subsequent builds set both `MAKEFLAGS=-j1` and
`CMAKE_BUILD_PARALLEL_LEVEL=1` and finish. Builds precede runtime trials.

Ignored local evidence root, unavailable in a clean clone:

`Rover/artifacts/navigation/d-wheel-qualification-20261224T004049585798Z/`

Start with the three `*-score.json` and `*-audit.json` files;
`original-geometry/report.json`, `traced-geometry/report.json`;
`binary-manifest.json`; and `preservation-check.json`. Reproduction tools are
`audit_disarmed.py`, `analyze_geometry.py`, `geometry_probe.cpp` and its CMake
source. Complete trial data, copied binaries/sources, timing CSV, build logs,
GTest XML, `timing-v1.patch`, `timing-v2.patch` and source hash manifests remain.
Timing v1/v2 patches apply to the original five-patch reviewed source, not on
top of each other. Each trial retains its own binary and estimator source; the
shared diagnostic build/install ends at timing v2.

The main baseline binary still has SHA-256
`f640049fcdba84effad590898686e4694a747501b01941f99173c28edc63a695`.
Its host-resolved path is `Rover/build/point_lio/pointlio_mapping`; installed
container paths can be symlinks that do not resolve from the host.

All 288 inventoried outer files and 77 vendor files, including original vendor
generated logs, match their initial hashes before this documentation update.
Only this report and links in the existing wheel-aid report/velocity handoff
change afterward. Earlier navigation evidence remains; the separately
user-authorized storage cleanup removed historical non-navigation raw data,
not these diagnostic inputs. The two failed attempts also retain cleanup
`revoke` rejection (`expired or future control request`); their process teardown
completes. Existing command-clock/lifecycle findings are not cleared here.

## Next bounded candidate and review boundary

Review a **startup-admission and normal-estimation repair** before motion:

1. Specify an explicit unavailable startup state until the local clock and
   fresh sensor streams form a valid initial epoch. State exactly when input
   admission begins, how pre-admission data are accounted for, and how the filter
   is initialized. Keep all queues bounded, preserve the 150 ms/256 limits, and
   never present discarded startup data as received/integrated qualified input.
   Test delayed/absent clock, delayed LiDAR, overload and epoch reset; recording
   must cover the complete attempt, including startup failures.
2. Repair normal-neighborhood construction for the actual sparse scan pattern,
   rather than reducing the 35% coverage requirement. Preserve the conditioning,
   residual, displacement and uncertainty guards. Demonstrate that additional
   matches come from supported planar neighborhoods, with floor-only, edges,
   outliers, missing geometry, sliding and slip counterexamples. Static Hessian
   rank alone cannot qualify rest or justify a new observation.
3. Run serial disarmed input **and** geometry qualification on the resulting
   exact binary. The current fidelity scorer reports input PASS even when zero
   registrations succeed; that result alone must not authorize motion. Define
   explicit geometry/evidence availability criteria before the next retry.

The next candidate is not implemented or accepted by these diagnostics. Stop
for this review; no lane, isolated turn, whole route, default adoption or E/F/G
follows from the one input PASS. Original navigation, stopped, timestamp,
command-authority, TF-owner and perception-clearing contracts remain unchanged.
