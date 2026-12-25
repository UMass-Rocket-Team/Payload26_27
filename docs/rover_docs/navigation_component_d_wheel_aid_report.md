# Navigation D: first wheel-aid implementation gate

Latest continuation: the [bounded repair report](navigation_component_d_wheel_repair_report.md)
records the authorized admission, geometry and executor repairs. This original
first gate remains a failed attempt.

Later checkpoint: the authorized serial disarmed diagnosis is complete; see the
[qualification report](navigation_component_d_wheel_qualification_report.md).
It retains two new startup failures and one input-only PASS with no qualified
geometry or wheel updates. Its next-candidate review supersedes the final
decision section below. This first gate's failed result remains unchanged.

December 23, 2026. **First gate FAIL before motion; D remains PARTIAL / not
accepted.** The user approved the default-off implementation and its bounded
first gate after the [velocity handoff](navigation_component_d_velocity_fix_handoff.md)
and design brief. This checkpoint implements that candidate, retains a passing
baseline input check and a failed candidate input check, and stops for review.
No first lane, isolated turn, full route, default adoption or E/F/G acceptance
follows from these results.

## What changed and why

Point-LIO's internal velocity can remain biased while the physical rover is
stopped. Correcting only outgoing twist would leave that filter state wrong.
The candidate instead adds a dedicated full-state measurement operation to
`kf_input`, preserving Point-LIO pose output and the existing body adapter.
The existing LiDAR update only uses the first twelve state columns; it cannot
accept a velocity Jacobian simply by appending wheel rows.

The default-off data flow is measured joint velocities and model geometry ->
bounded evidence -> qualified observation -> filter state/covariance -> existing
enriched IMU odometry -> existing canonical body odometry/TF. It consumes no
commands, wheel-odom substitute or simulation truth. No new canonical publisher
or TF owner is introduced.

- **Slow travel:** a scalar signed forward-speed observation. The 0.005 m/s
  approach remains nonzero. There is no inferred lateral/vertical zero merely
  because wheel encoders measure forward motion.
- **Rest:** a three-component zero-linear-velocity observation requires stronger
  wheel, gyro and raw-LiDAR motion qualification. Missing or rejected geometry
  makes this observation unavailable. Rest evidence is a provisional bounded
  simulation classification, not mathematical proof of exactly zero motion.
- **Independent motion check:** raw instantaneous scan pairs are registered
  without a filter pose, wheel or command prior. Point-to-plane matches,
  geometric conditioning, residual and displacement bounds gate the result.
  Flat ground alone fails the deterministic geometry test. This check is a
  veto, not an independently published odometry stream or map.
- **Filter operation:** the observation includes the model-derived IMU/body
  rotation and lever arm. Its attitude, velocity and gyro-bias Jacobian is
  checked against actual vendor `boxplus`. Covariance intersection addresses
  unknown prior/measurement correlation; Joseph-form covariance and the SO(3)
  reset follow injection. Invalid covariance or excessive correction rejects
  atomically. These mathematics do not make an incorrectly qualified slip
  measurement valid, nor guarantee attitude/bias recovery.

Wheel observations consume disjoint acquisition windows, retain original
timestamps, require advancing receipt dwell, and cannot be reused after a
rejection. Missing joints, same-side disagreement, gaps, transitions, body
sliding, turns, uncertainty, stale/future data and epochs can reject aiding.
Numerical qualification settings are experimental, including 0.04 m/s maximum
wheel speed, 0.0001 m/s rest wheel bound and 0.002 m/s upper LiDAR rest bound.
They are not hardware calibration or changes to navigation's stopped criteria.

The opt-in input profile uses a 1,000 Hz sensor and 0.001 s estimator interval.
A separate IMU callback group/executor feeds a 256-entry intake; validated data
is transferred to the existing filter on its processing thread. Acquisition
cadence, a 150 ms age budget and bounded filter buffers are checked. Unvalidated
intake may wait within that fixed budget for the local `/clock` update; no
future sample is supplied to the filter callback. A latched input failure
suppresses odometry publication, so existing downstream freshness guards see
localization as unavailable. It does not silently skip a missing input and
continue claiming qualified output.

Both feature parameters default false. Candidate construction adds no worker,
subscription or diagnostic files with both disabled. The original installed
baseline binary remains unchanged, SHA-256
`f640049fcdba84effad590898686e4694a747501b01941f99173c28edc63a695`.

## Source and integration

Paths relative to `Rover/`:

| Area | Files |
| --- | --- |
| Estimator integration/helper/runtime | `patches/point_lio/0004-add-opt-in-wheel-velocity-measurement.patch` |
| Bound original LiDAR queue during validation/input failure | `patches/point_lio/0005-bound-validation-lidar-failure-buffer.patch` |
| Exact reviewed vendor stack | `scripts/localization/apply_point_lio_patches.sh` |
| Deterministic helper/filter and geometry tests | `tests/localization/test_wheel_measurement.cpp`, `test_scan_motion.cpp` |
| Package test registration | `src/rover_localization/CMakeLists.txt`, `package.xml` |
| Prefix upgrade/preservation regression | `tests/localization/test_patch_helper.py` |
| Explicit fidelity/lane/left/right fixture | `tests/navigation/run_wheel_aid_gate.py` |
| Offline fidelity and prospective motion scorer | `tests/navigation/score_wheel_aid_gate.py` |

The vendor is still pinned to `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`.
Its final source matches the five reviewed patches. Sequential temporary-index
validation supports patches that depend on an earlier patch's added context;
exact-prefix and unrelated-edit rejection are preserved. No blanket vendor
reset or cleanup was used.

The first-lane runner uses the original `SegmentTracker` with a one-lane 2.4 m
route, preventing dispatch of a later connector or Spin. Turn modes use the
existing isolated pivot tracker. Motion requires a matching passing fidelity
report; turns additionally require a matching passing lane report. The motion
paths and their prospective physical scorer were **not exercised** at this
checkpoint. Python compilation is not motion-path validation.

## Measured gate results

Serial ROS domain 219 / unique Gazebo partitions / seed 42. Twelve driven
rollers, motor response off, instantaneous simulation LiDAR, synthetic
known-free Nav2 fixture. Truth/physics recordings are offline only. Real
perception and hardware were not running.

| Trial | Result |
| --- | --- |
| `baseline-fidelity-1`, aiding disabled, qualified intake enabled | **PASS** for its predefined disarmed input window |
| `candidate-fidelity-1`, aiding enabled | **FAIL** before the qualification window could start; fresh stationary readiness times out |

The baseline window is **16.817–25.964 s**, 9.147 simulation seconds:

- **9,148** native IMU acquisitions, all received and drained without missing
  samples or duplicates; maximum acquisition gap **1 ms**.
- Callback maximum acquisition age **30 ms**; receipt-to-processing maximum
  **38.510517 ms**; maximum intake queue **92 / 256**; zero future callbacks.
- **9,250** recorded integration intervals cover the whole 9.147 s window
  without negative intervals, gaps or overlapping positive intervals. Maximum
  held-input age is about **1.000001 ms**. Counts of intervals and sample
  receipts are distinct measurements.

The complete failed candidate attempt is retained, without selecting a later
passing interval:

- **17,148** receive events with 1 ms acquisition gaps. The intake reaches
  **256 entries**; the first full-queue receive stamp is **13.551 s**. Runtime
  logs latch `IMU intake overflow` and canonical output stops after **13.182 s**.
  The 17,114 logged drain attempts include attempts after the failure; they
  are **not** proof that all those messages entered or advanced the filter.
- **39 / 39** raw registration attempts are unavailable. Each reports **172**
  correspondences from **554** usable points, below the proposed 35% coverage
  requirement (at least 194). No geometric conditioning result is established
  because this check rejects earlier. This does not prove that the scene is
  inherently unobservable or justify lowering the coverage threshold.
- **Zero wheel updates** are applied. There is no measured velocity improvement,
  runtime zero-detector qualification, action success or stopped acceptance.
- Patch-helper clone tests overlapped the candidate trial. That is recorded as
  compute/discovery contention, not excluded from the failed result. The exact
  scheduling cause of the overflow is **not isolated**; it cannot yet be blamed
  uniquely on the new registration work.

The candidate failure stops the gate before motion. No command-based rest,
truth injection, timestamp allowance, timeout extension or threshold relaxation
was used to get past it.

## Verification and repaired development failures

Final deterministic checks: **27 GTest cases** pass: 14 measurement/filter,
3 raw-scan and 10 existing body/native-output cases. Four CTest registrations
wrap those same cases, not additional independent scenarios. The final
five-patch workflow passes **12 pytest cases** in 101.70 s; its final result is
retained in `patch-tests-4.log`. Together these are 39 cases, not 39 physical
scenarios. The final estimator build succeeds with the guarded source.

The filter tests include actual-manifold Jacobian/reset finite differences,
atomic rejection, nonidentity mounting/lever arm, covariance validity and
covariance-intersection bounds with correlated prior/measurement errors.
Evidence tests distinguish slow/reverse motion from rest, reproduce the known
0.0102187584 m/s false-rest counterexample, and exercise disagreement, sliding,
missing geometry, time, epoch and buffer rejection. The older recordings do
not retain these new raw-scan registration inputs, so their entire sensor-level
rest qualification cannot be replayed from the old pose/wheel summaries alone.

Retained development failures include a missing test include dependency,
premature test invocation before its target finished building, and dependent
patch validation that initially checked every patch against the unchanged
index. The dependency and patch ordering are repaired. Parallel compiler
memory pressure caused an isolated rebuild to be stopped; serial builds
complete. No dependency or image installation was required.

Post-trial source review adds strict raw-cloud field/layout checks and patch
0005's bounded LiDAR failure path. The latter prevents stock LiDAR buffering
from growing after the opt-in IMU profile becomes unavailable. These are
source guards, not a claimed repair of the measured intake overflow or rejected
geometry. Final guarded source is built separately; it has no additional
physical trial. Binary identities below preserve that distinction.

Original navigation guards remain 0.05 m / 5 degrees; full stationary norms
0.01 m/s / 0.03 rad/s; advancing acquisition-and-receipt dwell 0.2 s; settle
deadline 3 s. Defaults, command authority, gateway limits, canonical frames,
perception clearing and route requirements are unchanged.

## Evidence, preservation and restart

Ignored local root, unavailable in a clean clone:
`Rover/artifacts/navigation/d-wheel-aid-20261223T170449605023Z/`.

Initial branch `navigation`, HEAD `6e0f3baa5a75cfb498319a7bc61baa72c1a2052c`.
Initial status/diff/untracked inventories, 281 outer and 73 vendor file hashes,
and before-copies preserve the two pre-existing documentation changes and
reviewed vendor prefix. Earlier evidence roots are retained. No commit, reset,
dependency install, image change or deletion of prior evidence occurred.

Key evidence is `baseline-fidelity-1-score.json`,
`candidate-fidelity-1-score.json`, `candidate-fidelity-1-audit.json` and its
reproducible audit script; both complete trial directories; raw cloud CDR files,
joint/canonical/native/IMU/physics recordings and cleanup; build logs;
`final-unit-tests.log`, GTest XML, patch pytest logs; and final preservation and
process/container audit. `COLLECTED` in the baseline trial is collection status;
the separate score establishes its limited input PASS.

Both physical trials use archived **v1** binary SHA-256
`d001f1e44646236f01c87a4ebd99034b6ca58ab2e0afac3d2e8849849bbf7318`.
Each trial retains that executable. `tested-v1-0004.patch` identifies its source
delta from the original three-patch prefix. Later compiled versions are
archived under `binaries/`, with `binary-manifest.json`; do not assume the last
`candidate-install` executable is the one used by the recorded trials.
The final compiled **v3** binary (five patches) has SHA-256
`20f25229ab14b57a57db83e6b2ba4c55999382877231264d71e10e942d907a38`.
It is build-checked, not runtime-qualified by either v1 recording.

There is one preservation limitation: baseline v1's vendor-style generated
`Log/*` files in the isolated source were overwritten by the next trial before
they were copied. Its separate fidelity CSV, canonical/native/physics data,
raw clouds and process logs remain. Candidate generated logs are archived;
the runner is repaired to retain these files after cleanup on future runs.
The original imported vendor's three generated logs and the installed baseline
binary are unchanged. Do not claim all baseline auxiliary logs were preserved.

Before a later authorized retry, read this report, inventory current dirty
state, preserve it, and use the existing Jazzy container and isolated source /
build / install paths. Source `/opt/ros/jazzy/setup.bash` and
`/workspaces/Payload26_27/Rover/install/local_setup.bash`; use
`colcon --base-paths src` with explicit package selection for ordinary package
checks, or the explicit artifact-local source path for the isolated estimator.
Use serial compilation on this machine. Never source an old fixed-calibration
diagnostic overlay or run simultaneous Gazebo trials.

## Exact next decision

Review whether to continue **disarmed input/evidence qualification only**:
instrument main-loop, `/clock`, callback, queue and registration durations;
reproduce without concurrent regression work; explain the overflow against
the fixed age and capacity budgets; and diagnose raw correspondence coverage
and directional observability using the newly retained scans. A revised
qualifier or scheduling policy needs explicit evidence and repeatable tests.
Do not simply enlarge the queue or lower the geometric guard to produce a PASS.

Only after a reviewed candidate input/geometry qualification passes should
the first lane and isolated turns be attempted. Their original success,
estimated stopped feedback, actual motion and whole stopped window must be
scored separately. The simulation-clock command race, lifecycle intermittency
and original C&C regression remain independent unresolved D findings. No
full route or default adoption is authorized by this failed checkpoint.
