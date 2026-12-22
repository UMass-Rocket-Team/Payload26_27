# Navigation Component A gate report

Date: December 22, 2026. **PASS — deterministic Component A checks; STOP for
lead review.** This is an implementation checkpoint, pending lead acceptance.
Component B has not started. The approved [design/handoff](navigation_mvp_handoff.md)
remains the scope and acceptance authority.

## Baseline and implementation

Started from clean branch `navigation`, HEAD
`ad239a00c62538a45ba5dedce471fdfed4203a79`. No `AGENTS.md` was found at the
repository/ancestor levels or beneath `Rover/` and `docs/`. Existing tracked
files remain unchanged. Localization, TF ownership, perception, drivetrain,
manual/script C&C, sensor defaults and opt-in motor-response experiments retain
their baseline behavior. No configuration was promoted.

The new `rover_navigation` package uses the existing C&C
`ament_cmake_python` package pattern. Geometry and reference guards are pure
Python; ROS conversion is a separate module. This is a library-only A gate:
there is no running node or drivetrain connection. Future callers must supply
canonical evidence and schedule freshness checks. No permanent mission API was
introduced.

Exact new files, relative to repository root:

| File | Purpose |
| --- | --- |
| `Rover/src/rover_navigation/CMakeLists.txt` | Python package/config installation and two registered pytest suites |
| `Rover/src/rover_navigation/package.xml` | Explicit existing build/runtime/test dependencies |
| `Rover/src/rover_navigation/README.md` | Internal calling, timestamp and reset responsibilities |
| `Rover/src/rover_navigation/python/__init__.py` | Side-effect-free package entry |
| `Rover/src/rover_navigation/python/reference.py` | Immutable SE(2), matched evidence, stationary capture, reference lifetime and path binding |
| `Rover/src/rover_navigation/python/reference_ros.py` | Strict configuration and Jazzy odometry/TF/path adapters |
| `Rover/config/navigation/reference.yaml` | Single source of Component A configuration |
| `Rover/tests/navigation/test_reference.py` | 59 deterministic core cases |
| `Rover/tests/navigation/test_reference_ros.py` | 13 installed Jazzy message/config cases |
| `Rover/tests/navigation/run_reference_fixture.py` | Reproducible 200-case geometry/epoch evidence emitter |
| `docs/rover_docs/navigation_mvp_handoff.md` | Verbatim supplied December 22 design for subsequent gates |
| `docs/rover_docs/navigation_component_a_report.md` | This gate record and decisions/experiments |

Dependencies: `ament_cmake`, `ament_cmake_python`, Python 3, `python3-yaml`,
`nav_msgs`, `geometry_msgs`; testing uses `ament_cmake_pytest`,
`python3-pytest`, `rclpy`. All were already installed; no apt installation,
image change or dependency download was needed.

## Configuration and environment

`reference.yaml` specifies `odom` / `base_link`, acquisition and monotonic
receipt age budgets each 0.300 s, stationary speed norms <=0.01 m/s and
<=0.03 rad/s, and dwell >=0.200 s in acquisition and receipt time. Future
acquisitions/receipts are rejected with no future allowance. Frame and
acquisition stamps must match exactly between odom and TF.

Numerical tolerances are 1e-6 quaternion norm error, minimum horizontal
projection 1e-6, TF position difference <=1e-6 m and orientation difference
<=1e-6 rad. They validate representations of the same canonical acquisition;
they are not localization accuracy or hardware tilt/settling criteria.

Test environment: existing ARM64 development VM/container `7568f46f9e2f`
(`thirsty_easley`), ROS 2 Jazzy, Python 3.12.3, PyYAML 6.0.1, pytest 7.4.4.
Installed package versions:

- `ros-jazzy-nav-msgs`: `5.3.8-1noble.20260911.083650`
- `ros-jazzy-geometry-msgs`: `5.3.8-1noble.20260911.081635`
- `ros-jazzy-ament-cmake-python`: `2.5.6-2noble.20260225.115526`
- `ros-jazzy-ament-cmake-pytest`: `2.5.6-2noble.20260225.124454`

Actual installed `Path` and `Odometry` message fields were inspected before
implementation; serialization roundtrip was tested. No Nav2 server or action is
used in A, so Nav2 parameter/version integration remains a C/E gate task.

## Requirement-to-test mapping

| A requirement | Tests/evidence | Expected and actual |
| --- | --- | --- |
| Explicit capture only after fresh stationary data | `test_no_auto_start_or_start_without_data`, `test_stationary_requires_all_velocity_components`, `test_waiting_does_not_accumulate_stationary_dwell`, `test_replay_advancing_stamps_without_receipt_dwell_cannot_start` | No auto-origin; all six velocity axes checked; waiting or fast replay alone fails dwell: PASS |
| Translation, rotated starts, left, wrap, inverse conversion | `test_exact_transform_left_and_heading_wrap`, `test_seeded_roundtrip_and_no_second_transform`; 200-case fixture, seed 221226 | Six cardinal/wrap headings checked; inverse XY/yaw errors <1e-12: PASS |
| Horizontal orientation projection | `test_horizontal_forward_projection_with_roll_and_pitch`, `test_near_vertical_forward_projection_rejected`, `test_quaternion_sign_equivalent_tf` | Tilted forward projects to yaw 0.7 rad within 1e-12; vertical rejected; quaternion sign equivalent: PASS |
| Invalid pose/frame/stamp/TF | `test_invalid_evidence_rejected`, `test_stale_future_pose_and_receipt`, `test_ros_invalid_messages_revoke_existing_reference`, `test_nonfinite_path_pose` | Reject nonfinite/non-unit pose, bad frames, zero/malformed/stale/future time, missing/mismatching TF and nonfinite covariance/twist: PASS |
| Fixed origin and normal pause/resume | `test_duplicate_start_and_pause_resume_keep_origin` | Both duplicate IDs and new IDs cannot replace origin; valid pause/resume retains identical immutable reference despite subsequent changed pose: PASS |
| Invalid epochs require new start | `test_epoch_invalidation_never_silently_recenters` (8 cases), `test_explicit_reset_notification_with_increasing_stamps`, `test_paused_clock_and_missing_stream_expire_reference` | Clock/stamp/receipt regression, duplication, changed generation, bad evidence, stream gap and explicit reset invalidate; fresh evidence alone cannot resume: PASS |
| Immutable once-transformed path and exact ROS frame conversion | `test_jazzy_path_serialization_exact_frames_stamps_and_normalized_yaw`, `test_old_path_cannot_be_exported_after_invalidation` | Immutable source/transformed geometry; 3 expected poses within 1e-12 m; exact original capture stamp and `odom`; unit quaternions within 1e-15; old epochs rejected: PASS |
| Configuration validation | `test_invalid_config`, `test_config_rejects_nonmapping_missing_or_extra_keys` | Reject nonfinite/nonpositive settings, bad frames and incomplete/extra keys: PASS |

## Experiments and evidence

Unique artifact root, relative to repository root:
`Rover/artifacts/navigation/component-a-20261222T180715918610Z/`.
It is ignored local evidence; the tracked report and tests remain reproducible
from a clean checkout.

1. First direct pytest: **70 passed, 1 failed**. Retained `first-pytest.log`
   and `first-pytest.xml`. The failing assertion passed nested tuples to pytest's
   approximate comparison. The actual third Y value was
   -0.9999999999999999 versus expected -1.0. Corrected the assertion to compare
   each XY tuple with the same 1e-12 tolerance; no acceptance target changed.
2. Added missing-TF rejection at the adapter boundary and a regression case.
   Final registered package run: **59 core + 13 message/config = 72 pytest
   cases, zero failures/errors/skips**. `colcon test-result` reports **74 tests**
   because it additionally counts the two CTest suite wrappers. These are unit
   and serialization tests, not 74 simulation scenarios. See `build.log`,
   `colcon-test.log`, `colcon-result.log` and retained final xUnit XML.
3. Host pytest attempt could not run because host Python lacks pytest; no
   dependency was installed. Instead, the pure-core import and deterministic
   fixture ran on the host without importing ROS, and the complete pytest suite
   ran inside Jazzy. Host and Jazzy fixture results match exactly.
4. Fixture seed **221226**, **200** independent synthetic reference captures:
   max inverse XY error **3.972054645195637e-15 m**, max wrapped inverse yaw
   error **8.881784197001252e-16 rad**; **200/200** invalidated paths rejected.
   Both error limits were 1e-12. See `host-fixture/` and `jazzy-fixture/` for
   `cases.json`, `summary.json`, configuration and source hashes. These measure
   floating-point geometry only; there is no estimated-versus-physical motion.

Commands executed inside the container from `Rover/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select rover_navigation --executor sequential
source install/local_setup.bash
python3 -m pytest tests/navigation -q \
  --junitxml=artifacts/navigation/component-a-20261222T180715918610Z/first-pytest.xml
# After the assertion correction and missing-TF guard, rebuild, then:
colcon test --base-paths src --packages-select rover_navigation \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_navigation --verbose
python3 tests/navigation/run_reference_fixture.py \
  --output artifacts/navigation/component-a-20261222T180715918610Z/jazzy-fixture
```

The existing container was started solely for package inspection/build/tests;
its original stopped state was restored afterward. No simulation, controllers,
truth input, live DDS test, action or actuator was started. Existing packages
were not rebuilt or retested because no existing source/configuration changed.

## Decisions, limits and next gate

- A uses caller-supplied localization generation and explicit invalidation,
  with automatic rejection of observed clock/stamp/receipt regression. A reset
  with increasing stamps and no observable generation change requires an upstream
  notification; no arbitrary pose-jump threshold is introduced. Runtime wiring
  and clock-jump callbacks belong to later supervision/integration. The library
  cannot discover an unreported reset or run a freshness timer on its own.
- Original odometry callback receipt must be preserved while awaiting exact-stamp
  TF. Unmatched TF is rejected. Availability of this matching policy on the live
  stack is unmeasured; it must not be silently relaxed in later gates.
- `nav_msgs/Path` has no reference epoch field. Internal `ReferencePath` retains
  that metadata; future consumers must validate it before action submission and
  revoke actions on invalidation. A does not implement D/F authority or leases.
- The 0.2 s stationary guard is validated synthetically, with provisional velocity
  thresholds; feedback noise, physical rest and live readiness remain unqualified.
  This gate provides no localization accuracy, free-space, tracking, hardware
  navigation or Pi 5 feasibility evidence. The prior 0.70016 m disagreement and
  perception/clearing limitations remain recorded in the approved handoff.

No architecture or requirement change is requested. Proposed next step, only
after lead approval: **B — pure immutable lawnmower lane/connector geometry**,
with route metadata and deterministic fixtures. Do not begin C through G,
mission management, SLAM or upstream tuning under this checkpoint.
