# Navigation Component C gate report

December 22, 2026. **PASS — isolated C sequencing and stock Nav2 action checks;
STOP for lead review before D.** This is a pre-drivetrain checkpoint. C's
post-D controlled Gazebo/physical-versus-estimated scoring remains pending D's
authority gate. The user's “next” authorized C under the
[approved staged design](navigation_mvp_handoff.md); D through G have not started.

## Baseline and changes

Branch `navigation`, HEAD `e9b5cd14effefc79caf631427747113fd84b8343`.
B's authorized changes were still uncommitted and were preserved. The exact
pre-C status/patch are retained in the artifact root. No applicable `AGENTS.md`
was found in repository/ancestor locations or below `Rover/` and `docs/`.

Existing A/B geometry, localization, model, sensors, perception, C&C and
drivetrain behavior/configuration were preserved. No upstream tuning or opt-in
configuration was promoted. No gateway, wheel controller, Gazebo, localization
process or real perception pipeline was started.

Files changed for C, relative to repository root:

| File | Change / purpose |
| --- | --- |
| `Rover/src/rover_navigation/CMakeLists.txt` | Register pure C tests and one serial stock-server integration suite |
| `Rover/src/rover_navigation/package.xml` | Declare action/runtime and isolated fixture dependencies |
| `Rover/src/rover_navigation/README.md` | Document C use, isolation, reproduction and limits |
| `Rover/config/navigation/tracking.yaml` | Approved initial settings and provisional plugin/deadline candidates |
| `Rover/src/rover_navigation/python/tracking.py` | ROS-independent explicit segment/action sequencing, estimated settling, cancellation and invalidity guards |
| `Rover/src/rover_navigation/python/tracking_ros.py` | Actual Jazzy FollowPath/Spin adapter with terminal acknowledgment and pending-goal cancellation |
| `Rover/tests/navigation/nav2_fixture_config.py` | Isolated stock-server profile from shared configuration and model-derived footprint |
| `Rover/tests/navigation/tracking_fixture.py` | Synthetic map/odom/TF, ideal kinematic sink, command capture, scenarios and measured checks |
| `Rover/tests/navigation/run_tracking_fixture.py` | New-directory-only manual smoke/full fixture runner |
| `Rover/tests/navigation/test_tracking.py` | 22 deterministic sequencing/configuration tests |
| `Rover/tests/navigation/test_tracking_ros.py` | Registered serial seven-scenario stock-server test |
| `docs/rover_docs/navigation_component_c_report.md` | This decision, requirement and experiment record |

New declared runtime dependencies: `rclpy`, `action_msgs`, `nav2_msgs`,
`nav2_controller`, `nav2_behaviors`, `nav2_regulated_pure_pursuit_controller`.
Fixture dependencies: `ament_index_python`, `lifecycle_msgs`, `rosgraph_msgs`,
`tf2_msgs`, `xacro`, `python3-numpy`; existing pytest/PyYAML dependencies remain.
All were already installed. No dependency installation or image edit was needed;
the existing `.devcontainer/Dockerfile` installs Navigation2/bringup.

## Installed API and configuration decisions

Validation used the existing ARM64 development VM/container `7568f46f9e2f`
(`thirsty_easley`), Python **3.12.3**, PyYAML **6.0.1**, pytest **7.4.4**.

| Installed package | Version |
| --- | --- |
| `ros-jazzy-nav2-controller` | `1.3.14-1noble.20261109.082036` |
| `ros-jazzy-nav2-behaviors` | `1.3.14-1noble.20261109.082027` |
| `ros-jazzy-nav2-regulated-pure-pursuit-controller` | `1.3.14-1noble.20261109.082454` |
| `ros-jazzy-nav2-costmap-2d` | `1.3.14-1noble.20261106.010725` |
| `ros-jazzy-nav2-msgs` | `1.3.14-1noble.20261106.003600` |

Installed action fields and plugin declarations were inspected before use.
FollowPath supplies `path`, `controller_id`, `goal_checker_id`,
`progress_checker_id`; Spin supplies relative `target_yaw` and `time_allowance`.
Actual goals, feedback, terminal results and cancellation were exercised.
Every requested parameter was read back from the active servers and compared
to the generated profile. An unsupported parameter found by this check was
removed, with the failed attempt retained below.

The profile uses **stock RPP**, **StoppedGoalChecker**, **Spin**, 20 Hz controller
and behavior cycles, desired translation **0.15 m/s**, fixed lookahead **0.20 m**,
Spin maximum **0.5 rad/s**, estimated endpoint **0.05 m / 5 degrees**. Implicit
RPP rotate-to-heading and reversing are disabled. Collision detection is enabled.
Both velocity publishers explicitly use `enable_stamped_cmd_vel: true`.

Reference/stationary settings are read from existing `reference.yaml`:
0.300 s acquisition/receipt budgets, velocity norms <=0.01 m/s and
<=0.03 rad/s, dwell >=0.200 s with advancing acquisition and receipt time.
C&C limits and rotation acceleration **0.75 rad/s²** come from the shared
existing `cnc.yaml`, without copying those limits into another parameter file.

Provisional, test-only stock-plugin settings in `tracking.yaml`:
minimum approach and curvature speeds **0.005 m/s**, approach scaling distance
**0.10 m**, curvature regulation radius **0.30 m**, Spin minimum **0.02 rad/s**.
The low approach speed permits the stopped goal checker to satisfy the existing
0.01 m/s guard. Curvature regulation was exercised with mixed linear/angular
requests. No additional smoother or custom controller was introduced.
Settling/cancel acknowledgment is bounded at **3 s**; action deadlines are
**2 × nominal duration + 5 s**, using monotonic elapsed time in the helper.
These are candidate validation settings, not hardware qualification.

The fixture profile additionally uses stock progress checking (0.05 m / 3 s)
and Spin collision projection (2 s). It derives map dimensions, resolution,
update/publication configuration, padding and inflation from existing shared
costmap configuration. The controller owns its own StaticLayer/inflation
costmap. Its synthetic input is explicitly known free, not the real marking-only
perception grid. Full readback/configuration is retained per scenario.

The authoritative existing model/footprint helpers produced a **12-vertex**
un-padded polygon, X bounds **[-0.1125, 0.1125] m**, Y bounds
**[-0.06510000000000002, 0.06510000000000002] m**. Existing padding is 0.01 m.
No body dimensions or mounting transforms were redefined. The free fixture's
raw map is `odom`, **600 × 600**, only cost **0**, with nominal 0.02 m cells
(OccupancyGrid float32 resolution reads back as 0.019999999552965164 m).
This encoding is a synthetic fixture, not an E0 authoritative-map bridge.

## Isolation and execution semantics

Domain **218** is reserved for serial C tests. All fixture odom/TF, maps,
FollowPath/Spin endpoints and velocity capture use `/navigation_c_fixture`.
Neither `/rover/cmd_vel` nor `/diff_drive_controller/cmd_vel` has a publisher
in that domain. The action adapter rejects another namespace at this gate.
There is no permanent mission API, production launcher or automatic start.

The sequence is explicit begin -> one translational FollowPath -> intentional
zero -> estimated endpoint/heading/stationary dwell -> relative Spin computed
from **current** canonical heading to the next absolute heading -> zero ->
heading/stationary dwell -> next FollowPath. Final COMPLETE requires final
pose/heading and stopped dwell. Internal callback tokens reject late action
results; they do not tag TwistStamped messages or implement D phase fencing.

Cancel requests cancel the current/pending goal and zero; no next action starts
before terminal acknowledgment and fresh stationary evidence. Invalid/stale
pose/reference/clock or action failure requests cancel/zero and inhibits further
actions. Unconfirmed cancellation or settling times out to FAULT. The helper
has no drivetrain authority, independent lease, manual selector or F health
supervisor. Runtime callers must feed canonical matched evidence and tick on
steady time; those integrations are still D/F work.

The synthetic kinematic sink integrates raw requests and has an immediate test
zero override. All raw commands remain captured, including cancellation traffic.
This is deliberately not gateway smoothing or physical dynamics. Synthetic
odom/TF are fixture inputs, not Point-LIO or simulator truth. No ground truth
feeds an operational navigation path.

## Requirement-to-test mapping

| C requirement | Executed checks | Outcome |
| --- | --- | --- |
| Correct Jazzy actions, plugins, lifecycle and stamped messages | Installed message/header/plugin inspection; active parameter readback; actual action feedback/results and lifecycle cleanup | PASS |
| No auto-start or drivetrain connection | `test_explicit_begin_and_initial_stationary_guard`; real fixture asserts no nonzero requests before begin and no rover/downstream publishers | PASS |
| FollowPath per segment and explicit Spin | `test_track_stop_ack_dwell_actual_spin_angle_and_settle`; real full 5-segment route | PASS; 5 FollowPath + 4 Spin, terminal acknowledgments distinct from stop verification |
| Actual wrapped heading correction and no overlapping sources | Pure test applies a 0.03 rad heading error; full route includes both positive/negative turns; ideal sink fails on simultaneous active nonzero track/Spin requests | PASS |
| Estimated endpoint/heading and stopped dwell | `test_successful_action_cannot_bypass_endpoint_or_heading` (2), `test_complete_only_after_final_pose_and_new_stop_dwell`, `test_stationary_dwell_does_not_advance_on_tick_only`; measured real-server route boundaries | PASS at unchanged 0.05 m/5 degrees and 0.2 s dwell |
| Cancel and late-result handling | `test_cancel_waits_for_terminal_ack_then_stopped_feedback`, `test_cancel_during_settle_never_starts_pivot`; actual cancel during Track/Spin | PASS; CANCELLED only after acknowledgment and synthetic stopped feedback |
| Stale pose, clock rewind and action failures | `test_faults_cancel_and_inhibit_without_false_completion` (3); actual missing odom/TF during Track/Spin; deliberately occupied synthetic start | PASS; faults and no false COMPLETE |
| Bounded acknowledgment and configuration | `test_cancel_ack_deadline_cannot_release_next_action`, invalid configuration (6), malformed/missing configuration (4) | PASS; no next action on missing acknowledgment |
| No reverse, valid envelope/frame/stamp/frequency | Captured raw messages in all 7 scenarios; direct RPP 0.14 m cross-track challenge | PASS for observed requests and 250 ms active-gap budget; receipt timing characterized below |
| Existing A/B behavior | All 150 A/B pytest cases rerun with C | PASS |

## Final measured results

Final registered package run: **173 pytest cases passed**, zero errors,
failures or skips: **150 A/B + 22 C pure + 1 C real-server suite**.
Colcon reports **179 tests**, including six suite wrappers. The real-server
suite contains seven serial scenarios; these are not 179 simulated drives.
The full registered invocation took about **1 minute 45 seconds**.

| Scenario | Expected | Final outcome |
| --- | --- | --- |
| Approved 3 × 2.4 m / 0.8 m route | 5 tracks, 4 pivots, final pose/stopped checks | COMPLETE; all 9 actions SUCCEEDED/error 0; **79.9086 s** from first request to complete |
| Cancel during Track | Cancel acknowledged, stopped, no next action | CANCELLED; stop verified; zero request after **0.000111 s** |
| Cancel during Spin | Cancel acknowledged, stopped, no next action | CANCELLED; stop verified; zero request after **0.000310 s** |
| Missing odom/TF during Track | Fault/cancel/zero, no next action | FAULT; zero request after **0.297991 s**; stop verification unavailable with stale evidence |
| Missing odom/TF during Spin | Fault/cancel/zero, no next action | FAULT; zero request after **0.300336 s**; stop verification unavailable with stale evidence |
| Mixed-curvature RPP challenge | Finite forward mixed requests inside existing bounds, cancel | PASS; max **0.15 m/s**, **0.5000000000000001 rad/s**; intentionally cancelled, not claimed as a completed route |
| Known occupied synthetic start | Collision-enabled controller rejects motion | FAULT; action ABORTED/error **106**, **zero nonzero requests** |

Stale delays are measured from stopping the fixture stream, not from the exact
last acquisition; one pump cycle crosses the 300 ms age boundary. These are C
callback/zero-request timings, not hardware or gateway stopping times.

Nominal final synthetic endpoint error: **0.005941566542685282 m**;
heading error: **8.665735773405459e-8 rad**, both below 0.05 m / 5 degrees.
Nine initial/between-action checks had maximum XY error
**0.005915186295281704 m**, heading error **0.0023087721708767717 rad**,
and synthetic velocity feedback **0 m/s, 0 rad/s**. Final completion adds the
final stopped check. Zero-request to next action/completion intervals were
**0.211465–0.219972 s**, with advancing data; this is ideal feedback, not noise
or physical-rest qualification.

The four actual relative Spin requests were **1.5707963268**, **1.5684875546**,
**-1.5707962483**, **-1.5685294932 rad**. Their differences from exact +/-90
degrees reflect the current heading; no timed/blind fixed turn was used.

All captured messages were TwistStamped in `base_link`, with valid nonzero
original stamps, finite supported axes, no reverse and no simultaneous active
nonzero track/Spin source. No frame adapter was necessary in these installed
server tests. Maximum nominal requests were **0.15 m/s / 0.5 rad/s**.

Nominal receipt timing (configured cycle 50 ms):

| Source | p50 | p95 | p99 | Max |
| --- | --- | --- | --- | --- |
| Track | 51.743 ms | 55.325 ms | 57.488 ms | 61.816 ms |
| Spin | 51.684 ms | 55.887 ms | 60.422 ms | 103.133 ms |

These are subscriber receipt intervals within an action, not instrumented
controller compute periods. Observed median receipt rate is about **19.3 Hz**,
not an exact delivered 20 Hz. All measured active gaps remained below the
unchanged **250 ms** command budget. Nominal command age was **0–50.842 ms**.
The earlier passing action run retained a **108.082 ms** maximum Track gap;
it is not cropped out or replaced by the final run. No CPU/Pi feasibility or
hard real-time claim follows from these measurements.

Stock Spin made **0.5 rad/s raw request steps** despite its configured
0.75 rad/s² parameter. Source inspection and actual requests show that this
parameter is not a general output slew-rate guarantee. RPP's angular acceleration
parameter also does not add a gateway smoother to mixed translation. C does not
add one. D must validate the existing gateway's unchanged acceleration envelope,
mixed saturation, and actual closed-loop stops before drivetrain acceptance.

## Commands, failures and artifacts

Unique ignored local root:
`Rover/artifacts/navigation/component-c-20261222T182903696819Z/`.
This report/config/tests are tracked work; local evidence does not accompany a
clean clone. Source/config snapshots and hashes are retained alongside results.

Inside the existing Jazzy container, from `Rover/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select rover_navigation --executor sequential
source install/local_setup.bash
export NAVIGATION_C_OUTPUT="$PWD/artifacts/navigation/component-c-20261222T182903696819Z/actions-final"
colcon test --base-paths src --packages-select rover_navigation \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_navigation --verbose
```

Use a new output name when reproducing. Manual short/full commands are in the
package README. No concurrent domain-218 run is allowed.

Experiment record:

1. `smoke-1/`: stock-server 0.20 m path completed with **51 captured commands**,
   `base_link` frames, endpoint X **0.19426154825851857 m**. Both server exit
   codes were 0 after lifecycle cleanup. This initial runner was smoke-only;
   the current equivalent uses `run_tracking_fixture.py --smoke`.
2. `first-tracking-unit.xml/log`: **22/22** pure C cases passed.
3. `actions-1/`, `tests-actions-1/`, `test-actions-1.log`,
   `result-actions-1.log`: initial registered run had **172 pytest passes,
   1 failure** (179 including wrappers, 2 counted failures). Installed parameter
   readback rejected **`odom_duration`**, which this ControllerServer does not
   declare. The batch response was empty, initially surfacing as KeyError
   `use_sim_time`. Removed the unsupported profile entry and added a useful
   batch-length failure message. No test tolerance/acceptance setting changed.
4. `actions-2/`, `actions-2.xml/log`: reran the failed real-server suite,
   **all seven scenarios passed**. Nominal endpoint error was
   **0.005865872548383972 m**; maximum command age **72.115 ms**. Full failures,
   timings and source/config remain available.
5. `actions-final/`, `test-final.log`, `result-final.log`, `final-tests/`:
   final registered A/B/C gate **173/173 pytest**, **179/179 including wrappers**.
   `environment.txt` retains installed versions. Each scenario retains commands,
   synthetic pose, requests/states, stop checks, action results, exact generated
   parameters, effective parameter readback, map/footprint metadata, process
   command lines, server logs and cleanup status. All fourteen final server
   processes exited 0. Summaries precede cleanup; full command JSON may include
   additional lifecycle zero messages.

The existing container was started for C inspection/tests and restored to its
initial stopped state after validation. Both full passing action runs are
retained; this is not G's independent simulation repeatability matrix.

## Limits and next gate

The result validates isolated action behavior, deterministic guards and
synthetic request/feedback contracts. Actual sensor/estimator inputs, motion
under the gateway/controller, feedback noise, physical rest, acceleration,
stopping distance, drift/tracking error, perception/free-space validity,
Pi 5 performance and hardware safety remain unqualified. The prior accepted
0.70016 m localization/truth disagreement and near-field detection limitations
remain; no upstream remedy was attempted.

Real perception integration/unknown policy remains **E0**. Runtime source
authority, late velocity fencing, manual takeover, downstream publisher
ownership and actual gateway limits remain **D**. Broader health/independent
authorization lease/progress/recovery remain **F**. No mission manager, SLAM,
autonomous recovery or ground-station interface was added.

No architecture or acceptance change is requested. Proposed next step after
lead approval: **D — explicit runtime command selector and existing C&C gateway
integration**, then controlled free-world Gazebo checks of tracking, pivoting,
handover, watchdogs and estimated versus offline truth. Do not connect these
fixture velocity topics to the rover under the C checkpoint.

Primary references checked alongside installed APIs:
[Jazzy FollowPath](https://api.nav2.org/actions/jazzy/followpath.html),
[Jazzy Spin](https://api.nav2.org/actions/jazzy/spin.html),
[RPP configuration](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/),
[Nav2 1.3.14 ControllerServer](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_controller/src/controller_server.cpp),
[StoppedGoalChecker](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_controller/plugins/stopped_goal_checker.cpp),
[Spin implementation](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_behaviors/plugins/spin.cpp).
