# Navigation Components A–D: reference, route, tracking and command authority

This package contains an internal Python geometry/reference library and ROS
message adapters. Importing or building it starts nothing. Component A has no
node, launcher, subscriber, publisher, velocity request, action client, TF
broadcaster or mission service. Later components must integrate its contract.
The approved staged design is in
[navigation_mvp_handoff.md](../../../docs/rover_docs/navigation_mvp_handoff.md).

`python/reference.py` is ROS independent. `python/reference_ros.py` converts
canonical `nav_msgs/Odometry`, matching `geometry_msgs/TransformStamped`, and
`nav_msgs/Path`. Configuration lives only in
`Rover/config/navigation/reference.yaml`, installed under
`share/rover_navigation/config/reference.yaml`. There are no fallback parameter
values. Load that file using `load_config(path)`.

## Internal caller contract

1. Construct `ReferenceSession(config)`. It has no reference until explicit start.
2. For every new canonical `/odom` acquisition, obtain its matching
   `odom -> base_link` transform **at the original acquisition stamp**. Supply
   both to `observe_odometry(...)`, together with the odometry callback's original
   `time.monotonic_ns()` receipt time, current ROS/monotonic times and a stable
   localization generation token. TF matching must not replace that receipt
   time. Do not substitute latest TF, wheel odometry or simulator ground truth.
3. Call `check(...)` while waiting for data and before reference use. A future
   runtime caller must schedule these checks on steady time and call
   `invalidate(reason)` on a clock-jump/reset notification, including jumps
   between observations. The library itself has no timer or discovery mechanism.
4. After continuously advancing valid stationary data for at least 0.2 s in
   **both acquisition and monotonic receipt time**, explicitly call
   `start(mission_id, ros_ns=..., monotonic_ns=...)`. The latest canonical pose
   defines fixed origin/heading. All linear/angular components contribute to
   the 0.01 m/s and 0.03 rad/s stationary checks. These are provisional feedback
   guards, not confirmation of physical rest.
5. Supply finite mission-frame `Pose2` points to `bind_path(points, **clocks)`.
   It returns a frozen `ReferencePath` retaining mission ID, reference epoch,
   localization generation, original capture stamp, original mission geometry
   and transformed odom geometry. B will generate lane/connector geometry.
6. `to_ros_path(session, path, **clocks)` validates the active epoch and produces
   a newly allocated `nav_msgs/Path` in `odom`. All pose stamps match the original
   reference capture stamp, z=0, and quaternions are normalized planar headings.
   This is static path geometry, without arrival times. Revalidate epoch before
   consuming previously exported messages; `nav_msgs/Path` carries no epoch ID.

`Reference.to_odom()` and `to_mission()` implement inverse SE(2) conversions.
Mission +X is body forward projected horizontally and +Y is left. Yaw is wrapped
to `[-pi, pi)`. Valid slightly tilted poses are projected; near-vertical forward
axes, non-unit/nonfinite quaternions and invalid full 3D poses are rejected.
Geometry conversions on an old immutable `Reference` remain mathematically
possible for offline evidence; runtime use must go through session validation.

Duplicate starts raise without replacing a valid origin, even for a different
mission ID. `pause`/`resume` retain that origin while valid data keeps arriving;
they confer no motion authority. Invalid input, missing/stale matched data,
future stamps, duplicate/regressing acquisitions or receipts, clock rewind,
localization generation change or explicit invalidation clears the reference.
New fresh stationary evidence permits an explicit **new start**, never silent
resume or recentering. Old paths remain available as immutable evidence but are
rejected by session validation/export.

A reset that preserves increasing stamps and does not change any observed
generation cannot be identified reliably from a pose alone. The eventual
localization/runtime owner must signal it via a new token or `invalidate`;
this package adds no jump threshold or upstream localization modification.
Canonical covariance is checked for finite values by the ROS adapter; modelling
and covariance validity remain owned by localization. No covariance magnitude
is interpreted as physical accuracy.

## Build and tests

In the Jazzy development container, from `Rover/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select rover_navigation --executor sequential
source install/local_setup.bash
colcon test --base-paths src --packages-select rover_navigation \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_navigation --verbose
python3 tests/navigation/run_reference_fixture.py \
  --output artifacts/navigation/NEW-UNIQUE-NAME
```

The fixture rejects an existing output directory. Tests use deterministic
synthetic odom/TF and installed Jazzy message serialization with no DDS or sim.
Component A core tests are `tests/navigation/test_reference.py`; its message/config
tests are `test_reference_ros.py`. Dependencies are already present in the current
container: `ament_cmake`, `ament_cmake_python`, Python/PyYAML, `nav_msgs`,
`geometry_msgs`; testing adds `ament_cmake_pytest`, pytest and `rclpy`.

Review Component A results and outstanding limits in
[navigation_component_a_report.md](../../../docs/rover_docs/navigation_component_a_report.md).

## Component B route contract

`route.py` generates pure mission-frame geometry. `route_config.py` loads
`config/navigation/lawnmower_fixture.yaml` (also installed with the package).
There are no new dependencies or automatic execution. The fixture supplies
length 2.4 m, 3 lanes, 0.8 m spacing, first shift left, and 0.05 m maximum
sample spacing. These are test dimensions; mission dimensions and coverage
policy remain deferred.

Load using `load_route_config(path)`, then call
`generate_route(route_id, config.parameters, config.limits)`. The frozen
`NominalRoute` retains validated parameters, ordered `Segment` tuples, stable
route/segment/lane IDs, segment and route arc lengths, lane endpoints, tangent
headings, and separate `HeadingTransition` metadata. Positive lateral direction
means left, negative means right. Odd lanes decrease mission X while facing
forward along travel; `longitudinal_sign=-1` does not mean reverse driving.
Connectors identify both adjacent lanes. The original nominal route remains
immutable when bound or when later components create separate detour paths.

Each translation is sampled into `ceil(length / sample_spacing)` equal intervals
with exact endpoints. A short segment gets two points. Non-divisible remainders
are distributed evenly, keeping spacing at or below the requested maximum
within floating-point precision. Adjacent segments share exact XY endpoints
once in each path but have distinct headings. No duplicate XY represents a
pivot inside a path; no per-pose timing or continuously driven corner is added.

The approved fixture produces **5 paths**, lengths **2.4/0.8/2.4/0.8/2.4 m**,
point counts **49/17/49/17/49**, total **8.8 m**, centerline extent **1.6 m**,
and **4 required stopped heading transitions**. A one-lane route has one path,
zero centerline extent and zero transitions. These lengths describe reference
centerlines, not surveyed area or actual rover motion.

`bind_route(session, nominal, **clocks)` applies A exactly once to each segment,
retaining the original route and reference epoch in a `BoundRoute`. Passing an
already bound route is rejected. `validate_bound_route(...)` checks the current
reference epoch; use A's `to_ros_path(session, bound.segments[i].path, **clocks)`
for one active translational segment. There is deliberately no concatenated
route export. Before/after absolute headings are retained in odom on bound
transitions. Their nominal +/-90-degree differences are geometry metadata;
C must compute each actual relative Spin from the current canonical heading,
verify stopped/settled motion, and sequence it separately from translation.

Construction guards in the fixture cap lanes at 100, each configured lane or
connector length at 100 m, centerline extent at 100 m, total translation at
1000 m, and total samples at 100000. Parameters must be finite and positive,
lane count an integer and direction integer +/-1. Size/sample budgets are
checked before allocating poses. These configurable software guards provide
no operational-range, memory-budget or target-board qualification.
Unrepresentable route arc-length increments are rejected before pose allocation;
binding also rejects adjacent samples that collapse at extreme odom coordinates.

B tests are `test_route.py` (75 cases, including a 200-route seeded geometry
matrix) and `test_route_ros.py` (3 cases using actual Jazzy Path serialization).
To emit full left/right fixture metadata plus 200 randomized geometry/start-pose
cases after the build and tests above:

```bash
python3 tests/navigation/run_route_fixture.py \
  --output artifacts/navigation/NEW-UNIQUE-B-NAME
```

The pure generator/fixture needs only Python and PyYAML; it imports no ROS.
See [navigation_component_b_report.md](../../../docs/rover_docs/navigation_component_b_report.md)
for gate evidence and retained failures.

## Component C isolated tracking

`python/tracking.py` contains a ROS-independent `SegmentTracker`. Constructing
it requests no motion. After feeding original canonical `Evidence`, explicitly
call `begin(...)`; consume `take_requests()` through the action adapter. The
helper requests one FollowPath at a time, then an intentional zero, verifies
endpoint/heading and an advancing stationary dwell, requests a wrapped relative
Spin to the next absolute heading, verifies settling again, then requests the
next translation. COMPLETE requires the final endpoint/heading and stopped
dwell. Terminal action status alone is insufficient.

`tracking.yaml` supplies initial 20 Hz, 0.15 m/s, fixed 0.20 m lookahead,
0.5 rad/s Spin, estimated tolerances 0.05 m / 5 degrees. Shared stationary
thresholds/dwell come from `reference.yaml`; gateway limits and rotation
acceleration come from the existing `config/rover_control/cnc.yaml`. The 3 s
settling limit and action deadline `2 * nominal_duration + 5 s` are candidate
bounded test settings. Additional provisional stock-plugin settings are
listed in `tracking.yaml` and the C report; they do not change rover defaults.

Freshness/epoch invalidity requests cancellation and zero and latches FAULT.
Explicit cancel waits for action terminal acknowledgment and fresh stopped
feedback before CANCELLED. Missing acknowledgment or settling exceeds a bounded
deadline and faults. Late prior action callbacks cannot release another action.
These callback tokens are internal and are not attached to velocity messages.
The caller must tick on steady time and continue supplying validated evidence.

`python/tracking_ros.py` adapts requests to actual Jazzy `nav2_msgs/FollowPath`
and `Spin`. At this gate it requires namespace `/navigation_c_fixture`; its only
velocity publication is an intentional zero on that namespace's
`stop_requests`. There is no rover command publication, selector, executive,
mission API, automatic start or production navigation launcher. D/F must
integrate action cancellation and actual command authority separately.

`tests/navigation/nav2_fixture_config.py` composes a **test-only** stock
ControllerServer/RPP and BehaviorServer/Spin profile. It derives the polygon
from the existing authoritative model helper, and reads shared costmap geometry,
padding/inflation and C&C bounds. ControllerServer owns its own costmap, filled
from an isolated synthetic known-free StaticLayer map. This supplies no real
perception/free-space evidence or E0 integration. RPP collision detection stays
enabled, implicit rotate-to-heading and reversing are disabled, and both
servers explicitly publish TwistStamped on separate captured topics.

`tests/navigation/tracking_fixture.py` feeds synthetic odom/TF and integrates
requests through an ideal test sink with an immediate zero override. No
Gazebo, gateway or actuator runs. This verifies action sequencing, not physical
tracking, acceleration, stopping, localization or hardware feedback noise.
Spin's installed acceleration parameter affects its braking calculation; its
raw velocity requests can still step. D must validate the existing gateway ramp.

The registered C tests are `test_tracking.py` and `test_tracking_ros.py`; the
latter runs serially in domain **218**, reserved for this fixture. From a sourced
Jazzy `Rover/`, the normal package build/test commands above include them. To
retain the real-server fixture at an explicit new artifact location:

```bash
export NAVIGATION_C_OUTPUT="$PWD/artifacts/navigation/NEW-C-TEST-OUTPUT"
colcon test --base-paths src --packages-select rover_navigation \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_navigation --verbose
```

For a separate manual fixture run (do not run concurrently with the tests):

```bash
python3 tests/navigation/run_tracking_fixture.py --smoke \
  --output artifacts/navigation/NEW-C-SMOKE
python3 tests/navigation/run_tracking_fixture.py \
  --output artifacts/navigation/NEW-C-FULL-RUN
```

Outputs must be new directories. The seven full-run scenarios are the complete
approved route, cancel/stale-pose during track and Spin, a mixed-curvature
controller challenge, and a deliberately occupied synthetic start. Every
requested parameter is read back from the running servers. Actual commands,
poses, action results, requests, state transitions and lifecycle cleanup remain
in each artifact folder, including failures.

Runtime dependencies now include `rclpy`, `action_msgs`, `nav2_msgs`,
`nav2_controller`, `nav2_behaviors`, and RPP. Fixture dependencies include
`ament_index_python`, lifecycle/clock/TF messages, Xacro and NumPy; all were
already installed in the validation container. See
[navigation_component_c_report.md](../../../docs/rover_docs/navigation_component_c_report.md).
C's checkpoint stopped for lead review before D's command-authority/drivetrain integration.

## Component D: opt-in command authority

D adds `python/authority.py` (pure authority guards), `authority_ros.py`
(the selector node and internal asynchronous client), and
`authority_tracking_ros.py` (trusted validation-harness action bridge).
The C fixture remains isolated by default. Only the explicit D test runner
connects its requests to the selector and existing gateway.

The integrated command path is separate manual/scripted/Track/Spin inputs ->
selector -> `/rover/cmd_vel` -> unchanged C++ gateway ->
`/diff_drive_controller/cmd_vel`. Accepted `TwistStamped` messages retain their
original timestamps and `base_link` frame; each is forwarded once. The selector
adds no smoothing, velocity conversion or limits. Intentional stop messages
are new zero targets. The gateway still ramps; a zero target is not physical rest.

The shared `rover_control/config/cnc.yaml` supplies the command timeout, rate
and frame. A's reference configuration supplies matched odom/TF validation,
freshness and stopped-dwell thresholds. There is no copied motor envelope or
new default sensor/actuator profile. The selector checks fresh canonical
`/odom` and exact-stamp `odom -> base_link` TF; it never consumes ground truth.

From a sourced Jazzy workspace, the opt-in boundary launch is:

```bash
ros2 launch rover_navigation authority.launch.py
```

This starts the disarmed selector and gateway. Supply canonical localization
and the existing controller separately. Do not also start standalone C&C in
that ROS domain. Optional `start_source:=true input_mode:=keyboard` remaps the
existing source to `/navigation/input/manual`; `input_mode:=scripted` maps it
to `/navigation/input/scripted`. Launch and input traffic grant no authority.
The original standalone C&C launch/interface remain available unchanged.

The trusted internal harness protocol uses `rcl_interfaces/SetParametersAtomically`
at `/navigation/authority` as a typed key/value envelope; it does **not** set ROS
parameters. It is not a permanent mission-manager API or authenticated security
boundary. Operations are `status`, `select`, `arm`, `bind`, `terminal`,
`heartbeat`, and `revoke`. Every mutating request carries `generation` and its
original nonzero `stamp_ns`. `select` also carries a source (`disarmed`, `manual`,
`scripted`, `track`, `spin`, `idle`); `bind` and `terminal` carry a string action
token. Status replies are JSON in `result.reason`; failures have
`successful=false`. `AuthorityClient` constructs requests. `/navigation/authority_status`
reports transitions; status/readiness is not a lease or implicit arm command.

Selection revokes, clears cached authority, advances a generation and fences
old timestamps. New authority requires explicit arm after fresh advancing
stopped dwell. Manual arm additionally requires a neutral post-transition
input, followed by the deliberate arm request; a held key or zero heartbeat
cannot take control. Track/Spin require a bound action. The bridge cancels or
faults its tracker on authority loss, and sends terminal acknowledgment only
from the actual action result/rejection. Unacknowledged actions inhibit every
new source. There is no automatic resume or fallback. Tokens fence the internal
protocol, not the velocity messages: `TwistStamped` cannot identify a rogue
new-stamped request from a previous action on the same topic.

For D's harness, authorization heartbeat and command age each expire against
the existing 250 ms budget; original acquisition age and monotonic receipt age
are both checked. The node uses a 20 Hz steady-time monitor and also checks
guards on every receipt. It never replays a nonzero request. Clock stall/rewind,
invalid selected input, missing feedback, missing heartbeat, source loss and
terminal/cancel revoke authority. Gateway and controller watchdogs remain
independent. F still owns the full health evaluator, mission/reference-reset
notifications, progress supervision and recovery. No hard real-time or hardware
E-stop claim is made.

Registered package tests include D pure guards, actual ROS protocol tests, and
a serial real-selector/gateway/action/handover suite. C and D process fixtures
share reserved domain 218 and a CTest resource lock; protocol tests use 220.

```bash
export NAVIGATION_C_OUTPUT="$PWD/artifacts/navigation/NEW-C-REGRESSION"
export NAVIGATION_D_OUTPUT="$PWD/artifacts/navigation/NEW-D-REGRESSION"
colcon test --base-paths src --packages-select rover_navigation \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_navigation --verbose
```

Controlled physical characterization is opt-in, serial domain 219/unique Gazebo
partition/seed 42, headless. Stock 100 Hz sensors and actuator defaults remain
unchanged. The route test uses C's **synthetic known-free map**, with localization
landmarks outside the intended corridor. It is not E0 perception integration.

```bash
python3 tests/navigation/run_authority_sim.py --output artifacts/navigation/NEW-D-BRAKING
python3 tests/navigation/run_authority_sim.py --route --output artifacts/navigation/NEW-D-ROUTE
python3 tests/navigation/score_authority_sim.py artifacts/navigation/NEW-D-ROUTE
```

Native model poses are recorded without ROS truth publication and read only
after runtime cleanup. The offline scorer audits the model/body identity and
keeps actual motion, estimated feedback, raw requests, gateway outputs and
authority outcomes distinct. Reuse fresh directories and retain failed runs.
See the [D report](../../../docs/rover_docs/navigation_component_d_report.md)
for the failed physical gate and remaining limits. Stop for D review before E.
