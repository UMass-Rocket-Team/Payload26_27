# Navigation Component A: deployment reference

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
Core tests are `tests/navigation/test_reference.py`; message/config tests are
`test_reference_ros.py`. Dependencies are already present in the current
container: `ament_cmake`, `ament_cmake_python`, Python/PyYAML, `nav_msgs`,
`geometry_msgs`; testing adds `ament_cmake_pytest`, pytest and `rclpy`.

Review results and outstanding limits in
[navigation_component_a_report.md](../../../docs/rover_docs/navigation_component_a_report.md).
Component B requires the lead's next gate approval.
