# Navigation Component B gate report

December 22, 2026. **PASS — deterministic geometry and Jazzy serialization
checks; STOP for lead review.** This is the Component B implementation
checkpoint, pending lead acceptance. C has not started. The user's “continue”
after A authorized B under the staged
[navigation design](navigation_mvp_handoff.md).

## Baseline and files

Started from clean branch `navigation`, HEAD
`e9b5cd14effefc79caf631427747113fd84b8343`. A's committed implementation is
the baseline. No applicable `AGENTS.md` was found at repository/ancestor levels
or beneath `Rover/` and `docs/`. Existing reference implementation/tests,
localization, perception, sensors, C&C, drivetrain, launchers and runtime
configuration are unchanged. There are no new dependencies or installations.

Files relative to repository root:

| File | Change and purpose |
| --- | --- |
| `Rover/src/rover_navigation/CMakeLists.txt` | Register the two new B test suites alongside A |
| `Rover/src/rover_navigation/README.md` | Describe A/B contracts, per-segment usage, sampling and limits |
| `Rover/src/rover_navigation/python/route.py` | New pure immutable route/segment/transition geometry and A binding |
| `Rover/src/rover_navigation/python/route_config.py` | New strict fixture/configuration loader, without ROS |
| `Rover/config/navigation/lawnmower_fixture.yaml` | Approved fixture values and configurable construction guards |
| `Rover/tests/navigation/conftest.py` | Synthetic stationary reference setup shared by B tests |
| `Rover/tests/navigation/test_route.py` | 75 deterministic geometry/config/binding tests |
| `Rover/tests/navigation/test_route_ros.py` | 3 Jazzy per-segment serialization/epoch tests |
| `Rover/tests/navigation/run_route_fixture.py` | New deterministic full left/right artifacts and 200-case measurement matrix |
| `docs/rover_docs/navigation_component_b_report.md` | This requirement, decision and experiment record |

## Geometry, configuration and decisions

The single source of fixture values is
`Rover/config/navigation/lawnmower_fixture.yaml`: length **2.4 m**, lane count
**3**, spacing **0.8 m**, lateral direction **+1 (left)**, maximum sampling
interval **0.05 m**. -1 mirrors the lateral shift to the right. All translation
is forward in body coordinates: alternating lanes face opposite mission-X
directions, rather than commanding reverse travel.

The generator returns separate immutable lane and connector segments with
route/segment/lane IDs, ordered indices, start/end lane associations, per-sample
local arc length, route arc-length bounds, length, forward-travel metadata and
start/end headings. Shared endpoints occur once per segment. Separate transition
metadata records required stationary heading changes. C must enforce the
stop/Spin/settle sequence using actual current canonical heading; B generates
no commands, action requests or timing.

Sampling uses `ceil(length / configured_spacing)` equal intervals, directly
assigning exact endpoints. This gives two points for short segments and avoids
almost-duplicate final points at floating-point multiples. Non-divisible
remainders are spread evenly; the configured spacing is a maximum, with only
floating-point arithmetic residuals. No path is concatenated across a corner.

Construction guards are configuration, not mission/hardware limits: at most
**100 lanes**, **100 m** per configured lane/connector length, **100 m**
centerline extent, **1000 m** total translation and **100000 samples** across
all segments. They bound construction before pose allocation. Both integer
types and finite positive SI values are checked; bool/float lane counts and
non-integer direction are rejected. These guards do not qualify target-board
memory or execution range.
Unrepresentable global arc-length increments are rejected before pose
allocation. Binding rejects adjacent odom samples that collapse to the same XY
at extreme coordinate scales; neither check introduces a physical size threshold.

`NominalRoute` retains original mission geometry. `bind_route` uses A's existing
reference and path conversion once per segment, returning a separate immutable
`BoundRoute` with the same original route and epoch. Binding an already bound
route is rejected. Binding requires explicit valid A start; invalidated epochs
cannot export segment paths. `nav_msgs/Path` still carries no mission/epoch ID;
the internal wrapper and subsequent runtime supervision retain that duty.
No new public mission API, ROS entities or actuation path were introduced.

## Requirement-to-test mapping

| B requirement | Tests | Result |
| --- | --- | --- |
| Exact approved fixture, lengths and four pivots | `test_approved_fixture_exact_endpoints_metadata_and_pivots` | 3 lanes + 2 connectors, 8.8 m, 1.6 m width, 181 samples, 4 stationary transitions: PASS |
| Lane alternation, forward tangent orientation, left/right | `test_alternating_lanes_and_left_right_shifts` (8 cases), shared independent geometry assertions | 1/2/3/6 lanes in both directions, exact XY and desired yaw, all translation forward: PASS |
| Short and non-divisible segments, floating multiples, endpoint uniqueness | `test_short_nondivisible_and_floating_multiple_sampling` (4 cases) | Exact endpoints once per segment, positive intervals <= configured spacing within 1e-12 m; no repeated XY for pivots: PASS |
| One lane | `test_single_lane_has_no_connector_or_unused_connector_sample_budget` | One translation, zero width/pivots; unused connector does not consume a sample budget: PASS |
| Stable route/segment/lane IDs and immutable original geometry | `test_stable_unique_ids_and_nested_immutability` | Deterministic unique IDs for a supplied route ID; nested mutation rejected: PASS |
| Finite positive parameters, integer counts/direction, strict YAML | `test_invalid_parameters` (20), `test_invalid_limits` (7), `test_invalid_route_id` (4), `test_strict_config_loading` (7) | Invalid values/keys/YAML rejected: PASS |
| Construction bounds checked before allocation | `test_bounds_fail_before_sampling` (8), `test_total_sample_budget_and_exact_limit_boundaries` | Oversize dimensions, total samples and overflow ratios rejected before any Pose2 allocation; exact configured boundaries accepted: PASS |
| Numeric representability | `test_unrepresentable_route_arc_lengths_fail_before_sampling` (2), `test_bound_path_rejects_collapsed_samples_at_extreme_odom_scale` | Reject lost arc-length increments and collapsed bound samples rather than returning invalid route geometry: PASS |
| Arbitrary deployment translation/heading, exact once-only A transform | `test_transform_once_and_bound_heading_transitions` (8) | Both lateral directions at four deployment poses; independent transform formula error <1e-12, bound pivots match adjoining segment headings: PASS |
| Explicit start, pause/resume and invalid epochs | Same binding test, `test_no_route_binding_without_explicit_reference`, `test_old_route_segments_cannot_export_after_epoch_invalidation` | No binding without current reference, valid resume retains same origin/route, reset rejects old paths: PASS |
| Actual Jazzy Path encoding | `test_segment_paths_serialize_with_tangent_yaw_and_distinct_corner_headings` (2) | Separate path counts 49/17/49/17/49; exact odom/stamps/positions, normalized quaternions, distinct 90-degree seam headings: PASS |
| Broader deterministic geometry | `test_seeded_geometry_matrix` | 200 varied finite routes, seed 221227, all geometry/arc-length/forward/spacing assertions: PASS |

## Executed validation and measured results

Existing container `7568f46f9e2f` (`thirsty_easley`), ARM64 development VM,
ROS 2 Jazzy. Python **3.12.3**, PyYAML **6.0.1**, pytest **7.4.4**. Installed:

- `ros-jazzy-nav-msgs`: `5.3.8-1noble.20260911.083650`
- `ros-jazzy-geometry-msgs`: `5.3.8-1noble.20260911.081635`
- `ros-jazzy-ament-cmake-python`: `2.5.6-2noble.20260225.115526`
- `ros-jazzy-ament-cmake-pytest`: `2.5.6-2noble.20260225.124454`

Only `rover_navigation` was built/tested. Dependencies remain those declared in
its existing `package.xml`. No apt/image change was needed. Commands inside the
container, from `Rover/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select rover_navigation --executor sequential
source install/local_setup.bash
colcon test --base-paths src --packages-select rover_navigation \
  --executor sequential --return-code-on-test-failure
colcon test-result --test-result-base build/rover_navigation --verbose
python3 tests/navigation/run_route_fixture.py \
  --output artifacts/navigation/component-b-20261222T181849566834Z/jazzy-fixture-reviewed
```

Final suite: **150 pytest cases passed**, zero errors/failures/skips:
**72 A regression + 75 B geometry/config/binding + 3 B ROS encoding**.
Colcon reports **154 tests** because it also counts the four suite wrappers.
This is deterministic/serialization evidence, not simulated drives or physical
accuracy testing. No simulation, controller, ROS node, action or drivetrain ran.
The container's initial stopped state was restored after validation.

Both approved left/right fixtures produced the expected values:

| Quantity | Expected | Actual |
| --- | --- | --- |
| Lane / connector segments | 3 / 2 | 3 / 2 |
| Translation length | 8.8 m | 8.8 m |
| Centerline extent | 1.6 m | 1.6 m |
| Per-segment samples | 49 / 17 / 49 / 17 / 49 | Same; 181 total |
| Separate heading transitions | 4 | 4; nominal absolute changes 90 degrees |

The pure fixture also tested **200 seeded randomized geometry/deployment cases**
(seed **221227**), plus the two approved fixtures. Varied length 0.01–4 m,
1–8 lanes, spacing 0.03–1.2 m, sampling 0.03–0.2 m, both lateral signs and
deployment XY in [-20,20] m/yaw in [-pi,pi]. Host Python and installed Jazzy
package results match. Across all 202 fixtures:

| Measured maximum | Actual | Numerical check |
| --- | --- | --- |
| Once-bound XY versus independent SE(2) formula | 5.0242958677880805e-15 m | <1e-12 m: PASS |
| Heading versus independent wrapped sum | 4.440892098500626e-16 rad | <1e-12 rad: PASS |
| Translation metadata versus length formula | 3.552713678800501e-15 m | <1e-12 m: PASS |
| Local arc-length increment versus geometric distance | 1.1102230246251565e-15 m | <1e-12 m: PASS |
| Sample interval excess from arithmetic rounding | 2.636779683484747e-16 m | <1e-12 m: PASS |
| Bound-segment XY seam mismatch | 0 m | Exact continuity: PASS |

All expected endpoints matched exactly; all translations faced forward; all
segment/transition counts matched; **202/202** routes were rejected after
reference invalidation. These are numerical geometry results, with no runtime
estimated/physical trajectory or sensing evidence.

## Experiment log and retained artifacts

Unique ignored local root:
`Rover/artifacts/navigation/component-b-20261222T181849566834Z/`.
Tracked code/config/report reproduce the checks; ignored evidence does not
accompany a clean clone.

1. Initial package build succeeded. First suite produced **144 pytest passes,
   3 failures**, all at the unchanged exact `8.8` fixture-length assertion.
   Incrementally summing already rounded prefixes produced
   **8.799999999999999**. Colcon counted the two failed wrappers as well:
   **151 tests, 5 failures**. The failure was numerical metadata accumulation,
   without endpoint, transform, tangent or sequencing failures.
2. Changed prefix accumulation to `math.fsum` over original segment lengths.
   No test/criterion/fixture was weakened. Retained first source, logs and XML
   under `first-tests/`, `first-colcon-test.log` and `first-colcon-result.log`.
   The exploratory `host-fixture/` reports PASS at its 1e-12 error checks; that
   did **not** pass the package's exact fixture metadata assertions.
3. Rebuilt and reran the full A/B package suite: **147/147 pytest passed**,
   **151/151 including wrappers**. These intermediate logs remain as
   `final-build.log`, `final-colcon-test.log`, `final-colcon-result.log`.
4. Review added three regression cases for lost route arc-length increments
   at extreme relative scales and collapsed bound samples at extreme odom
   coordinates. Added rejection guards, retaining original segment lengths for
   accurate prefix sums. Final reviewed run: **150/150 pytest passed**,
   **154/154 including wrappers**. Logs are `review-build.log`,
   `review-colcon-test.log`, `review-colcon-result.log`, with final xUnit XML and
   invocation logs in `final-tests/`. No gate or fixture values changed.
5. `host-fixture-reviewed/` and `jazzy-fixture-reviewed/` retain `summary.json`, full approved
   left/right bound+nominal geometry, and randomized `cases.json`. Summaries
   include exact configuration, source SHA256, seed, environment and command.
   `source-manifest.json` and `sources/` retain the reviewed source/config/docs.

## Limits and proposed next step

This gate supplies geometry and contract only. It does not prove tracking,
actual stops/pivots, collision avoidance, observed free space, localization
accuracy, mission coverage, Pi 5 feasibility or hardware readiness. No upstream
limits, sampling, motor response, clearing or localization settings changed.
The upstream 0.70016 m localization/truth disagreement and perception limitations
remain in the approved design. Nominal translation excludes pivot time and
is not actual traveled distance or survey area.

Future E execution/detour paths must retain this immutable nominal reference
and segment metadata. Future runtime consumers must enforce A epoch/freshness
checks on previously exported paths; B cannot revoke ROS actions on its own.
Construction guard values are software limits, with no target-board profiling.

No architecture or acceptance change is requested. Proposed next step after
lead review: **C — isolated Nav2 Jazzy RPP FollowPath and explicit Spin action
integration**, verifying installed APIs/types and using synthetic known-free
costmaps with captured velocity output. No drivetrain connection until D.
Stop here; C through G remain unstarted.
