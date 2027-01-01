# Rover navigation plan

The December 22, 2026 design defines the navigation contract and simulation
objectives. The [navigation package](../../Rover/src/rover_navigation/README.md)
documents the interfaces. The [map integration review](navigation_component_e0_report.md)
records a later change to the prototype's treatment of unmarked cells.
The [wheel-only route](navigation_component_d_wheel_report.md) and
[disconnected executive checks](navigation_component_f_repeatability_report.md)
show the limits of the current evidence.

## Mission and scope

The rover deploys from a rocket at an unknown position and heading in a largely flat, open desert. It must follow a configurable, deployment-relative lawnmower reference, detour around obstacles, and return to the original path when feasible. Navigation must run onboard without dependence on GPS, predefined geographic coordinates, a preloaded global map, or a ground-station connection.

This MVP is path-based navigation, not general destination-based navigation. The reference path generator supplies deterministic geometry; the navigation executive follows a supplied route and reports execution outcomes. Mission manager is a separate future MVP.

The final hardware design and operational thresholds remain unqualified. The current planning model assumes small tracked/skid-steer rover geometry (roughly 225 × 85 × 85 mm body and 150 mm track contact length, subject to design changes); use the simulated model's actual derived footprint and mounting transforms, not those approximate dimensions as hardcoded constants.

## Architecture and ownership

```text
Future mission manager (OUT OF SCOPE)
       OR explicit navigation test harness (this MVP)
                          |
      route parameters / explicit start / cancel / authorization
                          v
  A: fixed deployment-relative transform -> B: immutable route geometry
                          |
                          v
  F: navigation executive (FSM, progress, health, bounded recovery)
       |                   |                     |
       |                   v                     |
       |      E: detour planner / rejoin         |
       |                   ^                     |
       |        authoritative perception map     |
       v                                         |
  C: FollowPath (RPP) OR Spin       expiring authorization lease
       | isolated velocity topics                |
       v                                         v
  D: command selector <----- manual/scripted requests (separate inputs)
       |
       | /rover/cmd_vel: TwistStamped
       v
  existing command gateway (limits, ramps, independent watchdog)
       |
       | /diff_drive_controller/cmd_vel
       v
  existing drivetrain controller -> simulated rover

  Canonical /odom + TF and perception health feed navigation;
  ground truth exists only in offline scoring.
```

The selector owns command authority. The executive owns route execution and navigation health. The planner checks paths and replans against perception snapshots. The gateway alone publishes downstream commands.

## Design parameters

The values below describe the approved simulation plan. The configuration files supply runtime values. The physical limits require hardware validation.

| Setting | Value | Status |
| --- | --- | --- |
| Survey length/lanes/spacing | 2.4 m / 3 / 0.8 m | Approved test fixture only |
| First lane change | Left | Approved configurable default |
| Reference sample spacing | 0.05 m | Approved initial |
| RPP control rate | 20 Hz | Approved initial |
| Desired translation | 0.15 m/s | Approved initial |
| Fixed lookahead | 0.20 m | Approved initial |
| Spin speed | 0.5 rad/s | Provisional engineering initial, validate |
| Estimated endpoint / heading tolerance | 0.05 m / 5° | Approved configurable |
| Stationary thresholds / dwell | 0.01 m/s, 0.03 rad/s / 0.2 s | Provisional, validate feedback |
| C&C velocity bounds | ±0.30 m/s, ±0.75 rad/s | Preserve existing |
| C&C acceleration bounds | ±0.30 m/s², ±0.75 rad/s² | Preserve existing |
| Gateway frequency / source timeout | 20 Hz / 250 ms | Preserve existing; shared freshness budget |
| Downstream watchdog | 500 ms | Preserve existing; simulation clock |
| Path check horizon | 0.5 m | Approved initial; increase or stop as measured validity requires |
| Rejoin search | 2 m forward, 1 m lateral either side, 0.25 m step | Approved configurable bounds, not sensed range |
| Health warning / unavailable | 300 ms / 500 ms | Approved configurable; enforce earlier hard invalidity |
| Authorization heartbeat / lease | 20 Hz / 250 ms | Approved configurable |
| Stable readiness | 500 ms | Approved with continuously advancing valid data |
| Progress / time window | 0.05 m or 5° / 3 s | Approved phase-specific configurable |
| Blocked retry | At most one, only on material map change | Approved; wait limit 3 s provisional |
| Planner deadline / action deadline | 2 s / 2× nominal + 5 s | Provisional, validate and report |
| Physical simulation objectives | P95 straight cross-track ≤0.10 m; endpoint ≤0.10 m / 10° | Approved provisional, not hardware acceptance |
| Core run repetitions / endurance | ≥3 independent runs / 10 min | Approved |

## A — Deployment-relative reference and path contract

Approved design: fixed origin in existing odom, initial rover heading, explicit start after deployment/readiness, internal planar transform, path-based navigation only.

### A.1 Reference definition

When explicitly started, after the rover has settled and valid fresh stationary odometry is available, capture (x0, y0, yaw0) from canonical odometry. Mission +X is the initial rover forward direction projected into the horizontal plane; +Y is left. Validate orientation projection, nonfinite data, frame, timestamp and transform consistency. No reset of Point-LIO, additional required TF publisher or map frame. Use one immutable SE(2) transform for the entire route:

```text
x_odom = x0 + cos(yaw0)*x_mission - sin(yaw0)*y_mission
y_odom = y0 + sin(yaw0)*x_mission + cos(yaw0)*y_mission
yaw_odom = wrap(yaw0 + yaw_mission)
```

Internally retain mission ID/reference epoch and transformed reference. A normal pause/resume within the same valid epoch retains the same origin. Clock rewind, odometry reset or invalidation revokes authority and requires a new explicit start/reference, never silent recentering. Duplicate start must not move the origin mid-route. No automatic start at process launch. Production deployment detection and persistence are out of scope.

### A.2 Contract and gate

The internal path representation may use standard nav_msgs/Path in odom, properly stamped with valid normalized orientations; C uses Nav2 FollowPath for segment requests. Do not expose general NavigateToPose or a point-goal navigation API. The final mission-manager-facing request/result contract is deferred to its own MVP. A is geometry/contract only, no actuation. Test translations, rotated starts, heading wrap, correct left direction, invalid/stale pose, duplicate start, invalid epochs and exact frame conversion.

## B — Reference path generation

Approved design: ordered immutable lane and connector segments; forward travel everywhere; stop, pivot 90°, translate, stop, pivot 90°; sample initially 5 cm; first transition left by default; configurable length, lane count and spacing.

### B.1 Geometry and metadata

Separate pure route geometry from execution and mission policy. Parameters: lane length L > 0, lane count N (positive integer), spacing S > 0, lateral direction sign d (+1 left, −1 right), sample spacing > 0. Validate finite values and reasonable bounds before constructing paths; handle one lane, short segments and non-divisible spacing. First lane goes along +mission X. Alternating lanes go in opposite longitudinal directions but rover faces forward for each. For zero-index lane i, lateral coordinate y = diS, with x from 0 to L for even i and L to 0 for odd i. Connect adjacent endpoints. Include exact endpoints once per segment, sampled with tangent yaw; no duplicate XY samples encoding in-place rotation inside a translational path, no per-pose timing, no artificial continuous sharp corner at speed.

Preserve stable route/segment/lane IDs, ordered segment index, arc-length and direction metadata, desired start/end headings, and original geometry separately from execution/detour paths. Centerline extent is (N−1)S and nominal translation distance NL+(N−1)*S. For 3 × 2.4 m and 0.8 m spacing, width=1.6 m and nominal translation=8.8 m, with four in-place pivots across two lane transitions. This is a test fixture only, not actual coverage area or final mission width. A's transform is applied consistently once.

### B.2 Gate

Test orientation and alternation, exact endpoints, connector continuity, parameter validation, bounds, one lane, non-divisible segment sampling, total lengths, arbitrary deployment pose and left/right shifts. No generated wheel/velocity commands. Optional RViz reference visualization. Final dimensions/coverage policy deferred to mission manager.

## C — Path tracking and explicit heading transitions

Approved design: stock Nav2 Jazzy Regulated Pure Pursuit (RPP), 20 Hz, 0.15 m/s, fixed 0.20 m lookahead, explicit Nav2 Spin action, estimated position/heading/stopped verification at 0.05 m/5°.

### C.1 Internal actions and isolation

Use FollowPath for one active translational segment (or validated detour in E). RPP tracks a path; it does not create a new detour. Do not introduce DWB, MPPI, custom controller or NavigateToPose by default. Use Nav2 Spin explicitly between lane/connector translations; compute wrapped relative angle from current canonical heading to the desired next absolute odom heading, not a timer or blindly commanding exactly 90° regardless of error.

The controller server owns its internal local costmap. At C, use controlled test-only known-free costmap and isolated velocity sink/command capture, with no connection to live drivetrain until D's authority gate. E resolves actual perception integration. Verify installed Jazzy versions and lifecycle/action types before integration.

### C.2 Execution sequence and configuration

Track → request zero/decelerate → verify estimated endpoint and stopped motion → align (Spin) to next desired bearing → settle and verify heading/stopped motion → authorize next translation. Use C tolerances at segment completion; ensure end yaw and following segment start are intentionally distinct at a corner. RPP must not substitute an implicit rotating translation for the approved explicit stop/pivot/translate/pivot sequence. Use configured RPP rotation behavior only as consistent with explicit sequencing, never overlapping Spin authority. No reverse path following. Keep collision detection enabled (validated footprint/map at E). Configure desired rotation ~0.5 rad/s and angular acceleration ≤0.75 rad/s² provisionally, respecting gateway envelope; validate mixed curvature/saturation and do not add a second smoother. Assess stopped goal checker and explicit stationary guard; configure candidate 0.01 m/s, 0.03 rad/s for 0.2 s with measured feedback/noise validation. Goal result alone is not evidence of actual stopped motion or physical accuracy.

### C.3 Gate

Verify valid action/command types, segment tracking and pivot sequencing, tolerances/settling, no reverse or simultaneous velocity output, requested velocity envelope/frequency, cancellation/stale pose, synthetic collision-free fixture tests. After D, evaluate actual closed-loop behavior in controlled free-world simulation and score estimated versus offline truth. Report known localization disagreement; do not tune upstream here.

## D — Command authority and C&C integration

### Existing gateway authority

Preserve existing C++ command_gateway as sole /diff_drive_controller/cmd_vel publisher. Do not duplicate wheel conversion, smoothing, acceleration/velocity limits or bypass the gateway. Existing contract /rover/cmd_vel TwistStamped (base_link, valid nonzero ROS stamp); gateway uses 20 Hz steady-time output, 0.25 s source timeout, signed +/-0.30 m/s and +/-0.75 rad/s velocity bounds and same numerical acceleration bounds per second, 0.5 s downstream watchdog in sim time. Keep limits unchanged. Gateway ramps to zero, not an independent hardware E-stop.

### Explicit runtime selector and compatibility

Implement explicit command selector in integrated bringup, sole publisher to /rover/cmd_vel there. Separate input topics for existing keyboard/script sources (only one selected as needed), Nav2 FollowPath controller, Nav2 Spin behavior. Names are illustrative, use configured remappings. Keep existing standalone C&C launch and interface compatible. Runtime switching is approved; startup-only selection was rejected for integrated navigation. Never infer takeover from incoming Twist traffic or idle manual zero heartbeat. Manual override explicit, cancels/inhibits autonomous actions, waits for verified stopped state, requires deliberate input after takeover. No auto-resume on release of control; explicit re-arm/start after faults or manual ownership, mission resume contract deferred.

### Authorization and handover protocol

Selector defaults disarmed/zero; modes disarmed, manual, scripted, autonomous (track/spin/idle subphases). Exactly one authorized source/phase; action completion, cancellation, fault, invalid input, shutdown or mode transition revokes authorization promptly, zeros target, invalidates cached requests; use action terminal/cancellation acknowledgment plus stopped verification before next phase can drive. Reject pre-transition data and late commands; use phase fencing and receipt/stamp checks; TwistStamped itself does not carry action IDs, so do not claim ID tagging unless implemented. If cancellation cannot be confirmed, remain inhibited. Explicit start/readiness separate from launch/mode selection. The test harness supplies explicit authorization; no deployment/mission manager implementation. No silent fallback to other motion source.

### Stamped velocity interface

Configure stamped velocity outputs for both Nav2 servers in installed Jazzy (default false in documented Jazzy); verify exact publisher types, frame and timestamps with actual messages. Preserve source timestamps; do not re-stamp stale commands as current. If stock Nav2 emits missing/empty frame, inspect actual semantics and propose narrow adapter (only known trusted body-relative Nav2 outputs, preserve original valid timestamp, reject unexpected nonempty frame and invalid messages); no weakening gateway validation or automatic timestamp fabrication. Verify use_sim_time consistency, pause, rewind and stale/malformed/future stamps, monotonic receipt age. Ref https://docs.nav2.org/jazzy/configuration_and_development/migration_guides/iron/Iron/ ; https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_behavior_server/ .

### Timeouts and stop semantics

Forward only fresh valid selected requests as received (no repeated re-stamping/replaying nonzero requests); use existing 0.25 s source timeout as initial maximum selector age budget, configurable and no stacking another 0.25 s of nonzero output after source expiry. Explicit zero target on revoke/failure when possible; gateway independently times out if selector dies. Zero generated by selector is a new intentional stop request, not repackaged stale motion. Verify time from last valid input, cancellation and stop, under scheduler/clock pauses. Do not introduce additional velocity smoother without demonstrated need; configure Nav2 below existing gateway envelope. Preserve gateway limits under all modes.

### Gate and acceptance

D authority tests: startup disarmed; valid source -> gateway -> drivetrain; only one publisher per boundary in integrated launch; inactive source and conflicting commands ignored; invalid/expired/future stamps and bad frames; action cancel/transition late messages; manual takeover and no spontaneous resume; crash/timeout of each chain element; sim clock pause/rewind; compare actual command ramp and true measured stop with ground truth offline. Controlled obstacle-free simulation only (C test fixture); E must resolve collision checking / costmap correctness before obstacle avoidance testing. F adds full navigation health supervision, retry policy. Report failure and obtain review before changing architecture or safety contract.

## E — Obstacle-aware detours and rejoin

### Nominal versus execution path

Maintain immutable ordered nominal route/segment IDs and separate execution path. Track along-segment progress by ordered arc length, not closest point on all parallel lanes; do not advance lane or claim area coverage simply because rover detours past a blocked interval. Keep progress/coverage gaps for mission manager. Same treatment of lane connectors; if required end transition blocked, stop and report to F rather than quietly skip or switch lanes.

### E0 — Free-space qualification and simulation isolation

The original conservative costmap marked unobserved cells as unknown. The [E0 launch profile](navigation_component_e0_report.md) later allowed unmarked cells by default for the prototype. Occluded or missed obstacles can still occupy these cells. Clearing remains disabled after the pass-over hazard. Hardware use requires positive free-space evidence and validated near-field stopping.

### E0 — Authoritative map integration

A single perception producer owns the map. The controller mirror and detour planner consume its guarded snapshots. They must agree on raw costs, origin, frame, footprint, validity, freshness and generation. Stale or incomplete data blocks motion. The swept corridor check applies independently of the Nav2 plugin.

### Collision monitoring and planning trigger

Use event-triggered stop-plan-validate-execute-rejoin; monitor current execution corridor and swept rotation footprint at map updates (configured 10 Hz map update, 5 Hz publication, do not assume faster fresh snapshots) and before forwarding nonzero authority. Use RPP collision detection ON as extra check, not sole guarantee: carrot/time capped. Stop on stale map/pose, blocked braking corridor or invalid current path. Configurable anticipatory path check provisional 0.5 m ahead (not fixed stopping distance); use max of measured latency/braking/footprint uncertainty budget and horizon, cap movement to validated sensed corridor, stop if evidence insufficient. Characterize true braking incl. sensor cadence, map publication/compute, selector and gateway ramp, slip and pose error. No production safety endorsement.

### Detour algorithm and motion feasibility

Approved cost-aware local A* (use stock Nav2 SmacPlanner2D via bounded internal planner interface with costmap ownership verified; if can't reuse without incompatible changes, present alternatives before implementing custom planner). 2D holonomic candidate path, not proof skid-steer can execute; include actual polygon footprint, swept translation and rotation, conservative planning collision radius derived from farthest padded footprint corner if needed, validate interpolation and endpoint. Avoid arbitrary reverse maneuvers. If sharp corners need explicit stop/Spin then next translation or safe collision-validated smoothing; do not smooth through obstacle. RPP follows only accepted path. Alternatives deterministic side-step waypoints (simple, poor for irregular obstacles), Hybrid/Lattice (orientation aware, more tuning). No full Nav2 NavigateToPose, no independent planner global map.

### Rejoin selection, path scoring and accounting

On obstruction: freeze nominal progress, stop/cancel and take fresh map+pose; select candidate rejoin points strictly ahead on same active segment outside obstructed interval (configurable spacing e.g. 0.25 m, first bounds 2 m ahead and +/-1 m lateral for sim fixture; bounds are search limits not reliable sensed range). Rejoin must satisfy exact requested pose tolerance and safe heading alignment; planner goal tolerance must not silently end short. Compare feasible paths on both sides as map permits. Prefer least skipped nominal interval, then tradeoff lateral deviation, path length, graded inflation/unknown costs and clearance; hard collision and unknown execution gates separate from scoring. Keep same-side committed path unless blocked or invalid (hysteresis, no constant flipping), event-driven replan only on obstruction/invalidity, bounded attempt/time limits and report no valid path to F. Revalidate fresh map before moving, continue monitoring swept corridor including corners and stop; no motion into unvalidated unknown in default mode. At rejoin verify estimated distance, heading and settled status per C as needed, then continue remaining original path; record bypassed interval separately, no nominal regeneration.

### Gate and acceptance

Tests: free map no deviation; isolated obstacles on center/left/right; both sides possible tradeoff; long/clustered walls, blocked lane endpoint, nearby parallel lane, occlusion, narrow clearance and blocked Spin; rolling origin shift and stale map, obstacle appears after plan, false mark retained, pass-over no incorrect clearing; unknown vs known free behavior; planner runtime bounded, no path stops, no loops/oscillation; quantitative cross-track error, detour length and skipped survey distance, clearance offline, physical-vs-estimated truth, detection-to-stop time. Stop and review each sub-gate; no change to default lidar sampling, localization, perception clearing or hardware criteria without approval.

## F — Navigation supervision, progress and faults

### Executive state machine and scope

Implement deterministic explicit finite state machine (FSM), no full Nav2 BT Navigator/mission manager. Internal navigation executive for ordered segments: DISARMED -> READY (no motion) -> TRACK -> STOPPING/SETTLE -> ALIGN/SPIN or PLAN_DETOUR -> TRACK_DETOUR -> REJOIN/SETTLE -> TRACK; COMPLETE, BLOCKED, FAULT, CANCELLED separate outcomes; manual takeover revokes autonomy and suspends execution. Model motion authority orthogonally to route state to avoid ambiguous arm status. No auto start on launch. On COMPLETE/cancel/fault stop and verify; stop failure remains fault/inhibited. Report state transitions with reason and context. Internal route fixture/API for tests; no final external mission API, deployment sensing, coverage selection, mission duration/energy or skip/revisit policy. Preserve nominal mission transform and progress within valid epoch.

### Health inputs and epoch handling

Executive monitors canonical /odom and matching odom->base_link (fresh original stamps, valid pose/frame/covariance/velocity, clock and epoch), perception pipeline + costmap diagnostics and validated authoritative map generation/consumer freshness, lifecycle/action readiness/feedback/results, selector authorization, execution progress and command freshness. /odom model covariance provisional, no arbitrary hard covariance threshold; freshness is not accuracy. Wheel feedback useful for independent motion sanity/stopped checks where validated; no fusion or claim of true drift detection. No simulator truth to runtime. On reset/rewind or reference invalidation disarm and require explicit new mission origin/start.

### Independent authorization lease

Implement integrated executive+health evaluator and independent selector-level expiring autonomous authorization lease. Executive refresh 20 Hz provisional, monotonic receipt + epoch/stamp fencing, expiry <= shared 250ms command authority budget; valid command must satisfy both current lease and source freshness, no cached re-arm or additional timeout stacking; selector terminates nonzero target even if Nav2 keeps publishing after executive death. Selector/gateway/drivetrain watchdogs remain independent. Do not implement new motor controller or hardware emergency-stop.

### Freshness, readiness and hard motion gates

Configurable freshness reporting 300 ms warning, 500 ms unavailable aligned with perception. Hard motion inhibit as soon as input violates its validated age/validity budget (e.g. perception map/pose acquisition max 300 ms), invalid transform/epoch or fault, even before 500ms unavailable; 250ms command/lease budget independent. Distinguish slow diagnostics periodic heartbeat from underlying source timestamps/generation; inspect actual publication cadence, use transition status + direct acquisition/receipt ages and live health rather than blindly applying 300ms to a slow diagnostics publisher. If thresholds conflict with normal rates, report and request tuning approval; do not mask latency. Readiness requires fresh compatible inputs, action servers active and current map, stopped, valid epoch; readiness itself does not imply D authorization. Stable readiness 0.5s with advancing valid data, no auto motion solely on readiness.

### Phase-aware progress and deadlines

Stuck/no-progress detection phase-specific configurable: translation progress >=0.05 m along active validated path within 3 s (not Euclidean displacement alone); spin progress >=5 deg toward requested heading within 3 s; exempt intentional stopped planning/settling and transition/near-target conditions, bounded separately. Use C tolerances and validated measured stop checks, avoid false triggers on slow approach. Overall per-action deadline derived from segment length / configured speed or angle / rotation rate plus configurable margin (candidate 2x nominal + 5s, validate); planning deadline provisional 2s total per bounded search, test on compute target; stop if exceeded, no hidden unbounded retry. Keep timeout clocks and sim pause behavior explicit.

### Fault and retry policy

Fault policy: expected obstacle event follows E stop-plan-rejoin; no feasible detour -> BLOCKED, stopped, report to supervisor/fixture (no blind backup/spin, costmap clear or automatic lane skip). Allow at most one conditional retry while stopped for a materially changed relevant map within bounded wait (candidate 3s, configurable), not repeated search on unchanged map or auto clearing. Critical invalid/stale odom/TF, perception unavailable or invalid motion evidence, clock/reset, authority loss, validated no-progress/action failure -> latch motion inhibit, cancel and request zero; explicit resume authorization only after recovered readiness, valid retained mission reference and revalidated route; future onboard mission manager may grant this (not human-dependent). Manual takeover/cancel never automatically re-arm. If cancellation cannot be confirmed or stop verification fails, remain inhibited. If mission epoch invalid, no resume, explicit new start. Expected planning obstruction is not a critical fault; bounded normal replans do not require operator approval. Do not treat generic stale fault as automatic recoverable motion.

### Diagnostics and route result semantics

Diagnostics: standard ROS2 diagnostics navigation/executive, structured internal progress/status to later mission manager (route/segment IDs, state, action/phase, progress arc length, current detour/rejoin, skipped intervals, blocked/failed reason, last valid data ages, retry counters, authority, final outcome); exact public mission contract deferred. Periodic summaries candidate 1 Hz and transition-based logs; preserve timestamps, no per-cycle log flood. Status/telemetry are not safety lease. Test no false COMPLETE; COMPLETE means all required segments executed or explicitly accounted bypass intervals and stopped, not coverage of skipped terrain. BLOCKED is incomplete. Snapshot route progress can aid later resume, no restart persistence or recenter.

### Gate and acceptance

Verification: startup missing dependency and disarmed ready; lifecycle failures; stale and malformed odom/TF/map, map health stale despite messages and paused clock/rewind; controller/action and executive crash with commands still arriving; no-progress translation and spin; blocked/changed/unchanged map; retries bounded; cancel during track/plan/spin/settling, manual control handover and explicit resume; completion with and without bypass gaps, incomplete route blocked; measure fault detection to zero target to actual stopped separately; offline truth only. No ground station required. F gate before G full integrated validation.

## G — Simulation and performance validation

### Three-tier testing methodology

Use tiered validation: (1) deterministic pure unit/geometry/FSM and isolated ROS action/command tests with synthetic fixture costmaps; (2) Gazebo closed-loop controlled scenarios using real software stack, simulated LiDAR/IMU, canonical /odom and audited perception map, with unknown traversal explicitly opt-in experimental only if needed; (3) integrated repeatability and performance/endurance. No simulator ground truth feeding runtime navigation, perception, control or localization; only offline scoring. Synthetic maps are isolated fixtures, not operational evidence. Do not declare hardware-ready or free-space qualification if actual evidence absent.

### Scenario fixtures and upstream regression constraints

Reuse Jazzy/Harmonic launch and test conventions, original rover model and all default localization, sensor, C&C and perception configs. Dedicated navigation validation world/scene generator plus existing perception lawnmower 3 lanes x 2.4 m, spacing 0.8 m reference fixture (8.8m nominal translation). Create free, center/left/right offset obstacle, multiple/cluster, narrow gap, long/wall no detour, lane end/connector/rotation blocked, changing map, rolling map origin shift, occlusion/pass-over/unknown, start poses with varied translation/yaw, fault injection cases. Obstacle geometries/positions controlled and exact in offline metadata; keep sufficiently tractable known-map cases distinct from sensor limitations. No auto changing scan density, motor response opt-in, localization covariances, clearing, limits or route requirements. Review/approve changes with lead, baseline remains intact.

### Repeatability and endurance

Approved run matrix: deterministic tests every change; minimum 3 independent fresh sim runs per core feasible scenario (free nominal, single left/right detours, clustered feasible, blocked/stop), vary start orientation/scan phase across trials via explicit fixtures, at least 5 total attempts on any previously intermittent failure scenario if needed; faults repeat as practical and retain every failure. Run isolated serial, fixed declared seeds/versions/time intervals, no claiming statistical reliability from small samples. One 10-minute continuously active representative navigation endurance test via test route geometry long enough to exercise the stack, no full mission manager, plus shorter regression workloads; monitor health, real-time factor and memory.

### Acceptance criteria and physical accuracy objectives

Hard gates in deterministic/controlled sim: exact frame/route transform and endpoints, one authorized source/gateway path, no unexpected motion, no known-obstacle footprint intersection in accepted plan, no physical collision in selected feasible runs (offline true geometry/contact validation), no unauthorized motion under injected faults, no silent skip/clear/recenter, bounded replan/timeout, stop on blocked path, no false complete. Each feasible fixture must complete in configured bounds or report failure (stop acceptable for safety, not success for a feasible route). Blocked cases must stop and report BLOCKED, not COMPLETE. Unknown experimental sim result not physical safety proof. Evaluate estimated endpoint <=0.05m/5deg stopped per C; physical truth cross-track, endpoint/yaw, detour clearance, drift and correct lane-rejoin separately. No equating 5cm estimate test pass to actual physical accuracy. Existing opt-in localization/motor-response 0.70016m peak disagreement accepted at prior closeout but original 0.5m failed; default baseline unchanged. Approved provisional true-path simulation objective P95 lateral cross-track <=0.10m on nominal straight tracked sections, endpoint <=0.10m/10deg (not final hardware requirements); report max/RMS/percentiles, physical path and drift, if missed do not waive or retune silently; report the failed physical objective separately from functional/estimated-pose results and request lead approval before remediation or changing the gate. No fabricated accuracy target for detour clearance beyond padded footprint/noncollision and measured minimum clearance; characterize overhang/sensing limits. Record skipped length, detour length, deviation, collision distance, discontinuity and stop response.

### Performance measurement

Performance: compare existing localization+perception and C&C baseline against integrated navigation with same world/config and matched route/load/time windows where practical (scripted baseline may trace different actual path; disclose confound). Prefer matched replay/isolated synthetic planner workload for incremental computation comparisons; avoid running actuator/control on bag replay. Separate minimal debug-off baseline and separately recorded bag/debug workload, no apples/oranges comparison. Measure per-node and totals CPU/RSS (report units one core vs total; double-count shared RSS caveat), controller update intervals/deadline misses and command ages, plan duration distribution, map and odom ages/rates, sensor pipeline latency, RTF, time to fault detection/zero target/commanded stop/actual stop, mission-independent availability. 20Hz controller nominal 50ms period, existing 250ms command/lease budget and perception validity enforce, report p50/p95/p99/max and misses; candidate planning deadline 2s, action timeout 2x nominal+5s and retry wait 3s pending experiment. Do not require arbitrary CPU % hard gate before baseline; report hardware/VM architecture and memory. Actual Pi 5 feasibility not proven by development VM; target-board profiling/physical validation later.

## Validation stages

| Gate | Scope | Expected review artifacts |
| --- | --- | --- |
| A | Reference transform, request contract | Unit tests; frame/epoch behavior |
| B | Pure path geometry | Route metadata and deterministic geometry fixtures |
| C | Controller and explicit Spin action | Isolated action/command tests; no drivetrain until D |
| D | Command selector, handover, existing gateway | Source ownership, freshness/fault tests and free-world closed-loop behavior |
| E0 | Authoritative costmap and unknown policy | Consistency/encoding, lifecycle, age, controlled simulation profile and unresolved free-space qualification; pause for review before E remainder |
| E | Candidate detours and rejoin | Deterministic planner results and approved-class simulation experiments, physical-vs-estimated truth and blocked outcomes |
| F | Supervisor and independent authorization | Fault injection and bounded recovery results |
| G | Full integration and assessment | Three-tier test report, repeated runs, endurance, baseline comparison, known limitations |

## ROS 2 Jazzy references

- FollowPath action: https://api.nav2.org/actions/jazzy/followpath.html
- Spin action: https://api.nav2.org/actions/jazzy/spin.html
- RPP: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/
- Controller server: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/
- Stopped goal checker: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/controller_server_plugins/stopped_goal_checker/
- Behavior server: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_behavior_server/
- Jazzy stamped velocity compatibility: https://docs.nav2.org/jazzy/configuration_and_development/migration_guides/iron/Iron/
- Smac 2D: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/smac/smac_2d/configuring_smac_2d/
- Planner server: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_planner_server/
- Costmap configuration: https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/
