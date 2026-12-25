# Navigation D: startup, sparse-scan and executor repair

For continuation, use the [current fresh-agent handoff](navigation_component_d_clock_delivery_handoff.md).

The later [clock publication diagnosis](navigation_component_d_clock_publish_report.md)
locates publication mutex waiting, retains failed QoS/async comparisons and an
invalid UDP environment intervention, and prepares a separately reviewed
clock-participant discovery profile. Component D remains PARTIAL.

December 23, 2026 (artifact names use UTC December 24). Component D remains
**PARTIAL**. Static qualification passes; the first-lane retry fails. This report records the
bounded continuation authorized by the user: repair admission and sparse-scan
support, qualify the disarmed candidate, then conditionally test the original
first lane and isolated turns. Full-route testing and default adoption remain
outside this continuation. Features remain off by default.

## Changes and evidence

Reviewed patches 6–8 extend the existing opt-in internal wheel-aid implementation.
The patch helper upgrades only exact reviewed prefixes and refuses unrelated
vendor edits; generated upstream diagnostic logs are preserved.

- Startup now requires positive simulation time, a structurally valid fresh
  LiDAR scan, and a fresh finite IMU. A separate five-second startup deadline
  bounds unavailable startup. Pre-admission IMUs are logged and never sent to
  the filter. Their absence from filter receipts is explicitly reported.
- Sparse normal estimation tries 8, 16 and 32 neighbors within the existing
  0.75 m radius, retaining rank and planarity checks and adding a 1 cm maximum
  support residual. The retained 554-point stationary fixture now yields 230
  matches, above the unchanged 194 required; the original method yielded 172.
  Wider support is tested against corners, outliers, lines and degenerate floor
  geometry. Registration thresholds remain unchanged.
- Raw scans and wheel evidence can await matching clock/IMU data within their
  existing freshness budgets. No future-dated data reach the filter. A scan
  waits at most the existing 20 ms alignment bound for causal wheel evidence;
  absent evidence releases it unaided. Nothing invents a zero-speed measurement.
- A diagnostic journal records processing phases and thread CPU time. This
  instrumentation alone is not a scheduling repair.
- The qualified profile now keeps one main executor associated with the node.
  Previously, the main loop constructed, attached and removed an executor on
  every iteration while the dedicated IMU executor was active. Default mode
  retains its prior executor lifetime. A real ROS regression delivers all 600
  paced 1 ms IMUs through the dedicated subscription with the persistent main
  executor active.

The command path, canonical odometry owner, model geometry and outgoing frame
conversion remain unchanged. Wheel updates affect Point-LIO's internal state;
no outgoing twist overwrite, truth-aiding or command-derived measurement is used.
Truth and native physics data are used offline only.

## Limits preserved

IMU intake/filter capacity 256; maximum admitted acquisition/receipt age 150 ms;
raw scan bound 8; wheel evidence bound 128. Registration still requires at least 80
matches and 35% coverage, condition at least 1e-5, RMS below1 cm and the existing
motion/uncertainty/dwell guards. Navigation still requires 5 cm/5 degree estimated
endpoint, full linear norm 0.01 m/s, angular norm 0.03 rad/s, advancing 200 ms dwell,
and the original 3 s settle deadline. Selector/gateway watchdogs are unchanged.

## Retained attempts before the executor repair

All evidence lives under
`Rover/artifacts/navigation/d-wheel-repair-20261224T023218551282Z/`.
Each attempt preserves its executable, source snapshot, raw inputs, configuration
and collection summary. Failures before the predefined window are failures.

| Attempt | Outcome | Finding |
| --- | --- | --- |
| `baseline-fidelity-1` | PASS | Six-patch disarmed input control; 9,221 native IMUs. |
| `candidate-fidelity-1` | FAIL | Intake overflow before the window; 258 ms between drains. Geometry already produced 230 matches and applied rest updates. Stall cause remains unresolved. |
| `candidate-traced-1`, `candidate-traced-2` | PASS | Seven-patch complete static input, canonical stationary and geometry gates; 9,141/9,109 native IMUs, 34/33 valid registrations with matching applied rest updates. |
| `baseline-fidelity-2` | FAIL | ROS clock/IMU delivery stalls while native Gazebo stamps advance; future IMU expires. This is not evidence that physics paused. |
| `baseline-fidelity-3` | FAIL | Raw scan processing age during another ROS clock/IMU delivery stall. Cause not uniquely isolated. |
| `baseline-service-1` | PASS | Existing-node live ROS service inspection; 9,333 native IMUs. |
| `candidate-service-1`, `candidate-service-2` | PASS | Same seven-patch binary, two complete static windows; 9,265/9,246 native IMUs and 34/34 valid registrations with applied rest updates. |
| `lane-1` | FAIL before arming | Estimator receive skipped 44 IMUs present at both native Gazebo and independent ROS observer. Runtime queue was below capacity. Nav2 servers had not started; no motion request occurred. |

The fixture now queries the same live hardware claims and parameter services
through its existing ROS node, saving typed responses and asserting all 12 wheel
claims and actual geometry. Avoiding extra CLI participants reduces disturbance;
it is not a demonstrated fix for every middleware stall.

The missing estimator receipts in `lane-1` motivated patch 8. Stable executor
association is a testable candidate repair, not an established unique cause.
Earlier failures remain part of the reliability record even if later runs pass.

## Current verification checkpoint

The eight-patch isolated build passes. Nine runtime tests pass; combined with
the previously passing pure admission, sparse geometry, measurement, frame and
native-output tests, 46 C++ cases pass. All 22 patch upgrade/preservation and scorer
regressions pass (225.26 s). The control and two aided complete static windows pass. The lane retry fails; see the delivery audit below.

Exact candidate SHA-256:
`a24e974b6703eb0cb13380f1c792222d047bbe23c9b73334c85c672bbd146406`.
Main installed baseline SHA-256 remains
`f640049fcdba84effad590898686e4694a747501b01941f99173c28edc63a695`.

`qualification-protocol-v3.json` predeclares fresh disarmed control and two aided
attempts on this binary before another lane attempt. Every interval in the full
predefined static window must qualify, match an applied rest update and meet
boundary-inclusive coverage. A passing lane is required before either turn.
No full route or default adoption follows from these checks.

### Eight-patch results and delivery audit

| Complete attempt | Native IMUs in window | Maximum receipt age | Rest registrations/updates | Outcome |
| --- | ---: | ---: | ---: | --- |
| `baseline-stable-1` | 9,190 | 35.157 ms | Aiding off | PASS |
| `candidate-stable-1` | 9,152 | 56.106 ms | 34/34 | PASS |
| `candidate-stable-2` | 8,691 | 66.151 ms | 32/32 | PASS |
| `lane-stable-1` | Window incomplete | Window incomplete | Motion gate failed | FAIL |

All three static attempts use the same installed executable. Neither aided
window has missing, duplicate or future IMU callbacks. Every static registration
is valid and matches an applied rest update. Maximum full canonical linear
norms are 0.0000008515 and 0.0000039228 m/s, respectively.

The lane retry starts a FollowPath action and briefly moves. Nav2 publishes the
same acquisition stamp, 9.671 s, twice about 50 ms apart while ROS time is frozen.
The selector correctly revokes authority; cancellation is acknowledged. The
estimator's IMU receipts pause for **334.465 ms**, then a catch-up burst exceeds
the unchanged intake limit: 257 samples arrive within **8.662 ms of the last
drain**. The overflow occurs in phase 4, but its current phase span is only about
8.6 ms; this does **not** establish a long filter computation as the cause.
There is no completed validation-end window and no motion PASS. Turns remain
blocked. See `lane-stable-1-delivery-audit.json` and its failed score.

The original recordings lack native wall-clock receipt times, so they cannot
uniquely locate this delivery pause in Gazebo, its bridge or ROS scheduling.
A passive diagnostic records native and ROS IMU/clock arrivals with authority
disarmed and plans to activate Nav2 servers. Its predefined two 15-second
attempts cannot substitute for qualification or motion acceptance.

An identity bookkeeping error was caught during the lane launch: the earlier
`eight-binary-manifest.json` contains the **build** executable hash `cd25…`,
rather than the installed executable hash shown above. CMake installation
removes the build RPATH. All actual control, aided and lane executable copies
agree on `a24e…`; the runner checks this identity before motion. The original
manifest and post-launch correction are preserved in
`eight-installed-binary-audit.json`. No test result is transferred across binaries.

### Clock delivery diagnostic

`delivery-loaded-1` completes the full 15-second wall-time diagnostic with Nav2
active, no arm or action request, and one observed `/clock` publisher,
`rover_clock_bridge`. Its window contains 12,706 native IMU observer receipts
and 12,714 estimator receipts; these boundary counts are diagnostic observations,
not an integration gate. The independent Python ROS observer has fewer receipts
and is not an authoritative lossless recorder. The estimator's largest receipt
gap is 13.156 ms and intake high water is 55. No availability failure occurs.

`delivery-loaded-2` **fails before Nav2 server startup or the predefined window**.
The estimator and independent ROS observer both stop seeing time advance at
**1.862 s**. Meanwhile:

- Native clock reaches **2.008 s** before the failure.
- Native IMU and independent ROS IMU reach **2.007 s** before the failure.
- The estimator continues receiving those same advancing IMUs with its local
  clock still at 1.862 s; the queue reaches 144, below its 256 limit.
- The 1.863 s IMU waits **150.016 ms**, then correctly latches
  `future IMU expired` in phase 3. Main-loop processing continues.

This excludes stopped physics, absent native clock, a general ROS IMU outage,
and long filter work as explanations for **this reproduced clock failure**.
It localizes the missing clock updates to the native-clock-to-ROS-clock path,
upstream of both observers. It does not yet distinguish bridge callback,
publication or clock-topic middleware delivery. It also does not establish the
unique cause of the earlier estimator-side missing IMUs or every overflow.

See `delivery-loaded-2-failure-aligned.json` for original neighboring receipts;
`delivery-loaded-1-audit.json` and `delivery-loaded-2-audit.json` preserve complete
collection summaries. The initial diagnostic import error occurred before any
launch and is retained in `delivery-loaded-1.log`; the actual first run is in
`delivery-loaded-1-run.log`. The corrected passive subscription uses the installed
Jazzy TimeSource's depth 1 best-effort QoS; runtime subscriptions are unchanged.

## Remaining work and restart procedure

The startup-admission and sparse-normal repairs now support complete stationary
qualification in this scene. **The velocity fix has not passed the moving/stopped
gate**, and persistent executor association has not established reliable input
delivery under every attempt. Do not run turns, a full route, or adopt defaults.

The next bounded diagnostic should instrument original acquisition stamp and
steady receipt/publication times inside the existing one-way clock bridge,
alongside the native and ROS observers. Establish whether native callbacks stop,
ROS publication blocks, or ROS clock delivery stops despite continued publication.
Use the installed ros_gz_bridge version and its actual configuration; the
[upstream bridge documentation](https://github.com/gazebosim/ros_gz/blob/ros2/ros_gz_bridge/README.md)
is background, not proof that a different QoS fixes this case. Do not replace
the feedback source, restamp inputs, pace/crop recordings, enlarge queues,
lengthen runtime freshness limits or suppress duplicate command rejection.

The diagnostic is restartable inside the existing Jazzy container:

```bash
source /opt/ros/jazzy/setup.bash
source /workspaces/Payload26_27/Rover/install/local_setup.bash
cd /workspaces/Payload26_27/Rover
repair=artifacts/navigation/d-wheel-repair-20261224T023218551282Z
python3 tests/navigation/diagnose_wheel_delivery.py \
  --output "$repair/delivery-next-UNIQUE" \
  --estimator-prefix "$repair/candidate-install/point_lio" \
  --estimator-source "$repair/candidate-src/point_lio" \
  --observer artifacts/navigation/d-velocity-cause-20261223T062555272560Z/observer-build/libmotor_response_observer.so
```

Choose a new output directory for every attempt. This command remains disarmed;
do not treat a successful diagnostic collection as a replacement motion gate.
After any actual estimator/procedure change, repeat exact-binary whole-window
static prerequisites before the original first lane, and require its PASS before
either isolated turn. A full route or default adoption needs separate review.

## Preservation and scope

All 21,234 retained artifacts in the pre-repair cleanup inventory match their
original SHA-256 hashes. All 289 initial outer files and 77 initial vendor files
remain present. Changed source files are enumerated in
`final-source-preservation.json`; original source snapshots and failed recordings
remain intact. Original vendor-generated diagnostic logs are unchanged. Synthetic
patch-test clones were removed after their result logs were retained. No further
test recording cleanup occurred during this repair.

No source changes were committed. The ignored vendor checkout contains the
reviewed eight-patch stack and matches the isolated candidate source. Future
builds must use the helper; do not reset or overwrite this dirty checkout.
Main installed baseline remains unchanged. The targeted isolated build and
selected 46 C++/22 Python checks are not a full repository regression, hardware
acceptance, a general slip/rest-detector validation, or navigation acceptance.

The development container `thirsty_easley` was restored to its stopped state
after all trial processes terminated. Approximately 19 GiB remain available.
