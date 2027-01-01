# Localization validation probes

Run these opt-in checks serially inside the existing ROS development container,
from repository root, using the normal overlay:

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
python3 -m pytest -q Rover/tests/localization/test_truth_alignment.py \
  Rover/tests/localization/test_localization_scenarios.py
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/localization/my-fresh-run --domain 207 \
  --scenario maneuvers --scene rich --seed 42
```

The output directory must be new. The probe uses tracked fixtures, private
ROS/Gazebo domains, native full 3D truth, and the existing scripted C&C source
and gateway. Python NumPy/SciPy/YAML and ROS/Gazebo bindings come from the current
development image. No ignored historical fixtures are required.

| Motion (`--scenario`) | Requests |
| --- | --- |
| `smoke` (default) | Stationary, forward, positive turn, settling |
| `stationary` | Eight wall seconds at zero command |
| `maneuvers` | Stationary, forward, reverse, both turns, combined translation/turn, settling |
| `square` | Four forward sides and four nominal quarter-turn requests, separated by stops |
| `long_straight` | Initial stop, 900 wall seconds forward, final stop; also requires at least 900 simulated seconds of observation |

| Scene (`--scene`) | Geometry |
| --- | --- |
| `rich` (default) | 66 alternating corridor panels and two side walls, using G1's geometry |
| `sparse` | Four separated static landmarks |
| `featureless` | Flat ground with no landmarks |

All scenes use equal floor extents and preserve the source world, physics,
sensors and production parameters. The shim only changes this run's temporary
sensor-world copy, starts headless rendering and forwards `--seed` to Gazebo.
The actual server command, world, motion, expanded model and fixture fingerprints
are saved with each capture. Fixed seed/configuration does not imply bitwise
repeatability: the existing command durations use steady wall time while physics
uses simulation time.

The short G2 checkpoint uses stationary, maneuvers and square in the rich scene;
maneuvers in sparse and featureless scenes; and one identical-seed rich maneuvers
repeat. This is a selected short matrix, not every motion/scene combination or
the 15-minute resource/map-eviction run.

Motion checks verify the complete observed command sequence and actual movement
signs against native truth. Full 3D errors use one initial pose alignment at a
common timestamp, bounded interpolation, and explicit unsupported coverage.
Square commands do not prove a physically square/closed trajectory: actual path,
turn angles and endpoint separation are recorded without a closure tolerance.
Turn-only commands can translate due to the simulated skid-steer mechanics.
Featureless results are labeled degeneracy characterization, not unconditional
localization passes. No mission accuracy threshold is selected by these tests.

ROS truth delivery is checked independently from native offline truth. Missing
ROS records, startup gaps and raw failed captures remain visible. A successful
functional scenario does not prove complete estimator callback receipts.

To recheck a retained capture without simulation, add `--analyze-only`; its saved
scenario is used and original runtime results remain intact. The separate
`analysis-recheck.json` records raw-input/result/scorer hashes. The inherited
20 ms interpolation bound is configurable with `--max-interpolation-gap-ms`;
`--timeout` sets a monotonic wall deadline and `--truth-hz` configures test truth.

See the [localization review](../../../docs/rover_docs/localization_component_g_report.md)
for results and remaining limits.
`verify_wheel_odometry.py` remains the separate historical F reference.

## G3 long baseline and scoring

After the short checkpoint is reviewed, the existing-baseline long run is:

```bash
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/localization/my-fresh-long-run --domain 207 \
  --scenario long_straight --scene rich --seed 42 \
  --profile-resources --min-sim-duration 900 --timeout 1500
python3 Rover/tests/localization/score_localization.py \
  Rover/artifacts/localization/my-fresh-long-run \
  --output Rover/artifacts/localization/my-fresh-long-score.json
```

The existing C&C script must finish AND the observer must receive at least 900
simulated seconds after C&C starts. If the simulation is slow, any extra tail
is stationary; the probe reports the actual simulated duration and travel.
`--timeout` remains a monotonic whole-run wall deadline. No sensor/filter/map
default changes or experimental overlays are used.

Profiling reads Linux process counters once per wall second, separately for
Point-LIO, Gazebo and this recorder. CPU normalization is **one logical core =
100%**, so multithreaded processes may exceed 100%. Current/peak RSS and memory
trend are recorded. Clock callbacks still update the observer's latest time,
but at most 100 Hz acquisition-time clock records (and every reset) are retained
to bound recorder memory; observed/retained counts make that policy explicit.
Sensor metadata records headers/receipt times, not point payloads or proven
estimator callback receipts. Recorder overhead is reported separately.

Offline scoring includes existing 3D absolute error, fixed-one-second relative
pose error with unsupported pairs counted, final error/travel, stationary drift,
physical closure coverage, observer age/freshness, gaps and observed real-time
factor. Freshness uses wall receipt ordering, not hindsight from all eventual
estimate stamps. The 0.5 s freshness criterion is inherited from existing health
checks; latest-received-clock age does not isolate network/processing latency.
The clock-observation freshness fraction omits periods without clock callbacks;
it is not continuous wall-time uptime. Wall receipt gaps are reported separately.

Map-point count, confirmed eviction, estimator backlog and complete input loss
are unavailable from the unchanged public runtime interface. RSS and subscriber
counts do not establish them. VM measurements do not establish Pi feasibility
or mission accuracy/resource acceptance.

## G4 selective recording and fresh replay

Run one short capture in a new directory, then replay serially in another
private ROS domain, with the normal Jazzy/Rover overlay sourced:

```bash
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/localization/my-recording --domain 211 \
  --scenario smoke --scene rich --seed 42 --record-bag
python3 Rover/tests/localization/verify_localization_replay.py \
  Rover/artifacts/localization/my-recording \
  --output Rover/artifacts/localization/my-replay --domain 212 \
  --speed 0.25 --timeout 180
python3 -m pytest -q Rover/tests/localization/test_localization_bag.py
```

The opt-in recorder opens before simulation and stores original raw CDR bytes
in rosbag2 SQLite. It selects sensor inputs, clock, static/dynamic TF, canonical
and native outputs, wheel feedback, truth, both command topics and robot
description. Bag timestamps are **system receipt times**; message acquisition
headers remain untouched. Source/configuration snapshots, actual effective
estimator/converter parameters, platform/dependency versions, source endpoint
QoS, recorder QoS and bag hashes accompany the bag. Recorder QoS uses
SensorDataQoS except transient-local static TF/description. Bag topic metadata
leaves offered QoS empty; replay uses the explicitly saved/documented profiles.
The truth probe also retains native Gazebo truth offline, the actual expanded
model/world, motion script, scene and seed. This is additional recording load;
a bag is not proof of complete acquisition or complete live estimator receipt.

Use the selective replay helper above; playing every recorded topic into an
active estimator domain would introduce competing output/TF publishers. The
helper starts the **current installed** Point-LIO and body converter directly,
with saved effective parameters and parameter read-back. It has no Gazebo,
drivers or command source. Only original sensor messages are published, once,
in acquisition-time order (IMU first on ties); original per-stream regressions
and duplicate stamps are rejected before sorting. One generated `/clock`
advances to original sensor acquisition values and holds at the end. The full
recorded clock stream remains in the bag; its original wall delivery schedule
is not reproduced. Fixed sensor mount chains come from the saved URDF and must
match recorded static transforms. The fresh converter owns odom->camera_init
and canonical body TF. Recorded dynamic TF, outputs, truth and commands remain
offline. No measurements are resent, restamped or synthesized to fill gaps.

GDB must be installed and child tracing permitted. It runs the unchanged
estimator binary and reads existing `scan_count`, `publish_count` and final
input stamps once after drain, then forwards SIGINT. There are no breakpoints,
source patches or debugger state writes. Counter semantics require the pinned
source and disabled debug cloud publishing (which otherwise decrements the
IMU counter); do not reuse this assertion after an unaudited dependency change.
Exact aggregate counts/final stamps, absence of timestamp rejection, a sole
input publisher and an independent all-field sensor sequence comparison establish
callback delivery for this recording. They do not prove each IMU was integrated
or establish live throughput. Finite normalized outputs, frames, final-cloud
drain and exact canonical TF are checked separately. Native floating timestamp
conversion is allowed 1 ns when matching cloud output stamps.

Replay/live/truth comparisons use the existing common-time initial SE(3)
alignment and 20 ms interpolation bound. Coverage, startup differences and
missing cloud outputs are reported. Differences are measured rather than
bitwise compared; no mission/replay accuracy tolerance is silently selected.
See the G4 validation checkpoint before beginning G5 faults.

## G5 bounded fault characterization

After G4 review, run the live cases **serially**, with new output names/private
domains and the normal overlay sourced. Each uses zero requested motion:

```bash
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/localization/my-drop-imu --domain 215 \
  --scenario stationary --scene rich --seed 42 --fault drop_imu
```

Other `--fault` choices are `delay_lidar`, `bad_imu_frame` and `bad_lidar_frame`.
The existing observer forwards sensors onto test-only `/g5/imu` and `/g5/lidar`,
and passes those topics to the existing estimator/startup launch arguments.
Original `/imu/data`, `/lidar/points`, wheel feedback, clock and controller/gateway
configuration remain independent. One fault starts a wall second after normal
startup and lasts three wall seconds: drop all forwarded IMUs, delay forwarded
clouds by at least 0.75 acquisition-clock seconds, or change only the copied
message's frame ID. Delayed originals are released in order; end-of-window flush
is an intentional backlog burst, separately journaled. No raw source message is
mutated. These injections are opt-in test behavior, not production interfaces.

`fault-receipts.jsonl` and `fault-measurements.json` retain raw/injected/output
headers, receipt wall/clock/phase, validity, process states, exact fault actions,
and 10 Hz passive readiness observations using the existing eight-sample / 0.5 s
health criteria. A short on-demand health subprocess must return unavailable
during each fault. This test observer does not introduce a runtime supervisor.
Process liveness, valid input, fresh output and mission readiness are distinct.
Check actual counts/ages; an output that remains fresh can still depend on a
malformed sensor stream. Post-fault output resumption is observed behavior,
not approval of automatic recovery or autonomous driving after sensor loss.

For one bounded accelerated-input stress, reuse a G4 bag:

```bash
python3 Rover/tests/localization/verify_localization_replay.py \
  Rover/artifacts/localization/my-recording \
  --output Rover/artifacts/localization/my-overload --domain 219 \
  --speed 10 --timeout 90 --characterize-overload
```

Only this explicit G5 mode allows speed >1 (maximum 10 requested), removes the
normal 3 ms clock-delivery allowance and reports input callback shortfalls and
missing/final outputs instead of requiring complete delivery. Original sensor
stamps/payloads/order and SensorDataQoS are retained; no resend or synthesized
measurement fills loss. Actual playback speed is reported: requested speed is
not achieved speed. Existing counter reads still require the normal pinned
binary/source. Observer receipt and estimator callback counts are independent.
Output age uses the latest **published replay clock** as reference; it is not
isolated processing latency. CPU is percent of one logical core, including the
two-wall-second final drain; RSS is process memory, not map size. This short
stress does not establish a capacity limit or identify a scheduling/DDS cause.
Default G4 replay still requires exact callback delivery and final-cloud drain.

E/F already retain missing-input, bridge/estimator/converter exit, pause/resume,
and clock-rewind/full-restart evidence. Reuse those records. The existing body
executable tests cover malformed enriched output, freshness and reset latching;
set `BODY_ODOMETRY_EXECUTABLE` to the normal installed body executable when
running that pytest file directly (otherwise it skips). See the G5 checkpoint
before beginning G6 final reporting/acceptance.

## G6 offline report and final review

With retained G2–G5 recordings/metrics and completed G6 check files present:

```bash
MPLBACKEND=Agg python3 Rover/tests/localization/report_localization.py \
  --output Rover/artifacts/localization/g6/report-NEW
```

Run from the normal sourced ROS container, with a fresh output directory. The
generator rejects changed/missing evidence fingerprints, consolidates existing
reviewed metrics (no new simulation/trajectory fit), and writes full JSON,
16 scenario/stream CSV rows, replay CSV, short XY and long XY/XZ trajectory
figures and provenance hashes. Full 3D errors and unsupported coverage remain in
the metrics even where a figure shows a projection. Connected samples do not
establish continuous delivery. Raw data/bags/figures stay Git-ignored; a
source-only clone does not contain the measured dataset. Initial output is
retained separately from final figures after label/layout review.

The [final review report](../../../docs/rover_docs/localization_component_g_report.md)
records the exact scoped build/test commands, results, artifact paths and open
criteria. G6's build passes, but its initial workspace regression has one gateway
logging assertion failure plus its CTest wrapper; a passing isolated rerun does
not clear that failure. Separate pytest has 94 passes / 11 opt-in lifecycle
skips. Do not sum wrapper counts as unique checks or infer mission acceptance.
Stop for final review; algorithms, thresholds and fault policy stay unchanged.
