# Component F — controlled validation checkpoint

**Infrastructure and initial studies implemented; acceptance remains open. Stop
for lead review before changing sensing/support policy or clearing.**

- Adds a controlled box/sphere/pebble/occlusion world, additive bringup, RViz
  preset and optional model-plane marker. Original default world is unchanged.
- Adds repeatable placement studies, offline geometry/support scoring, matched
  resource measurements and archive recording/replay tools. Native truth stays
  offline; production thresholds remain **5/15 mm, two points within 4 cm**.
- Archive inspection replay verified **165/165 original raw clouds**, plus
  TF/odom/maps/plane; no algorithm rerun or control commands.
- Four-package build/regression: **164 reported tests, zero errors/failures/skips**
  (includes wrappers). SDF validation and RViz/OpenGL/plugin startup passed.

Two angular placements per geometry gave the same results below. Repeated scans
are stability observations, not independent trials. Distances are **target-center
radius from spawn**, unlike the earlier approach's front clearance.

| Target | Tested distance | Confirmed placements | Main cause of misses |
|---|---|---|---|
| 300 mm cube | 0.5 / 1 m | 2/2 at each | — |
| 300 mm cube | 2 / 3 / 5 / 7 m | 0/2 at each | Raw/A candidate hits lack 4 cm support |
| 150 mm cube | 1 m | 2/2 | — |
| 150 mm cube | 2 / 3 / 5 m | 0/2 at each | Candidate/support rejection |
| 80 mm cube | 0.5 m | 2/2 | — |
| 80 mm cube | 1 / 2 m | 0/2 at each | No raw target hits |
| 40 mm high, 80 mm wide | 0.5 m | 2/2 | — |
| 40 mm high, 150 mm wide / 20 mm high block | 1 / 0.5 m | 0/2 each | No raw target hits |

The 10 mm-high control also had no raw hits; it lies below the obstacle threshold.
**The 2–5+ m objective is not demonstrated.** Offline larger radii recovered some
far candidates, but were not adopted. Near-field omissions also remain material.

A matched **15 s simulation-time pilot**, with debug streams enabled, measured:

| Measurement | Localization only | With perception |
|---|---:|---:|
| Mean process CPU, logical cores | 1.22 | 1.62 |
| Median summed RSS, GiB (shared pages may repeat) | 1.02 | 1.24 |
| Real-time factor | 0.998 | 0.993 |
| Truth-relative XY error p95, after fixed initial alignment | 64.7 mm | 67.1 mm |

Integrated callback median/p95/max: **20.9/31.5/51.2 ms**; raw-to-result observer
latency **22.5/32.8/51.5 ms**. Map updates ~8.7 Hz; publication ~4.6 Hz. There were
**four acquisition-TF rejections, three unpaired raw/result observer stamps and
freshness fault intervals**. This short debug-enabled pilot establishes neither
continuous operation nor causality, Pi feasibility or memory stability.

E's moving audit was reproduced: **34/47** immediate checks matched. A separate
later-map diagnostic found **298/298** in-window points represented within
350 ms, consistent with update/publication ordering. **The original gate remains
failed**; this does not prove per-cloud deposition or authorize relaxing it.

**Remaining gates:** clearing/pass-over safety (clearing stays disabled), physical
removal/reobservation, full integrated tilt/mount/reset scenarios, prolonged runs,
hardware and stopping safety. Existing controlled fault/retention/pass-over tests
passed, but do not replace those live scenarios. No automatic stopping was added.

Run: `ros2 launch launch/perception/validation_sim.launch.py rviz:=true
publish_categories:=true publish_ground_reference:=true` from the sourced
container's `Rover/` directory (one line). See the [experiment commands](../../Rover/tests/perception/README.md)
and [complete shared record](terrain_perception_handoff.md) for evidence and limits.


[December 21 lawnmower follow-up](perception_lawnmower_report.md): the full final
script confirmed 8/10 targets, but native-route checks failed and canonical pose
disagreement reached 18.3 m XY. This is an unresolved integration failure; the
original F range/clearing and safety gates remain open.

[Later diagnosis](perception_detection_diagnosis.md) identifies sparse sampling
and insufficient same-scan support. A test-only 360x41/debug-off candidate at
100 Hz IMU confirmed 10/10 objects at least once and passed 9/9 native route
checkpoints, with healthy active-window reports. Small-object misses, pose error
and GPU edge errors remain. Source sensor/classifier/localization defaults are
unchanged; only the perception build defaults to optimization. Fresh test-bearing
packages report 174 tests without failures/errors/skips. This is an improvement
candidate, not full F or hardware/safety acceptance.
