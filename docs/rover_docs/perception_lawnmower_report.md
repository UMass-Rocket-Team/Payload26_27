# Lawn-mower movement follow-up — December 21, 2026

Later follow-up: [detection diagnosis and tested improvements](perception_detection_diagnosis.md).
The original failed recordings and results below remain unchanged. A later
test-only 360x41 scan candidate improved coverage; it does not retroactively
pass these runs or establish navigation readiness.

**Result: many obstacles were detected while moving; the requested physical
route was not reliably executed. This is a failed route/integration checkpoint,
not autonomous-navigation or stopping acceptance.**

The final recording ran all three scripted passes and both lane changes for
**112.135 simulation seconds**, with **9.345 m native travel**. Native-path
checks passed only **4/9 settled checkpoints** (limits: 0.25 m XY, 0.25 rad yaw).
The largest checkpoint errors were **0.801 m / 27.1°**. The run had **199 native
pose samples with conservative padded-footprint overlap** (80 mm sphere and
lane-2 box); contact forces were not recorded, so these are not proven physics
collision counts. No collision-free or obstacle-avoidance claim.

**Critical pose flag:** canonical `/odom` disagreed with independent Gazebo truth
by up to **18.308 m XY / 30.55° yaw**, after one fixed initial alignment. The body
remained essentially level. Direct final native/odom position comparison also
shows ~17.4 m disagreement. Exact localization/TF cause is unresolved. This is
not a point-to-map scoring failure: estimated-frame marking can match while the
estimated frame itself is wrong. No localization tuning was performed.

## Detection results in the final recording

**8/10 targets confirmed at least once**: six first confirmed during movement,
two already confirmed during the initial stationary interval. Confirmation was
intermittent for several visible nearby targets.

| Target number on plot | Ever confirmed | First confirmation clearance, m | Visible ≤1 m scans confirmed/observed |
|---|---|---:|---:|
| 1. 150 mm box, lane 1 | Yes | 0.642 | 205/215 |
| 2. 80 mm cube, between lanes | Yes | 0.681 | 238/599 |
| 3. 40 mm-high block, lane 1 | Yes | 0.688 | 171/396 |
| 4. 300 mm box, between lanes | Yes | 1.025 | 640/678 |
| 5. 150 mm box, lane 2 | Yes | 1.022 | 455/486 |
| 6. 80 mm sphere, lane 3 | Yes | 0.642 | 290/524 |
| 7. 20 mm pebble, lane 3 | **No** | — | 0/205 |
| 8. 150 mm box, lane 3 | Yes | 1.056 | 219/223 |
| 9. 300 mm occluding box | Yes | 0.487 | 165/188 |
| 10. 150 mm formerly hidden box | **No** | — | 0/61 |

Clearance is from the model-derived swept footprint **with 1 cm padding** to the
target's XY footprint, not front clearance or sensor range. Counts are repeated
scan observations in one placement/run, not independent trials or a general
probability of detection. The single acquisition-TF rejection remains in the
visible-scan denominators as an explicit processing rejection.

The pebble had 171 visible-near-field scans without raw hits and 34 rejected by
height/support qualification. The formerly hidden box had 36 without raw hits
and 25 rejected by height/support. Its fully occluded periods are **excluded**
from visible-miss denominators; it still did not confirm after becoming visible.
It lay beside the route, so these counts do not establish a collision threat or
required avoidance maneuver. The geometrical oracle uses sampled surfaces and
known occluders/FOV, independently of beam hits; it is not simulator object-ID
labeling and omits rover self-occlusion. Raw absence can reflect sampling,
rendering or occlusion; this audit does not isolate each physical cause. No
confirmed-point/visibility-oracle contradictions were observed.

All **65,424/65,424 checked confirmed target-point observations** had an occupied
match in a subsequent estimated-frame map within 500 ms. Old occupancy can match;
this is not proof of per-cloud deposition, accurate world placement or a pass
of the earlier failed immediate-map gate. Clearing remains disabled.

## What was run and preserved

Ten known boxes/spheres/pebble targets beside a nominal **three × 2.4 m route,
0.8 m lane spacing**. Four 90° turns form two lane changes. Same default sensor,
5/15 mm thresholds, two-point/4 cm support, stock map, localization and gateway.
Native pose is **offline scoring only**; no controller reads truth/perception.

| Recording | Motion fixture | Outcome |
|---|---|---|
| `run-1` | Simulation-time speed/turn requests | Full 104.076 s script; under-rotation/path drift, up to 1.799 m checkpoint error; 766 conservative overlap samples. Failed route. |
| `run-2` | Test-only odom point feedback | Stopped after endpoint chasing was found in the fixture. Full partial recording retained; clean shutdown, no complete-route score. |
| `run-3` | Test-only odom line/position feedback | Full script; physical route failed, up to 3.193 m endpoint error; XY pose disagreement up to 3.488 m. 179 conservative overlap samples. |
| `run-4` | Timed straight legs, odom heading hold/turn completion | Full script and main detection recording above; failed native route and severe pose disagreement. |

Feedback fixtures are launch prefixes under `tests/perception/`, not installed
production controllers or planners. They send requests through the unchanged
source/gateway and do not avoid obstacles. Preserving these failures is part of
the result; no later interval was cropped into a whole-run pass.

The full scripted interval observed **1,234 raw/result stamps: 1,233 valid, one acquisition-TF
rejection, zero unpaired raw/result observer stamps**. Pipeline diagnostics
include HEALTHY, DEGRADED and UNAVAILABLE reports. HEALTHY establishes freshness
and validity, not pose/detection accuracy. Debug streams and bag recording were
enabled; RTF was **0.889**. This is not a paired performance or Pi measurement.

## Verification and reproduction

- New fixture/oracle checks: **8 passed**, including existing F oracle checks.
- Fresh perception build/regression: **91 reported tests, zero failures/errors/
  skips** (includes wrappers). Consolidated workspace results are 170 with prior
  other-package XML; a fresh full-workspace regression was not repeated here.
- Final launch, child processes and bag recorder exited cleanly. Original
  container stopped state restored. No production configuration/C++ changes,
  Docker rebuild, dependency installation, commit or push.

Use the [test README](../../Rover/tests/perception/README.md#full-lawnmower-movement-follow-up).
Inside the sourced container's `Rover/`, choose a new output folder:

```bash
python3 tests/perception/run_validation.py --stage lawnmower --scenario lawnmower \
  --lawnmower-heading-script --bag --output artifacts/perception/lawnmower/new-run
python3 tests/perception/score_lawnmower.py artifacts/perception/lawnmower/new-run
```

Ignored evidence: `Rover/artifacts/perception/lawnmower/run-{1,2,3,4}/` and root
`lawnmower-*.log` logs. Main files: `lawnmower-summary.json`, full per-target/raw
stamp `lawnmower-events.json`, `route-execution.json`, native poses, canonical
odom/TF, raw/category/map CDRs, diagnostics, resource samples and SQLite bags.
The final bag is **373.9 MiB / 158,060 messages**. This follow-up did not repeat
archive playback; earlier F inspection replay remains a separate checkpoint.
Manifests preserve source/config/evidence hashes and test XML. Ignored artifacts
are available locally, not guaranteed in a fresh clone.

[Recorded path and full detection timeline](../../Rover/artifacts/perception/lawnmower/run-4/lawnmower-results.png)

Next review: investigate canonical-pose divergence before trusting map placement
or odometry-driven navigation; then address visible near-field sampling/support
misses. Keep the 2–5+ m objective and clearing/pass-over gates explicitly open.
