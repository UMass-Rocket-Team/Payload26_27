# Navigation D: distributed-contact pivot experiment

December 23, 2026. **Isolated left/right pivot gate PASS. Component D remains
PARTIAL / not accepted.** The opt-in twelve-roller profile reduces measured
body displacement from roughly 10.8 cm to 2.15 cm in these trials, without
changing the 5 cm endpoint guard. Defaults remain the original drivetrain.
No full route was run at this checkpoint.

Subsequent authorized [full-route attempt](navigation_component_d_distributed_route_report.md):
FAIL on the first FollowPath, before any pivot, with the upstream stopped-speed
blocker reproduced. The isolated pivot results below remain unchanged; they do
not establish full-route success.

The user's “continue” authorized the six-contact-rollers-per-side proposal in
the [failed symmetric-drive report](navigation_component_d_symmetric_drive_report.md).
This is the bounded implementation and validation of that proposal. The
[fix handoff](navigation_component_d_fix_handoff.md) retains the broader D scope
and unresolved issues.

## Implementation

`experimental_distributed_drive:=true` transforms the expanded original URDF
into six contact proxies per side. Centers are derived from the existing
150 mm span: x = −75/−45/−15/+15/+45/+75 mm. End-joint names, roller radius,
lateral/vertical locations, tread visuals, chassis-centered `base_link` and
sensor mounts are retained. Intermediate cylinders overlap; all twelve links
explicitly disable self-collision. This remains a roller approximation, not
a simulated belt or a hardware traction model.

`launch/drivetrain_geometry.py` derives the profile and declares its contact
joint count/side metadata. `robot_model.py` derives matching controller lists
from those declarations, retaining the authoritative YAML's limits and
timeouts. Simulation and localization launchers forward the default-false
argument. The two existing side commands drive all six joints on their side;
the existing selector, gateway, controller and canonical odometry remain in
the command/feedback path. No new command publisher or TF owner is introduced.

The existing 0.100 kg roller mass is distributed equally across twelve links
(0.008333… kg each). The model-derived longitudinal second-moment difference
adds 0.000300 kg m² to each of chassis Iyy/Izz. Each link's inertia is valid,
and total mass, COM and the complete **locked-joint aggregate inertia tensor**
are preserved within numerical tolerance. With the configured sensors, total
mass is 0.741 kg and COM in `base_link` is approximately
(0.004048583, 0, −0.002631579) m. This is not a claim of identical articulated
dynamics or measured hardware inertias.

The nominal support helper recognizes declared candidate contacts and checks
all twelve collisions. Tests retain the original outer footprint, 52.5 mm
support height, 55 mm spawn height and localization sensor transforms. The
ordinary Xacro and source controller YAML are unchanged. Direct Xacro
expansion still yields the original profile; the optional transform runs in
simulation launch after expansion. Both experimental profiles are mutually
exclusive. The existing front-only motor-response plugin is rejected with
distributed drive, including its zero-tau instrumentation mode.

The test-only pivot runner forwards this profile, verifies all twelve claimed
interfaces, and snapshots source/configuration and observer binary before
each trial. The passive observer now discovers the model's body and all wheel
links. Contact/pose traces and native truth are recorded separately; analysis
runs after cleanup. No truth-derived measurement enters runtime navigation or
localization. No dependencies were installed.

## Physical results

Serial headless trials use the existing D authority fixture, actual Nav2 Spin,
canonical localization, gateway and drivetrain. The fixture sends one relative
90° Spin and no FollowPath. It retains C's terminal acknowledgment, stationary
dwell, freshness, endpoint and heading checks. The original rclpy lifecycle
clients acknowledged all transitions; no CLI workaround was used.

| Trial | Actual body displacement | Estimated endpoint error | Estimated heading error | Result |
| --- | --- | --- | --- | --- |
| Retained four-roller left, passive observer | 0.108044 m | 0.107138 m | 2.696° | FAIL: endpoint |
| Retained four-roller right, passive observer | 0.108113 m | 0.106702 m | 2.725° | FAIL: endpoint |
| `distributed-left-1` | **0.021508 m** | **0.018394 m** | **1.653°** | **PASS** |
| `distributed-right-1` | **0.021529 m** | **0.020429 m** | **1.788°** | **PASS** |

Unchanged estimated criteria: **0.05 m / 5°**, plus verified stopped feedback.
Both new actions reported SUCCEEDED/error 0, reached COMPLETE with stopped
confirmation, and explicitly revoked authority. Offline actual heading errors
were 1.635° left and 1.751° right. Actual maximum displacement over each full
reference-to-completion window equaled its reported endpoint displacement.
There were no failed physical attempts in this checkpoint; earlier failed
trials remain retained at their original evidence root.

All twelve velocity interfaces were claimed. Same-side measured wheel velocity
spread was at most 1.45e-9 rad/s across 585 left-trial and 587 right-trial joint
samples in those windows. Ownership checks found one `/rover/cmd_vel`
publisher (`command_selector`), one downstream publisher (`command_gateway`)
and canonical `/odom` owned by `rover_body_odometry`.

Every roller had floor contact at every recorded physics step: **5,847 steps
per link left**, **5,863 per link right**. Body-relative roller positions match
the expanded model within 1.11e-14 m. Raw contact forces are sampled once per
simulation second; pose/contact presence is recorded at physics rate. The
offline analyzer groups forces by positive/negative body-X half, including
interior rollers. Its “front/rear” sums therefore are not just endpoint axle
sums. Unequal support loading remains; successful endpoint checks do not
establish an exact body-center pivot or physically calibrated traction.

The roughly 80% displacement reduction supports the distributed-contact
representation for this isolated failure. It does not establish a universal
fix or repeatability distribution: there is one trial per direction, on the
seeded flat-floor fixture. Acceleration smoothing was not used. The accepted
optional motor-response experiment addresses a separate actuator-response
question and remains off here.

## Verification

- **278 direct pytest cases pass:** the existing 264-case scoped regression
  plus 14 distributed-profile cases. The earlier 70 geometry/configuration
  checks are a subset, not another 70 distinct tests.
- Original, four-driven-roller and twelve-roller URDFs convert to valid SDF.
  All twelve SDF wheel links explicitly disable self-collision. The original
  model matches the retained original expanded model after normalizing only
  its generated controller-file path. Aggregate inertia/COM/mass checks pass.
- Four packages build: `rover_navigation`, `rover_control`, `rover_perception`
  and `rover_sim_response`. The passive observer builds with existing Gazebo
  libraries.
- Original motor-response checks pass: **9 underlying tests** and both CTest
  registrations pass. Gateway `test_motion` passes. These are scoped checks;
  the original unrelated whole-suite C&C logging failure is not cleared.
- Actual incompatible launches (distributed + symmetric, distributed +
  response tau 0.05) exit with the intended errors before actors start.
  Unit checks also cover response tau 0 and invalid values.
- Source compilation and diff whitespace checks pass. Trial cleanup exits
  cleanly; final process/container audit is retained.

No feedback thresholds, strict timestamp policy, friction coefficients,
velocity/acceleration limits, sensors, localization, route requirements or
perception clearing behavior were retuned. Actual perception was not running
in this fixture: it uses a synthetic known-free costmap. Ground/footprint
helpers support the candidate description, but the standard perception model
expansion remains baseline; this is not full candidate perception integration.
Forward/reverse travel, braking/failure matrix, endurance, compute load and
real terrain/hardware are unqualified. Stopped-feedback bias, the strict
future-stamp race and lifecycle intermittency remain separate unresolved D
issues even though they did not prevent these two pivots.

## Evidence and restart

Ignored local root (not available in a clean clone):
`Rover/artifacts/navigation/d-distributed-drive-20261223T050321138710Z/`.
The initial snapshot records branch `navigation`, HEAD `dc5df0b`, all existing
dirty work, and hashes/copies of 18 affected/preexisting files. No commit,
reset, cleanup or deletion of existing artifacts was performed.

Key evidence: `initial-*`, `before/`, `geometry-1.*`, `static-audit/`,
`observer-build.log`, `build.log`, `regression.*`, `response-tests.log`,
`response-results.log`, `motion-tests.log`, `incompatible-launches.json`,
`measured-results.json`, `left-contact-analysis.json`,
`right-contact-analysis.json`, both trial folders and matching logs.
Each trial includes actual URDF/controller YAML, interface/ownership/lifecycle
records, complete canonical/native feedback, contact CSV/raw protobuf text,
source hashes/copies and the observer binary actually loaded. Final hashes,
source copies, preservation checks and process audit are retained at the root.
The existing container was initially stopped and is restored to stopped.

Reproduce serially inside the sourced Jazzy container from `Rover/`, with
fresh output paths and no other command sources:

```bash
python3 tests/navigation/validate_distributed_geometry.py --output NEW-STATIC
cmake -S tests/navigation/pivot_observer -B NEW-OBSERVER
cmake --build NEW-OBSERVER -j2
python3 tests/navigation/run_authority_pivot.py --distributed-drive \
  --observer NEW-OBSERVER/libpivot_observer.so --output NEW-LEFT
python3 tests/navigation/run_authority_pivot.py --distributed-drive --direction -1 \
  --observer NEW-OBSERVER/libpivot_observer.so --output NEW-RIGHT
python3 tests/navigation/analyze_authority_contacts.py NEW-LEFT --output NEW-LEFT.json
python3 tests/navigation/analyze_authority_contacts.py NEW-RIGHT --output NEW-RIGHT.json
```

Domain 219, unique Gazebo partitions and seed 42 remain the physical fixture
settings. Per-trial source snapshots identify the exact runtime inputs; final
documentation/comment-only edits are separately retained.

**Stop for review at the isolated pivot gate.** The next decision is whether
to run the unchanged full D controlled-route gate with this opt-in profile,
retaining every failure and addressing any independently reproduced blocker
within its approved scope. Passing these pivots does not accept D or enable
the profile by default.
