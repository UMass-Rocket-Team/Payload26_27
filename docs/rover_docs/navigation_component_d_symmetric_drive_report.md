# Navigation D: symmetric-drive experiment

December 22, 2026. **Candidate implemented; isolated pivot gate FAIL. D remains
PARTIAL / not accepted.** Driving the rear rollers did not fix the body-center
pivot displacement. No route, reference-frame change, friction retune or
default adoption follows from this experiment.

December 23 continuation: the user approved the six-contact-rollers-per-side
proposal below. Its separate [distributed-drive report](navigation_component_d_distributed_drive_report.md)
records passing isolated left/right pivots. This report retains the failed
four-roller experiment and the proposal as written at that checkpoint.

The user's “fix the issue rn,” followed by “continue,” authorized the opt-in
candidate proposed in the [geometry review](navigation_component_d_geometry_review.md).
This report records its implementation, failures and next decision. The
[approved handoff](navigation_component_d_fix_handoff.md) still requires review
before choosing another model/reference architecture.

## What changed

`experimental_symmetric_drive:=true` adds velocity command interfaces to the
rear rollers. A launch-local controller configuration adds each rear joint to
its existing side list. The same controller computes the two side velocities;
there is no new wheel-command publisher, controller, smoother or TF owner.
The source YAML remains authoritative for all limits and timeouts.

| File under `Rover/` | Change |
| --- | --- |
| `models/test_diff_drive_xacro.urdf` | Optional rear velocity interfaces; original passive profile remains default |
| `launch/robot_model.py` | Validate the experiment combination; derive controller lists from the original configuration without mutating it |
| `launch/simulation/view_rover_launch.py` | Default-off argument and matching temporary controller configuration |
| `launch/localization_sim_launch.py` | Forward the same optional argument |
| `tests/navigation/authority_sim.launch.py` | Forward candidate/world settings in the isolated D fixture |
| `tests/sensors/test_symmetric_drive.py` | Configuration, frame/geometry preservation and incompatible-response tests |
| `tests/navigation/run_authority_pivot.py` | Actual isolated Spin, original terminal/endpoint/stopped guards, full twist/joint/wheel feedback recording |
| `tests/navigation/pivot_observer/` | Passive test-only world plugin recording actual link poses and contact data |
| `tests/navigation/analyze_authority_contacts.py` | Reproducible offline contact position and force analysis |

The isolated fixture sends no FollowPath. Its target is the captured body
position and a +/-90-degree heading; it uses a bound route only for the
existing epoch validation. It computes the actual Spin angle from current
canonical heading. `PivotTracker` reuses C's validity, deadlines, cancellation,
stationary dwell and pose checks, ending after this one Spin instead of
advancing to another translation. This fixture is not a replacement C route
implementation or a full D acceptance run.

The existing motor-response plugin handles only front joints. Combining it
with symmetric drive is rejected before simulation actors start, including
`tau=0` instrumentation. Original front-only response configurations remain
available. No motor-response extension or default was adopted.

No dependencies were installed. The passive observer uses the existing Gazebo
development libraries and is built locally under ignored artifacts. It is not
installed or loaded by default. Its only ECM additions request pose/contact
feedback; it writes no motion command. Truth, contacts and wheel feedback are
recorded separately and analyzed after runtime cleanup, never fed to navigation
or localization.

## Before/after results

All completed motion trials used the original rclpy lifecycle clients, with
acknowledged transitions; no CLI lifecycle workaround was needed. Exactly one
selector and one downstream gateway publisher were verified. Captured hardware
interfaces show both original velocity interfaces claimed for stock and all
four claimed for the candidate. Running controller parameters, the actual
URDF and temporary controller YAML are retained per trial.

| Trial | Actual body displacement | Estimated endpoint error | Estimated heading error | Outcome |
| --- | --- | --- | --- | --- |
| `stock-left-1` | 0.107398 m | 0.107336 m | 1.944° | FAULT: endpoint |
| `symmetric-left-1` | No motion trial | Not measured | Not measured | Initial stopped dwell unavailable; remained disarmed |
| `symmetric-left-2` | 0.107215 m | 0.107475 m | 1.762° | FAULT: endpoint |
| `symmetric-contact-1` | 0.108044 m | 0.107138 m | 2.696° | FAULT: endpoint; passive observer |
| `symmetric-right-contact-1` | 0.108113 m | 0.106702 m | 2.725° | FAULT: endpoint; passive observer |

The unchanged estimated position/heading criteria are **0.05 m / 5°**. All
four completed Spin actions reported SUCCEEDED/error 0 and terminal
acknowledgment; heading and subsequent stopped feedback passed, but the
position guard faulted. Later stopped confirmation did not clear FAULT.
Recorded physical displacement also exceeds the provisional 0.10 m endpoint
objective in these isolated trials. No whole-route result is inferred.

The uninstrumented candidate changes physical displacement by only about
**0.18 mm** relative to this stock trial. This small difference is not an
improvement claim or a repeatability estimate. Rear/front velocity feedback
matches during the candidate's turn; the rear actuation was genuinely active.
All failed trials and their full windows are retained.

The first candidate attempt exposed a fixture readiness mistake: receipt of
many odometry samples does not guarantee a currently valid stopped dwell.
The runner now waits while disarmed for the same advancing acquisition/receipt
dwell and freshness checks, bounded by the existing 3 s settle setting, before
explicit reference capture. It does not retry a started reference, relax a
guard or change feedback. The original pre-motion failure remains recorded.

## Contact investigation

The passive trace rules out missing rear contact and misplaced runtime wheel
frames in the measured trials. In the right-turn reference-to-fault window,
**all four rollers have contact on all 6,217 recorded physics steps**. Their
positions relative to the body match the model within **1.05e-14 m**. The
front axle moves at most **0.000643 m**, while the rear axle moves about
**0.216688 m**. The body remains level and its height agrees with the nominal
52.5 mm support offset. Reported contact presence does not itself validate a
hardware traction model.

At the three retained right-turn force snapshots at simulation times
22/23/24 s:

| Quantity, front/rear axle sums in body coordinates | Measured |
| --- | --- |
| Front normal force | 3.824062 N |
| Rear normal force | 3.437738 N |
| Front lateral force | +0.343466 N |
| Rear lateral force | −0.343460 N |
| Front absolute lateral/normal ratio | 0.089817 |
| Rear absolute lateral/normal ratio | 0.099909 |

The rear ratio is near the configured sideways coefficient 0.1; the front
ratio is below it. Together with the measured axle trajectories, this is
consistent with the rear contacts sliding sideways while the front axle
effectively anchors the turn. The trace confirms unequal support loads; it
does not independently isolate every solver/contact parameter. Forces are
sampled at one-second intervals; this is not a complete physics-rate force
history. Contact presence and link poses are recorded at physics rate.

This explains why equal wheel speeds alone were insufficient: rigid-body
longitudinal contact velocity is independent of a contact's fore/aft location.
Adding rear velocity control does not establish where sideways slip occurs.
The four endpoint rollers are a sparse approximation to continuous tracks.
Smoother acceleration would not change the support locations or couple the
sideways contacts; no claim that it fixes this failure is supported here.

The contact recorder uses Gazebo's feedback components, following the
[Gazebo Sim 8 physics implementation](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/physics/Physics.cc).
The local compiled observer and raw messages, rather than that moving upstream
branch, are the trial evidence. No vendor code was modified.

## Verification and limitations

- Original and candidate expanded models pass `gz sdf -p` / `gz sdf -k`.
  Parsed SDF links, joints and frames, including sensors, inertias, collision
  geometry and friction, are identical between profiles. Only control
  interfaces/configuration change.
- Three packages build: `rover_navigation`, `rover_control`,
  `rover_sim_response`.
- **264 direct pytest cases pass**: 150 A/B, 22 tracking, 36 authority and
  56 candidate/model/footprint/support cases. The earlier 56-case run is a
  subset, not another 56 distinct checks.
- Original motor-response registered checks pass: **11 reported tests**,
  including wrappers. Existing gateway `test_motion` also passes.
- The actual incompatible launch exits before actors start with the intended
  front-only response incompatibility error. Compilation/diff checks pass.

These checks do not clear the original whole-suite C&C logging failure. No
full navigation/controller process regression, forward/reverse candidate
qualification, braking/failure matrix, full route or endurance run was
executed after the isolated pivot failed. The stopped-feedback bias, strict
future-stamp race and lifecycle intermittency remain separate unresolved
issues. No thresholds, strict timestamp policy, localization, sensors,
perception clearing, body frame or route requirements were changed.

## Evidence and restart

Ignored local root:
`Rover/artifacts/navigation/d-symmetric-drive-20261223T013656346614Z/`.
The folder uses UTC; this work is dated December 22 in the user's timezone.
It is not present in a clean clone.

Important artifacts: `initial-*`, `before/`, `source-first-trials/`,
`build.log`, `geometry-tests.*`, `regression.*`, `profile-validation.json`,
`original-expanded/`, `symmetric-expanded/`, `response-tests.log`,
`response-results.log`, `motion-tests.log`, `incompatible-launch.log`, all five
trial directories and matching logs, and `right-contact-analysis-final.json`.
Earlier one-off analyses remain alongside the final reproducible analyzer.
The first observer build used an incorrect header name and failed; both that
log and the successful corrected build logs are retained.

The initial snapshot preserves 30 existing worktree/affected files. The user
committed the first implementation as `dc5df0b` during this work; no commit,
reset or cleanup was performed by the assistant. The subsequent readiness
wait and observer diagnostics are additional worktree changes. The original
recordings and all preexisting implementation are retained. Final source
hashes/copies, preservation checks and process/container audit are saved at
the evidence root. The initial container was stopped; after the checks it is
restored to stopped with no surviving actors from these trials.

Reproduce serially inside the sourced Jazzy container from `Rover/`, using
**new** output paths. These pivot commands are expected to fail their endpoint
gate under the measured configuration:

```bash
python3 tests/navigation/run_authority_pivot.py --output NEW-STOCK
python3 tests/navigation/run_authority_pivot.py --symmetric-drive --output NEW-LEFT
python3 tests/navigation/run_authority_pivot.py --symmetric-drive --direction -1 \
  --output NEW-RIGHT
cmake -S tests/navigation/pivot_observer -B NEW-OBSERVER-BUILD
cmake --build NEW-OBSERVER-BUILD -j2
python3 tests/navigation/run_authority_pivot.py --symmetric-drive --direction -1 \
  --observer NEW-OBSERVER-BUILD/libpivot_observer.so --output NEW-CONTACT
python3 tests/navigation/analyze_authority_contacts.py NEW-CONTACT \
  --output NEW-CONTACT-ANALYSIS.json
```

Domain 219, unique Gazebo partitions and seed 42 remain the fixture settings.
Original stamps and canonical runtime feedback are preserved. No live command
sources should run during replay. The source of the first trials is copied;
the initial passive observer binary was rebuilt for raw-message recording and
was not separately archived before that rebuild. Its build log and CSV remain,
but a byte-identical binary replay of that first observer trial is unavailable.

## Next model decision

The approved four-roller candidate is **not a fix** and stays off by default.
Do not enable it merely because its software checks pass.

A concrete next proposal is a separate **six-contact-rollers-per-side**
experimental profile:

- Evenly distribute centers over the existing 150 mm span: x positions
  -75/-45/-15/+15/+45/+75 mm, derived from the model span. Retain the existing
  end-joint names, radius, lateral/vertical placement, tread visuals,
  body/sensor frames and two-side controller. Intermediate cylinders overlap;
  the profile must explicitly retain disabled self-collision between these
  proxy links and verify ground contacts separately.
- Redistribute the existing 0.100 kg roller mass equally over the twelve
  proxies. Preserve total mass and center of mass. Preserve the original
  locked-joint aggregate inertia by adding the model-derived longitudinal
  second-moment difference to chassis Iyy/Izz: with current dimensions this
  difference is 0.000300 kg m² for each. Validate the resulting individual and
  aggregate inertias; these remain uncalibrated simulation parameters, not
  hardware measurements or a physical belt model.
- Derive the expanded side lists and support/self-geometry from the expanded
  candidate model; verify the original outer footprint and sensor calibration.
  Keep all original limits, friction coefficients and endpoint/stopped guards.
  Defaults remain original, profiles are mutually exclusive, and the
  front-only motor-response combination remains rejected pending its own
  reviewed extension.
- Start with isolated positive/negative Spin and offline actual body/contact
  motion. Stop at this bounded gate before a route. More contacts provide no
  promised pivot center or numerical pass.

This is a proposal, not an implemented model. A genuine belt-contact backend
would be a larger alternative. Balancing guessed masses or friction merely
to pass this gate is not an adopted remedy.

The other option is an explicitly reviewed axle-reference/transition redesign,
with the route and swept-footprint implications already listed in the geometry
review. No such change has been chosen. **Stop for the lead's contact-model
versus motion-reference decision before implementing another remedy.**
