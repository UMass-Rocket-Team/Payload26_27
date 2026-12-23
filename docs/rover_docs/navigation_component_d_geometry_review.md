# Navigation D: drivetrain/reference decision

Subsequent result: the user authorized A. Its
[implementation and isolated pivot trials](navigation_component_d_symmetric_drive_report.md)
show that four driven rollers still pivot around the front axle and fail the
endpoint gate. The proposal below is retained as the pre-experiment review;
its recommendation is not a validated fix.

December 22, 2026. **Baseline geometry audit PASS; remediation awaiting the
lead's model/reference decision. D physical gate remains FAIL / not accepted.**
No candidate drivetrain has been implemented or simulated. This continues the
[fix handoff](navigation_component_d_fix_handoff.md) and preserves the original
[investigation](navigation_component_d_investigation.md) and failed recordings.

## Finding and recommendation

The model has two driven front rollers and two passive rear rollers, rather
than a coupled belt. The observed front-axle pivot is consistent with that
representation. Recommend evaluating an **opt-in symmetric roller-drive
candidate**, retaining `base_link` at the chassis center and the existing
route/pose contracts. This is a proposed simulation approximation, not a claim
that four physical motors are intended or that the candidate will meet the gate.

The lead must choose whether to change the simulation's traction representation
or redesign the motion reference. The fix handoff explicitly requires that
decision before changing accepted geometry or frame contracts. No runtime
change is selected by this report.

## Audit of the current model

Fresh expansion uses the authoritative sensor configurations and model helper,
with LiDAR and IMU enabled as in the failed route. `gz sdf -p` and `gz sdf -k`
pass. The SDF retains `base_link` as the identity model origin; its joint poses
match the expanded URDF to 1e-12 m. All roller collisions retain friction
parameters `mu=1`, `mu2=0.1`, `fdir1=1 0 0`. These stored parameters are not a
new friction-model or traction validation.

| Joint | Position in `base_link`, meters | ROS control interfaces |
| --- | --- | --- |
| `left_wheel_joint` | (+0.075, +0.0545, −0.025) | Velocity command; position/velocity state |
| `right_wheel_joint` | (+0.075, −0.0545, −0.025) | Velocity command; position/velocity state |
| `left_rear_wheel_joint` | (−0.075, +0.0545, −0.025) | Position/velocity state only |
| `right_rear_wheel_joint` | (−0.075, −0.0545, −0.025) | Position/velocity state only |

The controller lists only the front joints. Model/controller roller radius
and separation agree: **0.0275 m / 0.109 m**. The tread envelopes are visual;
there is no belt collision or mechanical coupling between front and rear.
The existing [model documentation](tracked_model.md) records that mimic joints
previously crashed the installed control plugin. No mimic remedy was retried.

Matching-version upstream `gz_ros2_control` source marks joints without command
interfaces as passive; its idle zero-hold branch applies only to actuated
joints. It writes velocity-controlled joint commands through Gazebo's
`JointVelocityCmd`. This supports treating the rear rollers as passive in this
configuration, rather than assuming the plugin brakes them at zero. This is
source inspection, not runtime tracing or a binary/source equivalence audit.
[gz_ros2_control 1.2.20 implementation](https://github.com/ros-controls/gz_ros2_control/blob/1.2.20/gz_ros2_control/src/gz_system.cpp#L716-L783).

The IMU remains at the chassis center. LiDAR center is
**(0.075, 0, 0.0825) m** in `base_link`; body projection is identity. Nominal
support offset is **0.0525 m**, and spawn height is **0.055 m**.

Recomputing the retained `route-cli-1` recording reproduces the prior numbers:

| Quantity | Recomputed baseline |
| --- | --- |
| Actual yaw change | 1.603534912 rad (91.876°) |
| Actual body-center displacement | 0.107339273 m |
| Maximum front-axle displacement | 0.000618464 m |
| Fixed-front-axle final-position prediction error | 0.000603691 m |
| Estimated endpoint error at FAULT | 0.096660457 m; limit 0.050000000 m |

There is no candidate after-result. The original recorded FAULT remains a
failure; normal analyzer exit means the analysis completed.

## Concrete remedies and consequences

| Choice | Concrete implementation | Effect on contracts and limitations |
| --- | --- | --- |
| **A. Symmetric roller drive — recommended candidate** | Add velocity command interfaces to rear rollers and include front/rear joint names in each existing controller side list. Both rollers on one side receive that side's command. Use an explicit opt-in profile; keep the original model behavior available. | Retains body frame, sensor mounts, collision geometry, nominal footprint, A/B route coordinates and C endpoint criteria. Changes contact actuation and wheel feedback aggregation. A centered pivot is a hypothesis requiring measurement; skid, load asymmetry and localization can still cause failure. |
| **B. Define the motion reference at the front axle** | Either move canonical `base_link` horizontally +0.075 m, keeping the physical chassis/sensors fixed, or retain canonical body odometry and explicitly introduce an axle navigation reference derived from it. Use stock Spin about that reference only after adapting every consumer. | Changes the point that route coordinates, stationary checks, Spin and endpoint guards describe. Requires an explicit A/C/Nav2/footprint/reference design review. The chassis center still moves about 10.6 cm during a 90° pivot. A frame rename or shifted endpoint guard alone is insufficient. |
| **C. Retain body reference and account for offset turns** | Redesign transition trajectories to account for body motion around the axle, including validated approach/departure and swept footprint. | Changes the approved stop/in-place-Spin/translate sequence and possibly route execution geometry. Requires a reviewed controller/trajectory design; no narrow scalar velocity adapter can make the body center stationary under the fixed-axle rolling assumption. |

For A, the proposed controller-list change is:

```yaml
left_wheel_names: [left_wheel_joint, left_rear_wheel_joint]
right_wheel_names: [right_wheel_joint, right_rear_wheel_joint]
```

The installed `diff_drive_controller` **4.43.1** exposes string arrays for both
parameters and a `wheels_per_side_` member. Its installed declarations were
copied into the evidence directory. This establishes configuration support,
not successful activation or candidate dynamics. The existing gateway and
controller remain the only command path; no new wheel-command publisher or
controller is proposed. Equal side velocities approximate track coupling
kinematically; they do not model a belt, shared torque, compliance or hardware
traction. Geometry, masses and friction should stay fixed for this first
comparison so the actuation change can be assessed on its own.

The matching-version controller source writes the same calculated velocity to
every wheel handle on a side and averages side feedback for wheel odometry.
[diff_drive_controller 4.43.1 implementation](https://github.com/ros-controls/ros2_controllers/blob/4.43.1/diff_drive_controller/src/diff_drive_controller.cpp#L141-L285).
An important limitation follows from planar rigid-body kinematics: local
longitudinal contact velocity is `v_x - angular_velocity*y`, independent of
the contact's fore/aft coordinate. A freely rolling rear roller can already
match its front partner's longitudinal speed. Commanding equal front/rear
speeds therefore does **not** by itself establish a centered instantaneous
pivot. Lateral slip, contact loads and the actual actuation response must be
measured. A is a bounded model-fidelity experiment; the physical pivot's exact
contact-dynamics cause and the candidate's effectiveness remain unisolated.

**Motor-response dependency:** `rover_sim_response/response.cpp` names only the
two front joints and stores two response states. Enabling it unchanged with
four commanded rollers would delay only the front pair. The candidate must
reject that combination until an explicitly approved extension and validation
apply response consistently to both contacts on each side. Its original
two-joint profile and accepted limitations must remain preserved. Do not enable
motor response as part of this proposed first stock-response Spin comparison.

For B, moving the reference horizontally while retaining the sensors' physical
mounts would give IMU position **(−0.075, 0, 0) m** and LiDAR center
**(0, 0, 0.0825) m** relative to the new frame. The LiDAR-to-IMU extrinsic
would stay the same, but IMU-to-body projection, including the angular
cross-product term and covariance propagation, must change. Moving the IMU
physically to avoid that projection would instead change simulated IMU
acceleration and is a separate sensor change. A navigation-only axle frame
would retain canonical odometry but need explicit pose/twist/footprint
conversion and stock-server configuration; it must not create another
`odom -> base_link` owner or substitute wheel feedback.

The model-derived polygon bounds in the chassis frame are
**x=[−0.1125, +0.1125], y=[−0.0651, +0.0651] m**. Shifting its reference
horizontally to the front axle gives **x=[−0.1875, +0.0375] m**. Its maximum
vertex radius about the reference increases from **0.121105 m** to
**0.192256 m**. These are unpadded planar polygon sweep radii, not measured
obstacle clearance. Existing padding/inflation and perception policy remain
unchanged. An axle route would describe a different physical centerline from
the currently approved body-center route, so its endpoints cannot inherit
the old meaning without review. All choices still require hardware intent
and eventual hardware calibration to be established.

For C, write `A = B + R(yaw) * (a, 0)`, with `a=0.075 m`. A fixed axle gives
body displacement `2*a*sin(abs(turn)/2)`: **0.106066 m** for an exact 90° turn
starting exactly at the corner. Under the planar no-lateral-slip axle
assumption, body lateral velocity is `−a*angular_velocity`, or
**−0.0375 m/s** at the configured +0.5 rad/s. A forward scalar command cannot
cancel that lateral component while retaining rotation. Actual contact slip
is why candidate motion must be measured rather than inferred from this
ideal calculation. Neither corner compensation nor tolerance relaxation was
implemented.

## Bounded implementation gate if A is approved

1. Add an opt-in model/controller profile, deriving its side lists and
   interfaces from shared configuration. Keep the original profile and
   accepted stock/experimental defaults. Reject incompatible motor-response
   combinations explicitly. Expand Xacro and validate SDF; compare collision
   geometry, masses, sensor transforms, body projection, support and footprint
   with this baseline. Verify controller activation, claimed interfaces,
   side targets and wheel feedback. Avoid mimic joints.
2. Run isolated positive/negative Spin trials through selector → existing
   gateway → existing controller, with canonical runtime feedback. Keep truth
   offline. Retain source stamps, authority transitions, action terminal
   acknowledgment, all canonical twist axes and new advancing stopped dwell.
   Measure body-center and both axle trajectories, heading and final estimated
   endpoint with unchanged **0.05 m / 5°** criteria. Report physical endpoint
   separately. No route follows automatically from a successful Spin.
3. Validate the affected standalone command/controller and sensor/localization/
   footprint contracts and original motor-response profile as appropriate.
   Report failed attempts and source hashes; stop for review. A subsequent
   full route and D fault/braking matrix remain separate unfinished work.

The stopped-feedback bias, strict future-stamp race, lifecycle intermittency
and original whole-suite logging failure remain unresolved by this geometry
audit. They may prevent a candidate trial from reaching its gate. Do not
change their policies or choose alternate feedback to complete a Spin.

## Changes, verification and evidence

New diagnostic: `Rover/tests/navigation/audit_authority_geometry.py`. It expands
the baseline model, checks SDF, compares roller positions and controller
interfaces, derives sensor/footprint quantities, and hashes its inputs. It
starts no ROS/Gazebo actors. Its analytic alternatives are not simulated
candidate results. This document is new; the fix handoff gains only a pointer.
No dependencies were added and no package rebuild was needed.

Evidence root:
`Rover/artifacts/navigation/d-geometry-review-20261222T233253188762Z/`.
This is ignored local evidence, unavailable in a clean clone.

- `initial-status.txt`, `initial-tracked.diff`, `initial-untracked.txt`,
  `initial-manifest.json`, `before/`: all **23** preexisting modified/untracked
  files preserved before edits; branch `navigation`, HEAD
  `b78751de36eb99aa70eae23a8438a083112f3d2e`. No applicable `AGENTS.md` found.
- `baseline-audit/`, `audit-run.log`: first successful audit; retained after
  replacing diagnostic arithmetic literals with shared tracking-config reads.
- `baseline-audit-final/`, `audit-final.stdout/stderr`: final baseline audit,
  expanded URDF/SDF, validation output, geometry and source hashes.
- `retained-pivot-recomputed.json`, `pivot-recompute.stdout/stderr`: offline
  reproduction of the retained failure, with no writes to the old recording.
- `review-commands.json`, `installed-versions.stdout`, installed controller
  headers, `environment.json`: commands and local implementation evidence.
- `output-reuse-rejection.stderr`, `reuse-preservation.json`: an existing output
  directory is refused; every file in the prior output is unchanged.
- `preservation-check.json`, final manifests, diff/compilation checks and
  process/container audit: final integrity and cleanup evidence.

Commands inside the existing ARM64 Jazzy container, from `Rover/`, after
sourcing `/opt/ros/jazzy/setup.bash` and `install/local_setup.bash`:

```bash
python3 tests/navigation/audit_authority_geometry.py \
  --output artifacts/navigation/d-geometry-review-20261222T233253188762Z/baseline-audit-final
python3 tests/navigation/analyze_authority_diagnostics.py route \
  artifacts/navigation/component-d-investigation-20261222T223724805813Z/route-cli-1 \
  --output artifacts/navigation/d-geometry-review-20261222T233253188762Z/retained-pivot-recomputed.json
```

Use new output paths when repeating. The audit records its exact `gz sdf -p`
and `gz sdf -k` commands. SDF validation, geometry/interface consistency,
retained-pivot reproduction, compilation and preservation checks pass. No
physical trial or full regression was run; runtime is unchanged. Initial
inspection also recorded that host Docker access needs normal escalation,
container `rg` is absent (used installed files directly), and the unprefixed
`libsdformat14` package name is absent (recorded `ros-jazzy-sdformat-vendor`
instead). These are environment observations, not navigation failures.

The existing container was initially stopped, was used for offline checks,
and is restored to stopped after a process audit. No model/frame candidate,
acceptance threshold or E/F/G work was adopted. **Next decision: approve A's
opt-in symmetric roller-drive experiment, or select a reference/trajectory
redesign for a separate proposal.**
