# Small tracked rover model

`Rover/models/test_diff_drive_xacro.urdf` describes a simplified tracked rover.
It replaces the previous two-sphere-and-caster demonstration. The filename is
retained for existing references. This is the current working geometry; the
roadmap's four independent wheel interfaces describe the earlier concept.

## Dimensions and assumptions — updated December 16, 2026

The software lead identified the supplied design-team body dimensions and
approximate track contact length as the latest available. The lead approved
retaining the existing provisional roller diameter, track width, side gaps and
10 mm chassis clearance, lowering the tracks relative to the taller body, and
representing contact length by the front/rear roller-center span. See the full
[terrain perception handoff and implementation record](terrain_perception_handoff.md).

| Quantity | Current simulation value |
| --- | --- |
| Chassis length × width × height | 225 × 85 × 85 mm (design-team input) |
| Nominal track contact span | Approximately 150 mm (design-team input; modeled as roller-center spacing) |
| Each tread envelope length × width × height | 205 × 20 × 55 mm (provisional) |
| Chassis-to-tread gap, each side | 2 mm |
| Overall envelope without sensors | 225 × 129 × 95 mm (hub markers add 1.2 mm to width) |
| Track center-to-center separation | 109 mm |
| Contact roller radius | 27.5 mm |
| Front-to-rear roller center distance | 150 mm |
| Track/roller center Z relative to body center | -25 mm |
| Chassis ground clearance on a level floor | 10 mm (provisional, not hardware capability) |
| Mass | 0.7 kg total: 0.5 kg body, 0.05 kg per track assembly, 0.025 kg per roller |

The tread envelopes end 10 mm inside each chassis end and extend 10 mm below
the chassis bottom. Their center height is derived from body height, roller
radius and provisional ground clearance. Masses are estimates, not measurements.
The supplied contact area of approximately 4,000 has unconfirmed units and
total/per-track meaning; it is not used to infer track width or clearance.
Box and cylinder inertia formulas
replace the old demonstration values; tread assembly inertia uses a bounding-box
approximation. The chassis and tracks are centered on the same height.

The body frame, `base_link`, is at the chassis center, with +X forward, +Y left,
and +Z up. Launch derives spawn height from the expanded model's lowest nominal
collision surface plus a 2.5 mm drop. The current model spawns at **z = 0.055 m**
on a floor at z = 0 and should settle with `base_link` about **0.0525 m** above
the floor. This calculation uses zero nominal joint angles and supported URDF
box/cylinder/sphere collisions; it fails for unsupported geometry. It is launch
placement, not a runtime perception ground reference. Positions in the Xacro are meters.

The existing LiDAR stand bottom in `Rover/config/sensors/lidar.yaml` is at the new
chassis top, z = 0.0425 m. Its sensor center is (0.075, 0, 0.0825) m in base_link.
With the default mount, the housing top is about 145 mm above level ground.
Localization continues deriving extrinsics from the expanded model.

## Two side drives, approximated by rollers

Each side has a stationary, black, capsule-shaped tread visual with front and
rear cylindrical contact rollers. Only `left_wheel_joint` and
`right_wheel_joint` accept velocity commands. Each rear roller rotates freely
as a passive support. This gives two actuators, one per side. The grey hubs and
orange markers rotate with the rollers. There is no caster. A real belt would
couple the front and rear rollers; this simplified model does not enforce that
coupling. Mimic joints were tried but caused the installed Gazebo control plugin
to crash during initialization, so passive rear rollers are used instead.

Only the chassis and the four rollers have collision geometry. The decorative
tread envelopes have no collision geometry, so they do not oppose the rollers
by sliding against the floor. **The belt does not animate or contact the ground
between rollers.** Obstacle crossing, traction, and skid steering therefore
approximate a four-wheel rover rather than a real continuous track. Contact
friction uses a forward coefficient of 1.0 and a sideways coefficient of 0.1,
with the primary friction direction along X. Lower sideways friction permits
skid steering; these are simulation tuning values, not measured rubber
properties. This model is intended for initial command/control work on a flat
floor. Wheel odometry will differ from actual movement when rollers slip.

`gz_ros2_control` handles the two commanded joints and reads the two passive joints.
`Rover/config/drivetrain/tracked_rover_controllers.yaml` configures the drivetrain and joint
state broadcaster. It uses the model's 27.5 mm roller radius and updated 109 mm
separation. Its body velocity
input is `/diff_drive_controller/cmd_vel` (`geometry_msgs/msg/TwistStamped`)
without a namespace. The controller timeout is 0.5 seconds.

## Preparing the model

An opt-in `experimental_symmetric_drive:=true` profile commands front/rear
rollers together through the existing side controller. It remains **off by
default and failed the navigation pivot endpoint gate**; it is not an accepted
body-center-turn remedy. Use the simulation/localization launch so the matching
controller lists are derived automatically. Combining it with the front-only
motor-response plugin is rejected. See the
[experiment report](navigation_component_d_symmetric_drive_report.md) for the
measured failure, unchanged frame/geometry contracts and reproduction commands.

A separate `experimental_distributed_drive:=true` profile derives six commanded
contact rollers per side from the expanded baseline model. It redistributes
the existing roller mass and compensates chassis inertia to preserve total
mass, center of mass and locked-joint aggregate inertia. Sensor frames,
footprint, support height, friction and controller limits are retained.
Intermediate cylinders overlap with self-collision explicitly disabled.
This profile passed isolated left/right navigation pivots on December 23
(about 2.15 cm body displacement), but has no full-route or hardware acceptance.
It remains off by default and is mutually exclusive with symmetric drive;
motor-response combinations are rejected. Use the simulation/localization
launch argument: direct Xacro expansion still produces the baseline model.
See the [distributed-contact report](navigation_component_d_distributed_drive_report.md).

In the ROS Jazzy development container, from the repository root:

```bash
xacro Rover/models/test_diff_drive_xacro.urdf > /tmp/tracked_rover.urdf
gz sdf -p /tmp/tracked_rover.urdf > /tmp/tracked_rover.sdf
```

The default controller YAML path is resolved relative to the source Xacro. If
moving the generated model to another machine, supply a path accessible inside
that Gazebo environment:

```bash
xacro Rover/models/test_diff_drive_xacro.urdf \
  controller_config:=/absolute/path/to/tracked_rover_controllers.yaml \
  > /tmp/tracked_rover.urdf
```

To view it, run this single command inside the development container:

```bash
bash /workspaces/Payload26_27/Rover/scripts/start_rover.sh
```

The script uses `Rover/launch/simulation/view_rover_launch.py` to open the repository's flat
world, publish the current robot description, bridge simulation time, and spawn
the rover at the model-derived height (currently z = 0.055 m). It reads the current
Xacro on every run. Press Ctrl+C
to stop the launched processes before rerunning. Close earlier manual Gazebo
and robot-state-publisher sessions before starting it.

The script does not activate drivetrain controllers or publish movement commands.
`Rover/scripts/checks/test_gazebo.sh` remains a separate sample-shapes graphics check.

## Changing dimensions

Edit the named properties at the top of the Xacro. Roller locations, tread end
positions, joint offsets, and inertias are derived from these dimensions. Keep
`track_contact_length > 0` and use positive dimensions and masses. Overall track
length is `track_contact_length + track_height`. If changing
`body_width`, `track_gap`, `track_width`, or `track_height`, also update the YAML:

```text
wheel_radius     = track_height / 2
wheel_separation = body_width + 2 * track_gap + track_width
```

Spawn height follows nominal collision geometry automatically. When changing
body height, also adjust the existing LiDAR stand-bottom configuration to the
new chassis top. Physical contact tuning and hardware clearance remain separate.

## Validation — November 5, 2026

Historical checks for the previous 200 x 70 x 35 mm body and 185 mm roller span,
in the ARM64 ROS Jazzy development image using Gazebo Sim 8.15.0:

- Xacro expansion and Gazebo SDF schema validation passed.
- Geometry, total mass, controller radius/separation, two commanded interfaces,
  passive rear interfaces, YAML path, and argument overrides were checked.
- Both controllers activated in a temporary headless flat-floor world.
- Forward and reverse commands at 0.1 m/s moved the model in the expected
  directions; ground-truth displacement was approximately 0.118 m and -0.114 m
  during 1.2-second command intervals.
- Left and right commands at 0.5 rad/s turned the model in the expected
  directions; ground-truth yaw changes were approximately 0.476 and -0.478 rad
  during 1.2-second command intervals. This illustrates skid-related differences
  from ideal wheel odometry.
- Driven roller velocities matched the controller's targets, and all rollers
  stopped after command publication ceased and the timeout elapsed.
- The settled body frame height was within 10 mm of the nominal 27.5 mm.

The motion validation used temporary bringup and ground-truth instrumentation.
GUI appearance and rough-terrain behavior were not tested.

The committed startup launch was also checked in headless Gazebo for two
consecutive runs: each run created exactly one rover on the flat ground, and
all managed processes exited on launch shutdown. The documented launch-file
invocation and shell syntax passed. GUI rendering still needs a desktop check.


## Validation — December 16, 2026

The updated design-team body and approved provisional track placement pass
sensor-disabled/enabled SDF validation, the three-package build, 66 colcon tests
and 108 sensor/localization/geometry unit tests (11 opt-in lifecycle skips in
that unit invocation). Short headless smoke and forward/reverse/both-turn
maneuvers pass with existing C&C/localization. Gazebo's settled body height is
0.052499996 m, consistent with the nominal 52.5 mm support offset.

The separately executed graphical lifecycle suite is **10 passed, 1 failed**:
early C&C GUI shutdown required SIGKILL. This matches the previously accepted
intermittent startup-shutdown symptom; one isolated old-source diagnostic passed,
which does not resolve intermittency or establish geometry causality. Startup
IMU/wheel timing gaps remain recorded. This is not an all-green GUI, hardware,
mission or localization-accuracy acceptance. See the full
[perception implementation record](terrain_perception_handoff.md) for commands,
measurements, retained failure logs, limitations and the revised Component A plan.
