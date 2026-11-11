# Small tracked rover model

`Rover/models/test_diff_drive_xacro.urdf` describes a simplified tracked rover.
It replaces the previous two-sphere-and-caster demonstration. The filename is
retained for existing references. This is the current working geometry; the
roadmap's four independent wheel interfaces describe the earlier concept.

## Dimensions and assumptions

| Quantity | Placeholder |
| --- | --- |
| Chassis length × width × height | 200 × 70 × 35 mm |
| Each tread length × width × height | 240 × 20 × 55 mm |
| Chassis-to-tread gap, each side | 2 mm |
| Overall length × width × height | Approximately 240 × 114 × 55 mm (hub markers add 1.2 mm to width) |
| Track center-to-center separation | 94 mm |
| Contact roller radius | 27.5 mm |
| Front-to-rear roller center distance | 185 mm |
| Chassis ground clearance on a level floor | 10 mm |
| Mass | 0.7 kg total: 0.5 kg body, 0.05 kg per track assembly, 0.025 kg per roller |

The treads extend 20 mm beyond each end of the chassis and 10 mm above and below
it. Masses are estimates, not measurements. Box and cylinder inertia formulas
replace the old demonstration values; tread assembly inertia uses a bounding-box
approximation. The chassis and tracks are centered on the same height.

The body frame, `base_link`, is at the chassis center, with +X forward, +Y left,
and +Z up. Spawn the model at **z = 0.030 m** on a floor at z = 0. It should settle
with `base_link` about 0.0275 m above the floor. Positions in the Xacro are meters.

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
state broadcaster. It uses the actual 27.5 mm roller radius and 94 mm separation,
instead of the old installed demo's much larger dimensions. Its body velocity
input is `/diff_drive_controller/cmd_vel` (`geometry_msgs/msg/TwistStamped`)
without a namespace. The controller timeout is 0.5 seconds.

## Preparing the model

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
the rover at z = 0.030 m. It reads the current Xacro on every run. Press Ctrl+C
to stop the launched processes before rerunning. Close earlier manual Gazebo
and robot-state-publisher sessions before starting it.

The script does not activate drivetrain controllers or publish movement commands.
`Rover/scripts/checks/test_gazebo.sh` remains a separate sample-shapes graphics check.

## Changing dimensions

Edit the named properties at the top of the Xacro. Roller locations, tread end
positions, joint offsets, and inertias are derived from these dimensions. Keep
`track_length > track_height` and use positive dimensions and masses. If changing
`body_width`, `track_gap`, `track_width`, or `track_height`, also update the YAML:

```text
wheel_radius     = track_height / 2
wheel_separation = body_width + 2 * track_gap + track_width
```

Changing dimensions may also require a different spawn height and contact tuning.

## Validation — November 5, 2026

Checked in the existing ARM64 ROS Jazzy development image using Gazebo Sim 8.15.0:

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
