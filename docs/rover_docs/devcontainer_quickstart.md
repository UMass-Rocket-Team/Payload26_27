# Everyday Dev Container commands

For first-time installation, use [setup](../setup.md).

## Open and return later

In an **Ubuntu host terminal**:

```bash
cd ~/Payload26_27
code .
```

Select **Ctrl+Shift+P → Dev Containers: Reopen in Container**, then open a new
terminal. Normal reopening reuses the existing environment; no rebuild is needed.

**All commands below run inside the container.** Its repository root is
`/workspaces/Payload26_27`. Your edits are also saved in the host checkout.

## Build and test ROS code

**Ctrl+Shift+B** runs the build task in `Rover/` automatically. To run manually:

```bash
cd /workspaces/Payload26_27/Rover
colcon build --symlink-install --parallel-workers 2
source install/setup.bash
colcon test
colcon test-result --verbose
```

After adding or rebuilding packages, source `install/setup.bash` from `Rover/`
or open a fresh terminal. A result of zero packages is normal until packages
are added to `Rover/src/`.

## View the rover in Gazebo

Close any Gazebo and robot-state-publisher processes from the previous manual
startup, then run this single command inside the container:

```bash
bash /workspaces/Payload26_27/Rover/scripts/start_rover.sh
```

It opens a flat world, expands the current rover model, publishes its robot
description, bridges simulation time, and spawns the rover. No build is needed.
Select `tracked_rover` in Gazebo's Entity Tree and use **Move To** to focus on it.
Physics starts automatically. Press **Ctrl+C** in the startup terminal to stop
all processes it launched; then run the same command again to start fresh.

This command has no arguments. Each run reads the current model and controller
configuration files. Controller activation and movement are separate steps.

## Simulated IMU

The IMU is disabled by default so the existing view-only startup stays unchanged.
To start the simulated IMU alongside the rover:

```bash
ros2 launch Rover/launch/simulation/view_rover_launch.py imu_enabled:=true
```

It publishes `sensor_msgs/msg/Imu` on `/imu/data` at 100 Hz with frame
`imu_link`. The provisional mount is at the `base_link` origin, with zero
orientation and zero measurement noise. These simulation defaults are in
`Rover/config/sensors/imu.yaml`; the sensor is raw data only and does not fuse
or replace the drivetrain's odometry. Startup waits for a valid IMU message
with a matching simulation timestamp. The sensor is simulated by Gazebo's IMU
system, and the bridge converts its native message to ROS.
Gazebo may log that `gz_ros2_control` skipped the IMU because it is not declared
as a ros2_control hardware interface; this milestone deliberately publishes the
raw Gazebo sensor directly through `ros_gz_bridge` instead.

## Gazebo graphics check or RViz

```bash
cd /workspaces/Payload26_27
bash Rover/scripts/checks/test_gazebo.sh
# Close Gazebo, or use another terminal:
bash Rover/scripts/checks/test_gazebo.sh rviz
```

Stop a terminal's running program with **Ctrl+C**.

## Add a dependency

1. Add its package name to the `apt-get install` list in
   `.devcontainer/Dockerfile`, keeping the trailing `\` on continued lines.
   For example: `python3-numpy \`.
2. If a ROS package needs it, also update that package's `package.xml`.
3. Save, then select **Dev Containers: Rebuild Container**.
4. From the repository root, run `bash Rover/scripts/environment/verify_environment.sh`
   and check the new dependency works.
5. Commit the configuration change so teammates receive it when they rebuild.

Manual package installs inside the container may disappear on rebuild. Put
shared dependencies in the Dockerfile. To deliberately refresh package versions,
use **Rebuild Container Without Cache**, then repeat the checks; this downloads
packages again and can use substantial disk space. It is not needed daily.

## LiDAR bridge update (November 2026)

The LiDAR simulation environment requires `ros-jazzy-ros-gz-bridge` **1.0.25 or
newer** for its upstream ownership-cycle fix. After pulling the Dockerfile
change, teammates with existing containers should stop their simulations and
select **Dev Containers: Rebuild Container**. New builds enforce the minimum;
simply reopening an old container does not update packages.

Alternatively, update just the bridge inside an existing container:

```bash
sudo apt-get update
sudo apt-get install --only-upgrade ros-jazzy-ros-gz-bridge
dpkg-query -W ros-jazzy-ros-gz-bridge
```

Check that the reported version is at least 1.0.25. No host ROS installation is
needed. This update matters for teammates running the simulation; editing or
reviewing the repository alone does not require it. See the
[LiDAR validation record](lidar_milestone1_validation.md) for tested versions and
remaining shutdown limitations.

## Commit and push

From the repository root inside the container:

```bash
cd /workspaces/Payload26_27
git status
# For a new task, create a branch first:
git switch -c your-task-name
# Replace the example path with the files you changed:
git add docs/setup.md
git diff --cached
git commit -m "Describe your changes"
git push -u origin HEAD
```

Stay on your current task branch if you already have one. Open a pull request
on GitHub; do not commit directly to `main`.

GitHub login is separate from commit author name/email. VS Code can reuse a
supported host credential helper or SSH agent. If HTTPS asks for a password,
enter your approved PAT. Never save tokens in repository files. See
[Git troubleshooting](development_setup.md#git-login).

## Finish for the day

Save files, stop programs with **Ctrl+C**, and close the container window.
Use **Dev Containers: Reopen Folder Locally** to return to the host checkout.
Keep recordings in `Rover/bags/`; files outside the repository may be lost when
the container is replaced.
