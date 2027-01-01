# First-time setup

The Dev Container supplies ROS 2 Jazzy, Gazebo Harmonic, Nav2, RViz, and build
tools. VS Code opens the **whole repository**, so docs, source files, and Git
are available together. ROS packages live under `Rover/`.

## 1. Prepare your computer

Use an Ubuntu desktop or Ubuntu VM with Docker, Git, `xauth`, VS Code, and the
**Dev Containers** extension. Docker must work for your normal user.
Install ROS and Gazebo only inside the container.

The tested setup is Ubuntu 24.04 ARM64 in UTM on Apple Silicon. Native macOS
Docker Desktop and Windows/WSLg graphics have not been validated. Allow roughly
15 GB free for the initial image and build cache; usage varies.

## 2. Open the repository

In an **Ubuntu host terminal**:

```bash
cd ~
git clone https://github.com/UMass-Rocket-Team/Payload26_27.git
cd Payload26_27
code .
```

If already cloned, skip `git clone`. For HTTPS authentication, enter your GitHub
username and approved personal access token at the password prompt.

1. Open the **repository root**, not the `Rover/` subfolder.
2. Press **Ctrl+Shift+P → Dev Containers: Reopen in Container**.
3. Wait for setup and its automatic checks, then select **Terminal → New Terminal**.

If VS Code asks you to create container configuration, cancel: the repository
already contains `.devcontainer/devcontainer.json`. Check that the folder you
opened contains that file.

## 3. Check it works

In the **container terminal**:

```bash
cd /workspaces/Payload26_27
bash Rover/scripts/environment/verify_environment.sh
bash Rover/scripts/checks/test_gazebo.sh
# Close Gazebo before running this:
bash Rover/scripts/checks/test_gazebo.sh rviz
```

Gazebo should show colored shapes. Try moving the camera and using Play/Pause.
RViz should show a grid; a missing `map` frame warning is expected before rover
nodes are running.

## 4. View the rover in Gazebo

Close any earlier Gazebo and robot-state-publisher processes, then run
this command inside the container.

```bash
bash /workspaces/Payload26_27/Rover/scripts/start_rover.sh
```

Select `tracked_rover` in the Entity Tree and use **Move To** to focus the
camera. Physics starts automatically. Press **Ctrl+C** in the startup
terminal to stop the processes and run the command again for a fresh world.
Controller activation and driving use the separate
[command and control launch](../Rover/src/rover_control/README.md).

LiDAR simulation requires `ros-jazzy-ros-gz-bridge` 1.0.25 or newer. Use
**Dev Containers: Rebuild Container** to update an older environment.
