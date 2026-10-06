# Setup guide

The supported development environment is the devcontainer in this repo. It gives everyone the same
Ubuntu 24.04, ROS 2 Jazzy, compilers, and packages.

## 1. Install

Everyone:
- Git
- VS Code with the **Dev Containers** extension (ms-vscode-remote.remote-containers)

Then, by system:
- **Windows:** install WSL2 with Ubuntu, then Docker Desktop with WSL integration turned on for
  your Ubuntu distro. Open an Ubuntu terminal for everything below.
- **macOS:** Docker Desktop.
- **Linux:** Docker Engine, and add your user to the `docker` group.

## 2. Clone

Windows users: clone inside the Ubuntu filesystem (for example `~/rover_ws`), not under `C:\`.
Builds are many times slower through the Windows mount.

```
git clone <REPO_URL> rover_ws
cd rover_ws
code .
```

On Windows, run `code .` from the Ubuntu terminal so VS Code opens through WSL.

## 3. Open in the container

VS Code shows a prompt: **Reopen in Container**. Click it. The first build takes 10 to 20 minutes.
Later opens take seconds.

If the prompt does not appear: press F1 and run **Dev Containers: Reopen in Container**.

## 4. Check that it works

In the VS Code terminal (it opens inside the container):

```
printenv ROS_DISTRO              # should print: jazzy
colcon build                     # should finish with 0 packages
ros2 run demo_nodes_cpp talker   # terminal 1
ros2 run demo_nodes_cpp listener # terminal 2
```

If the listener prints the talker's messages, the environment works.

## Daily loop

```
# edit code in VS Code
colcon build --symlink-install --packages-select <package_name>
source install/setup.bash
ros2 launch <package_name> <file>.launch.py
```

Ctrl+Shift+B runs a full build. New terminals source the workspace automatically once it has been
built.

## Tutorials

Do the ROS 2 tutorials in a scratch workspace outside the repo so tutorial code never ends up in `src/`:

```
mkdir -p ~/tutorial_ws/src
cd ~/tutorial_ws
```

Order: CLI tools, then Client libraries (workspace, publisher/subscriber in C++, parameters, launch),
then tf2. Skip composition and lifecycle nodes for now.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `package not found` or `executable not found` | `source install/setup.bash` |
| Strange build errors | Delete `build/`, `install/`, `log/` and rebuild |
| Build is very slow on Windows | The repo is under `C:\`. Move it into the WSL filesystem |
| Container fails to start | Check Docker Desktop is running and WSL integration is on |
| Dockerfile changed | F1, then **Dev Containers: Rebuild Container** |
| `ros2 topic echo` shows data but your node sees none | QoS mismatch. Sensor topics need `rclcpp::SensorDataQoS()` |

Always run `colcon build` from the workspace root, never from inside `src/`.
