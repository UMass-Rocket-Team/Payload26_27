# UMass Rocketry IREC Payload Rover

Autonomous rover that deploys from the rocket after landing, drives a coverage pattern while logging
LiDAR-inertial data, and returns to the rocket. The terrain map is built offline from the logged data
after recovery.

Stack: ROS 2 Jazzy, Ubuntu 24.04, C++17 (Python for launch files and the ground pipeline).

## Getting started

Full instructions are in [docs/setup.md](docs/setup.md). Short version:

1. Install Git, VS Code with the Dev Containers extension, and Docker.
2. Clone this repo on your Linux desktop or Ubuntu VM. See the setup guide for platform limitations.
3. Open the **repository root** in VS Code and click **Reopen in Container**.
4. Wait for the first build (10 to 20 minutes), then run the verification and graphics checks in the setup guide.

## View the rover in Gazebo

Inside the Dev Container, run:

```bash
bash /workspaces/Payload26_27/Rover/scripts/start_rover.sh
```

This opens a flat world and spawns the current rover model. Close earlier manual
Gazebo sessions first. Press **Ctrl+C** to stop everything it started, then rerun
the same command to start fresh. No build or command arguments are needed.

See [simulation startup instructions](docs/setup.md#4-view-the-rover-in-gazebo)
for camera controls and startup behavior, and [the model guide](docs/rover_docs/tracked_model.md)
for dimensions and simulation limits. Driving is a separate step.

The [Command & Control MVP](Rover/src/rover_control/README.md) adds a Python
pygame/script source and a C++ limiting gateway. After building and sourcing
the workspace, run `ros2 launch ./launch/cnc_sim_launch.py` from `Rover/` for
keyboard driving, or add `input_mode:=scripted`. This separate launch activates
the existing drivetrain; the view-only command above remains unchanged.

Localization has a separate startup command, retaining the 100 Hz IMU:

```bash
ros2 launch Rover/launch/localization_sim_launch.py
```

Run it from the repository root after building and sourcing the workspace. It
starts keyboard C&C after sensors, mounting TF and canonical body odometry are ready.
See [localization startup and limitations](Rover/config/localization/README.md).
Localization publishes full 3D `/odom` and owns `odom -> base_link`; independent
wheel odometry remains available. Final accuracy acceptance is pending, and the
default flat world has limited translation observability.

## Architecture and plans

- [Software roadmap](docs/rover_docs/dev_roadmap.md) and [tracked rover model](docs/rover_docs/tracked_model.md)
- [Localization and odometry](docs/rover_docs/localization_design_notes.md)
- [Terrain perception and local mapping](docs/rover_docs/terrain_perception.md)
- [Navigation plan](docs/rover_docs/navigation_plan.md) and [current disconnected checks](docs/rover_docs/navigation_component_f_repeatability_report.md)

## Building

```bash
cd /workspaces/Payload26_27/Rover
colcon build --symlink-install
source install/setup.bash
```

Run `colcon build` from `Rover/` (the container opens the whole repository). Ctrl+Shift+B builds in that directory automatically with debug symbols and a compile database.

## Layout

| Folder | Contents |
|---|---|
| `.devcontainer/` | Repository-wide Dev Container entry point. Edit through a PR; everyone rebuilds |
| `.vscode/` | Shared build tasks and C++ include paths |
| `Rover/launch/` | Launch files, grouped by component; `cnc_sim_launch.py` starts simulation and C&C |
| `Rover/scripts/` | Startup commands and helpers under `environment/`, `checks/`, and component folders |
| `Rover/config/` | Parameters and scripts for motion, grouped under `rover_control/` and `drivetrain/` |
| `Rover/src/` | ROS package definitions and implementation; each package uses `cpp/` and/or `python/` |
| `Rover/tests/` | Tests grouped by component |
| `Rover/models/`, `Rover/worlds/` | Robot geometry and Gazebo environments |
| `Rover/src/external/` | Third-party packages from `rover.repos` (not committed) |
| `docs/` | Setup, architecture, plans and validation results |
| `Rover/rover.repos` | List of external repositories to clone into `src/external/` |

Each package under `Rover/src/` has one owning workstream. The owner is listed in the package's own
README. Packages are added as the architecture is finalized.

Launch files, helper scripts, configuration, and tests each have one workspace-level
location. The package's `CMakeLists.txt` installs its resources from those locations.
Keep the complete `Rover/` tree together when building; a source package folder alone
does not include its shared resources. Generated `build/`, `install/`, `log/`, and
`artifacts/` directories are ignored by Git.

## Git rules

- Never commit to `main`. Make a new branch for each task
- Open a pull request
- `main` must always build. Run `colcon build` and `colcon test` before opening a PR.
- A PR that touches another workstream's package needs that owner's review.
- Keep PRs small. One task per PR.

## Code conventions
- Put logic in plain C++ classes and functions with no ROS includes, and write gtest tests for them.
- ROS nodes are thin wrappers that connect topics, services, and parameters to that logic.
