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

See [simulation startup instructions](docs/rover/devcontainer_quickstart.md#view-the-rover-in-gazebo)
for camera controls and startup behavior, and [the model guide](docs/rover/tracked_model.md)
for dimensions and simulation limits. Driving is a separate step.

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
| `Rover/src/` | ROS 2 packages, one folder each |
| `Rover/src/external/` | Third-party packages from `rover.repos` (not committed) |
| `docs/` | Setup, everyday commands, troubleshooting, and validation |
| `Rover/rover.repos` | List of external repositories to clone into `src/external/` |

Each package under `Rover/src/` has one owning workstream. The owner is listed in the package's own
README. Packages are added as the architecture is finalized.

## Git rules

- Never commit to `main`. Make a new branch for each task
- Open a pull request
- `main` must always build. Run `colcon build` and `colcon test` before opening a PR.
- A PR that touches another workstream's package needs that owner's review.
- Keep PRs small. One task per PR.

## Code conventions
- Put logic in plain C++ classes and functions with no ROS includes, and write gtest tests for them.
- ROS nodes are thin wrappers that connect topics, services, and parameters to that logic.
