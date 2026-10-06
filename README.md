# UMass Rocketry IREC Payload Rover

Autonomous rover that deploys from the rocket after landing, drives a coverage pattern while logging
LiDAR-inertial data, and returns to the rocket. The terrain map is built offline from the logged data
after recovery.

Stack: ROS 2 Jazzy, Ubuntu 24.04, C++17 (Python for launch files and the ground pipeline).

## Getting started

Full instructions are in [docs/setup.md](docs/setup.md). Short version:

1. Install Git, VS Code with the Dev Containers extension, and Docker.
2. Clone this repo (Windows: inside the WSL Ubuntu filesystem).
3. Open the folder in VS Code and click **Reopen in Container**.
4. Wait for the first build (10 to 20 minutes), then run the talker and listener test in the setup guide.

## Building

```
colcon build --symlink-install
source install/setup.bash
```

Run `colcon build` from the repo root. Ctrl+Shift+B runs the same build in VS Code.

## Layout

| Folder | Contents |
|---|---|
| `.devcontainer/` | Dockerfile and devcontainer config. Edit through a PR; everyone rebuilds |
| `.vscode/` | Shared build tasks and C++ include paths |
| `src/` | ROS 2 packages, one folder each |
| `src/external/` | Third-party packages from `rover.repos` (not committed) |
| `docs/` | Team list, setup guide, architecture notes |
| `rover.repos` | List of external repositories to clone into `src/external/` |

Each package under `src/` has one owning workstream. The owner is listed in the package's own
README. Packages are added as the architecture is finalized.

## Git rules

- Never commit to `main`. Branch per task, named `yourname/short-description`.
- Open a pull request, get one review, then squash merge.
- `main` must always build. Run `colcon build` and `colcon test` before opening a PR.
- Never commit `build/`, `install/`, `log/`, or bag files.
- A PR that touches another workstream's package needs that owner's review.
- Keep PRs small. One task per PR.

## Code conventions

- Put logic in plain C++ classes and functions with no ROS includes, and write gtest tests for them.
- ROS nodes are thin wrappers that connect topics, services, and parameters to that logic.
- No hardcoded tuning values. Use ROS parameters loaded from YAML files in each package's `config/`.
- Format with clang-format using the `.clang-format` in this repo.
- Develop against simulation and bag replays, not hardware.

## Team

See [docs/team.md](docs/team.md).
