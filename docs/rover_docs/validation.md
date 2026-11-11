# Validation — November 3, 2026

Test host: Ubuntu 24.04 ARM64 in UTM, using software graphics.

## Current repository-wide container

| Check | Result |
| --- | --- |
| Image build and Dev Container startup | Passed |
| Entire repository mounted at `/workspaces/Payload26_27` | Passed |
| Docs and Git metadata accessible and writable inside container | Passed |
| ROS Jazzy packages, including Nav2 and MCAP | Passed |
| Non-root writes under `Rover/` | Passed |
| ROS talker/listener communication | Passed |
| Build/test commands run under `Rover/` | Passed; currently 0 packages and 0 tests |
| GitHub access without prompting for credentials | Not verified: credentials unavailable in the noninteractive check |

## Graphics checks before the mount-layout change

Gazebo Sim 8.15.0 rendered the six sample shapes with Ogre 1 and Mesa llvmpipe.
Simulation time advanced while running and stayed fixed while paused. RViz
rendered its grid with OpenGL 4.5. These checks used the earlier Rover-only mount;
the repository-wide change retained the same graphics configuration.

## Fixes and limits

- The container now opens the repository root; docs and Git are no longer host-only.
- The earlier startup ownership hook did not reliably prevent first-launch
  permission failures on teammates’ machines. The cleanup removes the custom
  cache mount and creates the editor directory as `rover` in the image.
- `rosdep update` is explicit, so a DNS outage does not block startup checks.
- AMD64 runtime and native macOS/Windows graphics remain untested.
- No rover behavior or navigation has been validated, and no commits or pushes
  were performed as part of these checks.

Local logs, screenshots, and dependency manifests are in ignored
`Rover/artifacts/`. Recheck graphics with the commands in [setup](../setup.md)
after environment updates.

## Configuration cleanup — November 5, 2026

Container files, editor settings, and formatting rules now have one root-level
location each. The old custom cache volume is no longer mounted; existing
volumes and local files are not deleted.

A fresh ARM64 container passed startup verification, ROS talker/listener,
non-root VS Code directory creation and symlink checks, and X11 display access.
The display script correctly refuses to run inside the container. Colcon build
and test completed with zero packages and tests. Full VS Code UI attachment and
interactive Gazebo controls were not repeated for this cleanup.
