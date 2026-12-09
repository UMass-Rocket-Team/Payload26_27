# Configuration and troubleshooting

Start with [setup](../setup.md) or [everyday commands](devcontainer_quickstart.md).
This page is for understanding the files and fixing problems.

## Where things belong

| Path | Purpose |
| --- | --- |
| `.devcontainer/devcontainer.json` | Opens and mounts the entire repository; configures display access and editor extensions |
| `.devcontainer/Dockerfile` | Installs the team's dependencies |
| `.devcontainer/ros-env.sh` | Loads ROS Jazzy and the built Rover workspace in terminals |
| `.vscode/` | Shared build, test, and debug settings; build/test tasks use `Rover/` |
| `Rover/src/` | ROS package definitions and `cpp/` / `python/` implementation folders |
| `Rover/launch/` | Startup launches grouped by component |
| `Rover/config/` | Settings grouped by component |
| `Rover/tests/` | Tests grouped by component |
| `Rover/build/`, `Rover/install/`, `Rover/log/` | Generated build outputs, ignored by Git |
| `Rover/scripts/` | Startup helpers and `environment/`, `checks/`, and component subfolders |
| `docs/` | Shared instructions, editable inside the container |

The host checkout is mounted at `/workspaces/Payload26_27`. Source edits survive
rebuilds. VS Code server files live in the development user’s home directory,
created with the correct ownership in the image. There is no custom shared
editor-cache volume; extensions may reinstall after a rebuild. No credentials
are baked into the image.

## Common problems

| Problem | What to do |
| --- | --- |
| VS Code asks where to create container config | Cancel. Open `Payload26_27/`, not `Rover/`, and reopen in container. |
| Docker unavailable | Run `docker version` in an Ubuntu host terminal and check Docker is running. |
| Dependency missing | Update the Dockerfile, rebuild, and run the verification script. |
| Newly built ROS package not found | From `Rover/`, run `source install/setup.bash`. |
| VS Code cache permission error on an older container | Save work, pull the latest configuration, then use **Rebuild Container** to apply the new mount layout. Do not change repository ownership. |
| RViz says the `map` frame is missing | Expected when no node is publishing that frame. |

## Gazebo cannot open a window

From the **Ubuntu desktop host terminal**:

```bash
cd ~/Payload26_27
bash Rover/scripts/environment/prepare_display.sh
code .
```

This script runs on the host automatically; do not run it inside the container.
Reopen in container. This refreshes the private display cookie after a desktop
login change. Do not commit `.devcontainer/.runtime/` or use `xhost +`.

If the window opens but rendering fails, run `glxinfo -B` inside the container
and check the Gazebo terminal output. The default is Mesa software rendering
(llvmpipe) with Ogre 1, which can be slower than hardware graphics.

## Git login

Inside the container, `git status` should work from the repository root. To test
remote read access without pushing:

```bash
git ls-remote origin HEAD
```

If authentication fails, check your approved PAT's repository access, or configure
a supported credential helper on the host and reopen through VS Code. If GitHub
CLI is installed on the host, `gh auth login` and `gh auth setup-git` can configure
HTTPS login. A successful remote read does not prove write access; pushing also
requires permission to write to the repository.

If a commit asks for your identity, set `git config user.name "Your Name"` and
`git config user.email "you@example.com"` from this repository. These settings
identify the author; they are not your GitHub login.

## Storage and rebuilds

Use **Reopen in Container** for daily work and **Rebuild Container** after changing
configuration. Rebuilds may leave older image layers and caches behind. Docker
images often share layers, so their displayed sizes cannot simply be added.

Inspect storage from the **host**:

```bash
df -h .
docker system df
```

Review unused images/containers before deleting anything. Do not blindly prune
volumes: they can contain useful data. Building without cache is for deliberate
dependency updates or troubleshooting, not routine startup.

## Less common maintenance

- **Source dependencies:** from `Rover/`, run `rosdep update --rosdistro jazzy`
  before resolving dependencies. It needs network access and is intentionally
  not part of startup. External repositories belong in `Rover/rover.repos` and
  can be imported after `mkdir -p src/external`, using `vcs import src/external < rover.repos`.
  Point-LIO also requires the reviewed patch stack before building; follow the
  [localization dependency instructions](../../Rover/config/localization/README.md).
  Restrict colcon discovery with `--base-paths src` when local forensic overlays
  exist under `Rover/artifacts/`.
- **ROS networking:** default domain is `42`, with localhost discovery. For
  intentional LAN testing, set `ROS_DOMAIN_ID` and
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` on the host before starting VS Code and
  recreating the container. Peers need matching domains and network access.
- **Reproducibility:** the base image is pinned, but APT dependencies come from
  live repositories. Each build records versions in
  `/usr/local/share/rover/dependencies.tsv`. For a future team release, test both
  architectures, publish a versioned GHCR image, and pin its digest in the root
  container config. Do not include credentials in the image.

[Validation results](validation.md) distinguish tested behavior from remaining limits.
