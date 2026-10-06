# Setup guide

The devcontainer in this repo gives everyone the same
Ubuntu 24.04, ROS 2 Jazzy, compilers, and packages.

Repo: https://github.com/UMass-Rocket-Team/Payload26_27.git
You need a GitHub account that has been added to the **UMass-Rocket-Team** organization. If you can't
open the repo in your browser while signed in, ask David to add you before going further.

## How it works
 
The `.devcontainer/` folder in the repo describes the environment. Nothing starts by itself. The VS Code
**Dev Containers** extension reads that folder, has Docker build the environment, starts it with your repo
folder mounted inside, and attaches VS Code to it. Your files stay on your own disk. The container only holds the tools.

## 1. Install

Everyone:
- Git
- VS Code with the **Dev Containers** extension (ms-vscode-remote.remote-containers)
- Docker, and it must be running whenever you open the container


By system:
- **Windows:** install WSL2 with Ubuntu, then Docker Desktop. In Docker Desktop, turn on
  Settings > Resources > WSL integration for your Ubuntu distro. Do all the terminal steps below in the
  Ubuntu terminal, not PowerShell.
- **macOS:** Docker Desktop.
- **Linux:** Docker Engine, and add your user to the `docker` group.

## 2. Set up git (once)
 
Git identity, so your commits have an author:
 
```
git config --global user.name "Your Name"
git config --global user.email "address@example.com"
```
 
Git login, so GitHub knows who you are. Git in WSL is separate from anything on Windows, and GitHub no longer
accepts account passwords, so use the GitHub CLI:

```
# On Ubuntu / WSL:
sudo apt update && sudo apt install gh -y     
# On Mac: 
brew install gh
# then, for both:
gh auth login
```
 
Choose: **GitHub.com**, **HTTPS**, **Yes** to authenticating git, **Login with a web browser**. It shows a
one-time code. Open the link, sign in, and paste the code.
 
If the organization requires SSO, authorize the token for UMass-Rocket-Team on GitHub under
Settings > Applications.


## 3. Get the code and open the container
 
Pick one option.
 
### Option A: clone, then reopen in container
 
Windows users must clone inside the Ubuntu filesystem, in your home folder. Do not use `/mnt/c/` or `C:\`.
Builds are many times slower through the Windows mount.
 
```
cd ~
git clone https://github.com/UMass-Rocket-Team/Payload26_27.git rover
cd rover
code .     
```
 
On Windows, run `code .` from the Ubuntu terminal so VS Code opens through WSL. The bottom-left corner
should say "WSL: Ubuntu". Run `pwd` if unsure. The path should start with `/home/`, not `/mnt/c`.
 
VS Code shows a prompt: **Reopen in Container**. Click it. If it doesn't appear, press F1 and run
**Dev Containers: Reopen in Container**.
 
### Option B: clone straight into a container volume
 
Use this if Option A gives you trouble. You don't need to clone anything first.
 
1. Open VS Code with no folder open.
2. Press F1 and run **Dev Containers: Clone Repository in Container Volume**.
3. Paste the repo URL above and accept the defaults.
VS Code clones the repo into a Docker volume and builds the container. The files are not in a normal folder
on your computer, so you can't browse them in Explorer or Finder. Git and VS Code work as normal.
 
### Either way
 
The first build takes 10 to 20 minutes. Later opens take seconds: open VS Code, choose the repo from
File > Open Recent. Git login is forwarded into the container automatically.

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
