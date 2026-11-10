#!/usr/bin/env bash
# Run inside the development container. ROS launch manages child processes.
set -eo pipefail
if [[ $# -ne 0 ]]; then
    echo 'Usage: bash Rover/scripts/start_rover.sh' >&2
    exit 2
fi
if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo 'ROS Jazzy is unavailable. Run this script inside the development container.' >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
set -u

: "${DISPLAY:?DISPLAY must point to the Ubuntu desktop}"
: "${XAUTHORITY:?XAUTHORITY must point to the mounted display cookie}"
if [[ ! -r "$XAUTHORITY" ]]; then
    echo 'Display cookie is unreadable; rerun prepare_display.sh on the host.' >&2
    exit 1
fi
xdpyinfo >/dev/null
export QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"

rover_scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec ros2 launch "$rover_scripts_dir/../launch/simulation/view_rover.launch.py"
