#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
: "${DISPLAY:?DISPLAY must point to the Ubuntu desktop}"
: "${XAUTHORITY:?XAUTHORITY must point to the mounted display cookie}"
[[ -r "$XAUTHORITY" ]] || { echo 'Display cookie is unreadable; rerun prepare_display.sh on host.' >&2; exit 1; }
export QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}
xdpyinfo >/dev/null
case "${1:-gazebo}" in
    gazebo)
        glxinfo -B
        echo 'MANUAL CHECK: visible ground and shapes; orbit/pan/zoom; Play/Pause advances/stops simulation time.'
        echo 'Closing the window does not automatically certify these checks.'
        exec gz sim -v 4 shapes.sdf --render-engine "${GZ_RENDER_ENGINE:-ogre}"
        ;;
    rviz) exec rviz2 ;;
    *) echo "Usage: $0 [gazebo|rviz]" >&2; exit 2 ;;
esac
