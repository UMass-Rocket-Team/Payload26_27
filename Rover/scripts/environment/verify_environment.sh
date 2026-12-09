#!/usr/bin/env bash
set -eo pipefail
failures=0
check() {
    local name=$1; shift
    if "$@"; then printf 'PASS %s\n' "$name"; else
        printf 'FAIL %s\n' "$name" >&2; failures=$((failures + 1))
    fi
}
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
else
    echo 'FAIL ROS Jazzy setup missing; run this inside the development container.' >&2
    exit 1
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
set -u
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
uname -m
cat /etc/os-release
check 'Ubuntu 24.04' bash -c 'source /etc/os-release; [[ "$ID" == ubuntu && "$VERSION_ID" == 24.04 ]]'
check 'supported architecture' bash -c '[[ $(uname -m) == aarch64 || $(uname -m) == x86_64 ]]'
echo "ROS_DISTRO=$ROS_DISTRO ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
check 'ROS Jazzy' test "$ROS_DISTRO" = jazzy
check 'ROS CLI' ros2 --help
check 'Gazebo Harmonic (Sim 8)' bash -c 'gz sim --version | tee /dev/stderr | grep -Eq "version 8\."'
check 'colcon' colcon --help
for tool in git gcc g++ cmake gdb clang-format python3 rosdep vcs; do check "$tool" command -v "$tool"; done
packages=$(ros2 pkg list)
for package in desktop ros_gz ros_gz_bridge ros_gz_sim ros2_control ros2_controllers \
    controller_manager diff_drive_controller gz_ros2_control robot_localization \
    xacro robot_state_publisher joint_state_publisher teleop_twist_keyboard \
    rviz2 tf2 tf2_ros tf2_tools demo_nodes_cpp navigation2 nav2_bringup rosbag2_storage_mcap \
    pcl_ros pcl_conversions; do
    check "ROS package $package" grep -Fxq "$package" <<< "$packages"
done
check 'non-root development user' test "$(id -u)" -ne 0
writable() {
    local tmp
    [[ -d "$1" ]] && tmp=$(mktemp "$1/.rover-write-test.XXXXXX") && rm -- "$tmp"
}
for directory in "$root" "$root/src" "$root/models" "$root/worlds"; do
    check "writable $directory" writable "$directory"
done
# Unique topic avoids false positives from other developers' talkers on host DDS.
logs=$(mktemp -d)
talker_pid=
cleanup() {
    if [[ -n "$talker_pid" ]]; then kill "$talker_pid" 2>/dev/null || true; wait "$talker_pid" 2>/dev/null || true; fi
    rm -rf -- "$logs"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
topic="/rover_environment_check_${UID}_$$_${RANDOM}"
/opt/ros/jazzy/lib/demo_nodes_cpp/talker --ros-args -r "chatter:=$topic" > "$logs/talker" 2>&1 &
talker_pid=$!
set +e
timeout --signal=INT --kill-after=3 12 /opt/ros/jazzy/lib/demo_nodes_cpp/listener \
    --ros-args -r "chatter:=$topic" > "$logs/listener" 2>&1
listener_status=$?
set -e
if [[ $listener_status == 124 ]] && kill -0 "$talker_pid" 2>/dev/null \
    && grep -q 'I heard:.*Hello World' "$logs/listener"; then
    echo 'PASS ROS talker/listener communications'
else
    echo 'FAIL ROS talker/listener communications' >&2
    cat "$logs/talker" "$logs/listener"
    failures=$((failures + 1))
fi
echo "Required check failures: $failures"
echo 'GUI validation is separate: bash Rover/scripts/checks/test_gazebo.sh, then bash Rover/scripts/checks/test_gazebo.sh rviz.'
(( failures == 0 ))
