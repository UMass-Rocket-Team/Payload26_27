#!/bin/bash
# Inside the Jazzy container, from Rover/. One stage per invocation.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=219 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1
[[ $1 =~ ^wheel-demo-[a-zA-Z0-9_-]+$ ]]
p="$PWD/artifacts/navigation/$1"
export D_GOAL_ENTRY_PREFIX="$p/entry-install"
test "$(df --output=avail -k . | tail -1)" -gt 190000
if [[ $2 == build ]]; then
  mkdir "$p"
  touch "$p/COLCON_IGNORE"
  colcon --log-base "$p/build-log" build --base-paths src --packages-select rover_navigation \
    --executor sequential --build-base "$p/build" --install-base "$p/install" \
    --cmake-args -DBUILD_TESTING=OFF >"$p/build.log" 2>&1
  cp -a tests/motor_response/observer "$p/observer"
  patch -d "$p/observer" -p0 < tests/navigation/wheel_demo/sensorless.patch
  cmake -S "$p/observer" -B "$p/observer-build" >"$p/observer.log" 2>&1
  cmake --build "$p/observer-build" >>"$p/observer.log" 2>&1
  cmake -S tests/navigation/goal_entry -B "$p/entry-build" \
    -DCMAKE_INSTALL_PREFIX="$D_GOAL_ENTRY_PREFIX" -DBUILD_TESTING=ON >"$p/entry-build.log" 2>&1
  cmake --build "$p/entry-build" --target install >>"$p/entry-build.log" 2>&1
fi
source "$p/install/local_setup.bash"
export AMENT_PREFIX_PATH="$D_GOAL_ENTRY_PREFIX:$AMENT_PREFIX_PATH"
if [[ $2 == build ]]; then
  "$p/entry-build/test_goal_entry" | tee "$p/entry-tests.log"
  PYTHONPATH="tests/navigation:$PYTHONPATH" python3 -B -c 'from goal_entry_trial import prepare_parameters, prefix; prepare_parameters(prefix().parent)'
  exit
fi
if [[ $2 == test ]]; then
  python3 -B -m pytest -q tests/navigation/test_{reference,reference_ros,route,route_ros,tracking,authority,authority_ros,selector_clock_wait,disarmed_teardown,feedback_window,wheel_demo}.py | tee "$p/regression.log"
  python3 -B tests/navigation/run_wheel_demo.py "$p" pin
  exit
fi
python3 -B tests/navigation/run_wheel_demo.py "$p" "$2"
