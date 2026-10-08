FROM osrf/ros:jazzy-desktop

# Packages already chosen in the architecture. Installing them now avoids a rebuild for everyone later.
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git gdb clang-format sudo \
    python3-colcon-common-extensions python3-rosdep python3-vcstool \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    ros-jazzy-robot-localization \
    ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-ros-gz \
    ros-jazzy-rosbag2-storage-mcap \
  && rm -rf /var/lib/apt/lists/*

# The base image already has a user named "ubuntu" with UID 1000
RUN echo "ubuntu ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
 && chmod 0440 /etc/sudoers.d/ubuntu

USER ubuntu
RUN echo "source /opt/ros/jazzy/setup.bash" >> /home/ubuntu/.bashrc \
 # Updated to look directly for your nested ROS 2 install folder workspace path
 && echo 'for f in /workspace/*/install/setup.bash; do [ -f "$f" ] && source "$f"; done' >> /home/ubuntu/.bashrc
