# Multi-platform index: linux/amd64 and linux/arm64/v8; reviewed 2026-10-30.
FROM ros:jazzy-ros-base-noble@sha256:8eed0a4669bbf43ee331878a4c39bd8ebddea8e3312a58b4fae8edb14526b617
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
# LiDAR bridge ownership-cycle fix; fail the build if the repository is older.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-desktop ros-jazzy-ros-gz \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    ros-jazzy-rosbag2-storage-mcap clang-format \
    ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-gz-ros2-control ros-jazzy-robot-localization \
    ros-jazzy-xacro ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-demo-nodes-cpp \
    ros-dev-tools build-essential cmake gdb git python3 python3-pip \
    python3-venv python3-pytest python3-pygame python3-yaml bash-completion sudo \
    libgl1-mesa-dri libglx-mesa0 mesa-utils xauth x11-utils \
    && dpkg --compare-versions "$(dpkg-query -W -f='${Version}' ros-jazzy-ros-gz-bridge)" \
       ge 1.0.25 \
    && mkdir -p /usr/local/share/rover \
    && dpkg-query -W -f='${Package}\t${Version}\t${Architecture}\n' \
       | sort > /usr/local/share/rover/dependencies.tsv \
    && rm -rf /var/lib/apt/lists/*
# Point-LIO system dependencies, including requirements omitted upstream.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-pcl-ros ros-jazzy-pcl-conversions libeigen3-dev python3-dev python3-numpy \
    && dpkg-query -W -f='${Package}\t${Version}\t${Architecture}\n' \
       | sort > /usr/local/share/rover/dependencies.tsv \
    && rm -rf /var/lib/apt/lists/*
# Noble may already own UID 1000 as 'ubuntu'; reuse it rather than collide.
RUN if getent passwd 1000 > /dev/null; then \
      old_user=$(getent passwd 1000 | cut -d: -f1); \
      usermod -l rover -d /home/rover -m "$old_user"; \
      old_group=$(getent group 1000 | cut -d: -f1); \
      groupmod -n rover "$old_group"; \
    else groupadd --gid 1000 rover && useradd --uid 1000 --gid 1000 -m -s /bin/bash rover; fi \
    && usermod -s /bin/bash rover \
    && echo 'rover ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/rover \
    && chmod 0440 /etc/sudoers.d/rover
COPY .devcontainer/ros-env.sh /etc/rover/ros-env.sh
RUN echo 'source /etc/rover/ros-env.sh' >> /etc/bash.bashrc \
    && mkdir -p /home/rover/.vscode-server/bin \
    && chown -R rover:rover /home/rover/.vscode-server
ENV ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
USER rover
WORKDIR /workspaces/Payload26_27
CMD ["sleep", "infinity"]
