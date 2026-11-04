# ROS setup files do not support nounset; callers should source before set -u.
source /opt/ros/jazzy/setup.bash
if [ -f /workspaces/Payload26_27/Rover/install/setup.bash ]; then
    source /workspaces/Payload26_27/Rover/install/setup.bash
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
