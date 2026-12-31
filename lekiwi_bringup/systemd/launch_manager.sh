#!/usr/bin/env bash
# ros2_launch_manager with this robot's config. It has no authentication: anyone who can reach the router can use it.
set -eo pipefail
source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash
source "${WS:-$HOME/ros2_ws}/install/local_setup.bash"
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_LOG_DIR=/dev/shm/ros_log
mkdir -p "$ROS_LOG_DIR"
exec ros2 run ros2_launch_manager manager --ros-args --params-file "$(dirname "$0")/../config/launch_manager.yaml"
