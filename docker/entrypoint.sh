#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO="${ROS_DISTRO:-humble}"

mkdir -p /ros2_ws/src /ros2_ws/build /ros2_ws/install /ros2_ws/log

if [[ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

if [[ -f "/ros2_ws/install/setup.bash" ]]; then
  source "/ros2_ws/install/setup.bash"
fi

exec "$@"
