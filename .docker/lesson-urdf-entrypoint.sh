#!/bin/bash
set -e

source /opt/ros/${ROS_DISTRO}/setup.bash
mkdir -p "${XDG_RUNTIME_DIR:-/tmp/runtime-root}"
chmod 700 "${XDG_RUNTIME_DIR:-/tmp/runtime-root}"

cd /workspace
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -r -y
rm -rf build install log
colcon build --symlink-install
source /workspace/install/setup.bash

if [ "$#" -gt 0 ]; then
  exec "$@"
fi

exec ros2 launch lesson_urdf view_robot_launch.py
