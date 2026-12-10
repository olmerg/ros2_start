#!/bin/bash
set -e

source /opt/ros/${ROS_DISTRO}/setup.bash
mkdir -p "${XDG_RUNTIME_DIR:-/tmp/runtime-root}"
chmod 700 "${XDG_RUNTIME_DIR:-/tmp/runtime-root}"

cd /workspace
rosdep install --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -r -y
colcon build --symlink-install
source /workspace/install/setup.bash

exec sleep infinity
