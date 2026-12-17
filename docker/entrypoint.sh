#!/usr/bin/env bash
set -e

# Source base ROS 2 Jazzy environment
source /opt/ros/jazzy/setup.bash

# Overlay workspace install space if already built
if [ -f /ros2_ws/install/setup.bash ]; then
    source /ros2_ws/install/setup.bash
fi

exec "$@"
