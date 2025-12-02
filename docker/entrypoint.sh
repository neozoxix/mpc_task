#!/bin/bash
set -e

# Source ROS setup
source /opt/ros/noetic/setup.bash

if [ -f "/opt/steerai_ws/devel/setup.bash" ]; then
    source /opt/steerai_ws/devel/setup.bash
fi

exec "$@"