#!/bin/bash
# Launch the complete SAR system with proper robot spawning
# This uses the correct sar_system.launch.py file

cd "$(dirname "$0")/sar_ws"

# Source ROS 2 Humble
source /opt/ros/humble/setup.bash

# Source workspace
source install/setup.bash

# Launch the complete SAR system
# Algorithm options: frontier (default) or nbv
# GUI: true (default) or false
# RViz: true (default) or false

echo "=========================================="
echo "Launching Multi-Robot SAR System"
echo "=========================================="
echo "Algorithm: ${1:-frontier}"
echo "Gazebo GUI: ${2:-true}"
echo "RViz: ${3:-true}"
echo "=========================================="

ros2 launch sar_bringup sar_system.launch.py \
    algorithm:=${1:-frontier} \
    gui:=${2:-true} \
    rviz:=${3:-true}
