#!/bin/bash
# Test minimal robot spawning without SLAM/Nav2
# This is for debugging robot spawning issues

cd "$(dirname "$0")/sar_ws"

# Source ROS 2 Humble
source /opt/ros/humble/setup.bash

# Source workspace
source install/setup.bash

echo "=========================================="
echo "Testing Minimal Robot Spawning"
echo "=========================================="
echo "This will only spawn robots in Gazebo"
echo "No SLAM, Nav2, or exploration nodes"
echo "=========================================="

ros2 launch sar_bringup test_spawn.launch.py
