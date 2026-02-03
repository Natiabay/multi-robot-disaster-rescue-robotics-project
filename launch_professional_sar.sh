#!/bin/bash
# Launch Professional Disaster Rescue SAR System
# Complete rebuild with realistic environment

set -e

echo "=========================================="
echo "🚨 PROFESSIONAL DISASTER RESCUE SYSTEM 🚨"
echo "=========================================="

# Navigate to workspace
cd "/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws"

# Source ROS 2 and workspace
source /opt/ros/humble/setup.bash
source install/setup.bash

# Kill any existing processes
killall -9 gzserver gzclient rviz2 2>/dev/null || true
sleep 2

echo ""
echo "🌍 Environment Features:"
echo "  ✅ Two intact buildings with windows"
echo "  ✅ Two collapsed buildings with irregular debris"
echo "  ✅ Realistic human victims with ArUco markers"
echo "  ✅ Street obstacles and fallen utility poles"
echo "  ✅ Professional concrete textures"
echo "  ✅ Disaster atmosphere lighting"
echo ""

# Set environment variables
export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:$GAZEBO_PLUGIN_PATH
export GAZEBO_MODEL_PATH="/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_world/models:/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/install/sar_world/share/sar_world/models:$GAZEBO_MODEL_PATH"

echo "🚀 Launching complete SAR system..."
echo ""

# Launch the complete system with frontier exploration
ros2 launch sar_bringup sar_system.launch.py \
  algorithm:=frontier \
  gui:=true \
  rviz:=false

echo ""
echo "✅ System launched successfully!"
echo ""
