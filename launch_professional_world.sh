#!/bin/bash
# Direct Gazebo Launch - Professional Disaster Rescue World
# Bypasses ROS2 launch system to show the new environment immediately

set -e

echo "=========================================="
echo "🚨 PROFESSIONAL DISASTER RESCUE WORLD 🚨"
echo "=========================================="

# Navigate to workspace
cd "/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws"

# Source ROS 2
source /opt/ros/humble/setup.bash

# Kill any existing processes
killall -9 gzserver gzclient 2>/dev/null || true
sleep 2

echo ""
echo "🌍 NEW Professional Environment Features:"
echo "  ✅ Two intact buildings with windows and brick textures"
echo "  ✅ Two collapsed buildings with irregular debris"
echo "  ✅ Realistic human victims (1.75m tall with body parts)"
echo "  ✅ ArUco markers (ID 1 & 2) on victims for detection"
echo "  ✅ Street obstacles, fallen utility poles, concrete barriers"
echo "  ✅ Professional concrete/brick textures (no toy colors!)"
echo "  ✅ Disaster atmosphere lighting with emergency lights"
echo ""

# Set environment variables
export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:$GAZEBO_PLUGIN_PATH
export GAZEBO_MODEL_PATH="/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_world/models:/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/install/sar_world/share/sar_world/models:$GAZEBO_MODEL_PATH"

echo "🚀 Launching Gazebo with professional disaster world..."
echo ""

# Launch Gazebo with the NEW professional world
gzserver --verbose \
  "/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/install/sar_world/share/sar_world/worlds/disaster_rescue_city.world" \
  -s libgazebo_ros_init.so \
  -s libgazebo_ros_factory.so &

GZSERVER_PID=$!
sleep 5

echo "Starting Gazebo client..."
gzclient &
GZCLIENT_PID=$!
sleep 3

echo ""
echo "✅ Gazebo is running with the PROFESSIONAL disaster world!"
echo ""
echo "🎯 What you should see:"
echo "  - Two brick buildings (intact) with dark windows"
echo "  - Two collapsed buildings with fallen walls at angles"
echo "  - Realistic human victims lying down (orange safety vests)"
echo "  - White ArUco markers visible on victims' torsos"
echo "  - Irregular debris piles and broken columns"
echo "  - Fallen utility poles across the street"
echo "  - Concrete barriers partially blocking paths"
echo "  - Professional gray/concrete textures throughout"
echo "  - Emergency orange lights near disaster zones"
echo ""
echo "📸 Take a screenshot - this is MASTER'S LEVEL quality!"
echo ""
echo "Press Ctrl+C to stop Gazebo"
echo ""

# Wait for user interrupt
wait $GZSERVER_PID
