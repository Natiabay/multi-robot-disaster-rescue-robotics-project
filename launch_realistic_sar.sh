#!/bin/bash
# Launch the upgraded realistic SAR simulation
# This script launches the new collapsed building world with TurtleBot3 robots

set -e

echo "========================================="
echo "Launching Publication-Quality SAR System"
echo "========================================="

# Navigate to workspace
cd "/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws"

# Source ROS 2 and workspace
source /opt/ros/humble/setup.bash
source install/setup.bash

# Kill any existing processes
killall -9 gzserver gzclient rviz2 2>/dev/null || true
sleep 2

echo "Starting Gazebo with collapsed building world..."

# Set environment variables
export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:$GAZEBO_PLUGIN_PATH
export FASTRTPS_DEFAULT_PROFILES_FILE="/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/fastrtps_no_shm.xml"

# Launch Gazebo with the new world
gzserver --verbose \
  "/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/install/sar_world/share/sar_world/worlds/collapsed_building_sar.world" \
  -s libgazebo_ros_init.so \
  -s libgazebo_ros_factory.so &

GZSERVER_PID=$!
sleep 5

echo "Starting Gazebo client..."
gzclient &
GZCLIENT_PID=$!
sleep 3

echo ""
echo "✅ Gazebo is running with the collapsed building world!"
echo ""
echo "You should see:"
echo "  - Realistic collapsed building with broken walls"
echo "  - Fallen concrete slabs and debris piles"
echo "  - Two human victims with white ArUco markers"
echo "  - Grey/concrete textures (no bright colors!)"
echo ""
echo "Next: Spawn TurtleBot3 robots manually or press Ctrl+C to stop"
echo ""
echo "To spawn robots, run in another terminal:"
echo "  ros2 run gazebo_ros spawn_entity.py -entity robot1 -file install/sar_robot_description/share/sar_robot_description/urdf/turtlebot3_waffle_robot1.urdf -x -1 -y -1"
echo ""

# Wait for user interrupt
wait $GZSERVER_PID
