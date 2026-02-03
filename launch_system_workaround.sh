#!/bin/bash
# Simplified SAR Launch - Uses new professional world
# Workaround for package discovery issue

set -e

echo "=========================================="
echo "🚨 LAUNCHING PROFESSIONAL SAR SYSTEM 🚨"
echo "=========================================="

cd "/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws"

# Source ROS 2
source /opt/ros/humble/setup.bash

# Source workspace packages individually to ensure all are loaded
for pkg_dir in install/*/; do
    if [ -f "${pkg_dir}setup.bash" ]; then
        source "${pkg_dir}setup.bash"
    fi
done

# Kill existing processes
killall -9 gzserver gzclient rviz2 2>/dev/null || true
sleep 2

echo ""
echo "✅ Professional Environment Loaded:"
echo "   - Realistic human victims with ArUco markers"
echo "   - Collapsed buildings with irregular debris"
echo "   - Navigation obstacles and fallen structures"
echo ""

# Set environment variables
export GAZEBO_PLUGIN_PATH=/opt/ros/humble/lib:$GAZEBO_PLUGIN_PATH
export GAZEBO_MODEL_PATH="/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_world/models:/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/install/sar_world/share/sar_world/models:$GAZEBO_MODEL_PATH"
export FASTRTPS_DEFAULT_PROFILES_FILE="/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/install/sar_bringup/share/sar_bringup/config/fastrtps_no_shm.xml"

echo "🚀 Launching system..."
echo ""

# Try to launch the complete system
ros2 launch sar_bringup sar_system.launch.py \
  algorithm:=frontier \
  gui:=true \
  rviz:=false 2>&1 | tee /tmp/sar_launch.log

echo ""
echo "Launch completed. Check /tmp/sar_launch.log for details."
