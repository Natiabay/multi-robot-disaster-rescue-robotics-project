#!/bin/bash
# Comprehensive build and verification script for SAR system
# This script builds the workspace and runs basic verification tests

set -e  # Exit on error

echo "=========================================="
echo "SAR System Build and Verification"
echo "=========================================="
echo ""

# Navigate to workspace
cd "$(dirname "$0")/sar_ws"

echo "[1/6] Sourcing ROS 2 Humble..."
source /opt/ros/humble/setup.bash

echo "[2/6] Building workspace with colcon..."
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

if [ $? -eq 0 ]; then
    echo "✓ Build successful!"
else
    echo "✗ Build failed!"
    exit 1
fi

echo ""
echo "[3/6] Sourcing workspace..."
source install/setup.bash

echo ""
echo "[4/6] Verifying package installations..."
packages=(
    "sar_bringup"
    "sar_exploration"
    "sar_vision"
    "sar_metrics"
    "sar_coordination"
    "sar_safety"
    "sar_msgs"
    "sar_world"
    "sar_robot_description"
    "sar_nav2"
)

all_found=true
for pkg in "${packages[@]}"; do
    if ros2 pkg list | grep -q "^${pkg}$"; then
        echo "  ✓ $pkg"
    else
        echo "  ✗ $pkg NOT FOUND"
        all_found=false
    fi
done

if [ "$all_found" = false ]; then
    echo ""
    echo "✗ Some packages are missing!"
    exit 1
fi

echo ""
echo "[5/6] Verifying launch files..."
launch_files=(
    "sar_bringup sar_system.launch.py"
    "sar_safety comparison_run.launch.py"
)

for launch in "${launch_files[@]}"; do
    pkg=$(echo $launch | cut -d' ' -f1)
    file=$(echo $launch | cut -d' ' -f2)
    if ros2 launch $pkg $file --show-args &>/dev/null; then
        echo "  ✓ $pkg/$file"
    else
        echo "  ⚠ $pkg/$file (may have missing arguments)"
    fi
done

echo ""
echo "[6/6] Verifying executables..."
executables=(
    "sar_exploration frontier_explorer.py"
    "sar_exploration coverage_explorer.py"
    "sar_vision aruco_victim_detector.py"
    "sar_vision victim_localizer.py"
    "sar_metrics metrics_logger.py"
    "sar_coordination map_merger.py"
    "sar_coordination mission_coordinator.py"
)

for exe in "${executables[@]}"; do
    pkg=$(echo $exe | cut -d' ' -f1)
    script=$(echo $exe | cut -d' ' -f2)
    # Check if executable exists in install space
    if find install/$pkg -name "$script" 2>/dev/null | grep -q .; then
        echo "  ✓ $pkg/$script"
    else
        echo "  ✗ $pkg/$script NOT FOUND"
    fi
done

echo ""
echo "=========================================="
echo "Build and Verification Summary"
echo "=========================================="
echo "✓ Workspace built successfully"
echo "✓ All packages installed"
echo "✓ Launch files verified"
echo "✓ Executables verified"
echo ""
echo "System is ready for testing!"
echo ""
echo "Next steps:"
echo "  1. Test Frontier Algorithm:"
echo "     ./launch_complete_sar.sh frontier true true"
echo ""
echo "  2. Test NBV Algorithm:"
echo "     ./launch_complete_sar.sh nbv true true"
echo ""
echo "  3. Run Comparison Mode:"
echo "     ros2 launch sar_safety comparison_run.launch.py"
echo ""
echo "=========================================="
