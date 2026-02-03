# PowerShell script to launch SAR system in WSL
# This assumes you have WSL with ROS 2 Humble installed

param(
    [string]$Algorithm = "frontier",
    [string]$Gui = "true",
    [string]$Rviz = "true"
)

Write-Host "=========================================="
Write-Host "Launching Multi-Robot SAR System in WSL"
Write-Host "=========================================="
Write-Host "Algorithm: $Algorithm"
Write-Host "Gazebo GUI: $Gui"
Write-Host "RViz: $Rviz"
Write-Host "=========================================="

# Convert Windows path to WSL path
$wslPath = wsl wslpath "'C:\Users\HP\Desktop\Robotics Project Lab\sar_ws'"

# Launch in WSL
wsl bash -c "cd $wslPath && source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch sar_bringup sar_system.launch.py algorithm:=$Algorithm gui:=$Gui rviz:=$Rviz"
