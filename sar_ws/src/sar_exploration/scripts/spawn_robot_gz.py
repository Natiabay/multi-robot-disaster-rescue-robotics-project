#!/usr/bin/env python3
"""
Script to spawn robot in Gazebo Classic using ROS 2 service
This handles paths with spaces and proper escaping
"""
import subprocess
import sys
import time
import os
import json

def spawn_robot(urdf_path, world_name='disaster_world', robot_name='sar_robot', x=0.0, y=0.0, z=0.1):
    """Spawn robot in Gazebo Classic using ROS 2 service"""
    
    # Wait for Gazebo to be ready and service to be available
    max_wait = 30
    wait_interval = 1
    waited = 0
    service_available = False
    
    while waited < max_wait:
        # Check if service exists
        result = subprocess.run(['ros2', 'service', 'list'], capture_output=True, text=True, timeout=2)
        if '/spawn_entity' in result.stdout or '/gazebo/spawn_urdf_model' in result.stdout:
            service_available = True
            break
        time.sleep(wait_interval)
        waited += wait_interval
        if waited % 5 == 0:
            print(f"Waiting for spawn service... ({waited}s)")
    
    if not service_available:
        print("Warning: Spawn service not found, trying anyway...")
    time.sleep(2)  # Extra wait to ensure service is fully ready
    
    # Convert URDF to absolute path if needed
    if not os.path.isabs(urdf_path):
        urdf_path = os.path.abspath(urdf_path)
    
    # Read URDF content
    try:
        with open(urdf_path, 'r') as f:
            urdf_content = f.read()
    except Exception as e:
        print(f"Error reading URDF: {e}")
        return False
    
    # For Gazebo Classic, try /spawn_entity first, then /gazebo/spawn_urdf_model
    # The service expects: gazebo_msgs/srv/SpawnEntity
    # Format: name: "robot_name" xml: "<urdf_content>" initial_pose: {position: {x, y, z}, orientation: {x, y, z, w}}
    
    # Escape URDF content for ROS 2 service call (YAML format)
    # Replace newlines and escape special characters
    urdf_escaped = urdf_content.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n')
    
    # Try /spawn_entity first (standard Gazebo ROS service)
    service_name = '/spawn_entity'
    service_request = f'name: "{robot_name}" xml: "{urdf_escaped}" initial_pose: {{position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}'
    
    cmd = [
        'ros2', 'service', 'call', service_name, 'gazebo_msgs/srv/SpawnEntity',
        service_request
    ]
    
    print(f"Spawning robot: {robot_name}")
    print(f"URDF path: {urdf_path}")
    print(f"Position: ({x}, {y}, {z})")
    
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
        if result.returncode == 0:
            print(f"Successfully spawned {robot_name}")
            if result.stdout:
                print(f"Service response: {result.stdout}")
            return True
        else:
            print(f"Error spawning robot (exit code {result.returncode})")
            if result.stderr:
                print(f"Error: {result.stderr}")
            if result.stdout:
                print(f"Output: {result.stdout}")
            return False
    except subprocess.TimeoutExpired:
        print("Timeout waiting for spawn service")
        return False
    except Exception as e:
        print(f"Exception spawning robot: {e}")
        return False

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: spawn_robot_gz.py <urdf_path> [world_name] [robot_name] [x] [y] [z]")
        sys.exit(1)
    
    urdf_path = sys.argv[1]
    world_name = sys.argv[2] if len(sys.argv) > 2 else 'disaster_world'
    robot_name = sys.argv[3] if len(sys.argv) > 3 else 'sar_robot'
    x = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
    y = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
    z = float(sys.argv[6]) if len(sys.argv) > 6 else 0.1
    
    success = spawn_robot(urdf_path, world_name, robot_name, x, y, z)
    sys.exit(0 if success else 1)
