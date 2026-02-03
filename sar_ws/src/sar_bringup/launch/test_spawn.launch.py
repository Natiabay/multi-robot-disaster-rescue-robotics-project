#!/usr/bin/env python3
"""
Minimal test launch file to verify robot spawning in Gazebo.
This file ONLY spawns robots without SLAM/Nav2 to isolate spawning issues.

Usage:
  ros2 launch sar_bringup test_spawn.launch.py
"""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    # Get package paths
    world_file = PathJoinSubstitution([
        FindPackageShare("sar_world"), 
        "worlds", 
        "disaster_world.world"
    ])
    
    # Start Gazebo with the disaster world
    gzserver = ExecuteProcess(
        cmd=[
            "gzserver",
            "--verbose",
            world_file,
            "-s", "libgazebo_ros_init.so",
            "-s", "libgazebo_ros_factory.so",
        ],
        output="screen",
    )
    
    gzclient = ExecuteProcess(
        cmd=["gzclient"],
        output="screen",
    )
    
    # Robot 1 - State Publisher
    pkg_share = FindPackageShare("sar_robot_description").find("sar_robot_description")
    urdf_path_1 = os.path.join(pkg_share, "urdf", "sar_robot_robot1.urdf")
    
    with open(urdf_path_1, "r", encoding="utf-8") as f:
        robot1_description = f.read()
    
    robot1_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace="robot1",
        output="screen",
        parameters=[{
            "use_sim_time": True, 
            "robot_description": robot1_description,
            "frame_prefix": "robot1_"
        }],
    )
    
    # Robot 1 - Spawn Entity
    spawn_robot1 = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_robot1",
        output="screen",
        arguments=[
            "-entity", "robot1",
            "-topic", "/robot1/robot_description",
            "-x", "0.0",
            "-y", "0.0",
            "-z", "0.1",
            "-Y", "0.0",
            "-robot_namespace", "/robot1",
        ],
    )
    
    # Robot 2 - State Publisher
    urdf_path_2 = os.path.join(pkg_share, "urdf", "sar_robot_robot2.urdf")
    
    with open(urdf_path_2, "r", encoding="utf-8") as f:
        robot2_description = f.read()
    
    robot2_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace="robot2",
        output="screen",
        parameters=[{
            "use_sim_time": True, 
            "robot_description": robot2_description,
            "frame_prefix": "robot2_"
        }],
    )
    
    # Robot 2 - Spawn Entity
    spawn_robot2 = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_robot2",
        output="screen",
        arguments=[
            "-entity", "robot2",
            "-topic", "/robot2/robot_description",
            "-x", "1.0",
            "-y", "0.0",
            "-z", "0.1",
            "-Y", "0.0",
            "-robot_namespace", "/robot2",
        ],
    )
    
    # Delay robot spawning to ensure Gazebo is fully loaded
    delayed_spawn = TimerAction(
        period=5.0,
        actions=[
            robot1_state_publisher,
            robot2_state_publisher,
            spawn_robot1,
            spawn_robot2,
        ],
    )
    
    return LaunchDescription([
        gzserver,
        gzclient,
        delayed_spawn,
    ])
