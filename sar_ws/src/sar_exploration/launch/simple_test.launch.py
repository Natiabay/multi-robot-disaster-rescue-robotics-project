#!/usr/bin/env python3
"""
Simplified Multi-Robot SAR Launch - Direct Execution
Launches Gazebo, two robots with SLAM, Nav2, exploration, and victim detection
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os

def generate_launch_description():
    algorithm_arg = DeclareLaunchArgument(
        'algorithm',
        default_value='frontier',
        description='Exploration algorithm: frontier or coverage'
    )
    
    algorithm = LaunchConfiguration('algorithm')
    
    # Gazebo headless
    gazebo = ExecuteProcess(
        cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )
    
    # Robot 1 nodes
    robot1_explorer = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        namespace='robot1',
        parameters=[{'robot_namespace': 'robot1', 'use_sim_time': True}],
        output='screen'
    )
    
    # Robot 2 nodes  
    robot2_explorer = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        namespace='robot2',
        parameters=[{'robot_namespace': 'robot2', 'use_sim_time': True}],
        output='screen'
    )
    
    return LaunchDescription([
        algorithm_arg,
        gazebo,
        TimerAction(period=5.0, actions=[robot1_explorer, robot2_explorer])
    ])
