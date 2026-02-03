#!/usr/bin/env python3
"""
Working Multi-Robot SAR Launch File
Simplified version that works reliably
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Algorithm argument
    algorithm_arg = DeclareLaunchArgument(
        'algorithm',
        default_value='frontier',
        description='Exploration algorithm: frontier or coverage'
    )
    
    algorithm = LaunchConfiguration('algorithm')
    
    # Gazebo
    gazebo = ExecuteProcess(
        cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )
    
    # Robot 1 - Frontier Explorer
    robot1_explorer = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        namespace='robot1',
        parameters=[{
            'robot_namespace': 'robot1',
            'use_sim_time': True,
            'use_shared_map': False
        }],
        output='screen'
    )
    
    # Robot 2 - Frontier Explorer  
    robot2_explorer = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        namespace='robot2',
        parameters=[{
            'robot_namespace': 'robot2',
            'use_sim_time': True,
            'use_shared_map': False
        }],
        output='screen'
    )
    
    # Robot 1 - Victim Detector
    robot1_vision = Node(
        package='sar_vision',
        executable='victim_detector.py',
        name='victim_detector',
        namespace='robot1',
        parameters=[{
            'robot_namespace': 'robot1',
            'use_sim_time': True
        }],
        output='screen'
    )
    
    # Robot 2 - Victim Detector
    robot2_vision = Node(
        package='sar_vision',
        executable='victim_detector.py',
        name='victim_detector',
        namespace='robot2',
        parameters=[{
            'robot_namespace': 'robot2',
            'use_sim_time': True
        }],
        output='screen'
    )
    
    # Robot 1 - Metrics
    robot1_metrics = Node(
        package='sar_metrics',
        executable='metrics_logger.py',
        name='metrics_logger',
        namespace='robot1',
        parameters=[{
            'robot_namespace': 'robot1',
            'algorithm_name': algorithm,
            'use_sim_time': True
        }],
        output='screen'
    )
    
    # Robot 2 - Metrics
    robot2_metrics = Node(
        package='sar_metrics',
        executable='metrics_logger.py',
        name='metrics_logger',
        namespace='robot2',
        parameters=[{
            'robot_namespace': 'robot2',
            'algorithm_name': algorithm,
            'use_sim_time': True
        }],
        output='screen'
    )
    
    return LaunchDescription([
        algorithm_arg,
        gazebo,
        TimerAction(
            period=10.0,
            actions=[
                robot1_explorer,
                robot2_explorer,
                robot1_vision,
                robot2_vision,
                robot1_metrics,
                robot2_metrics
            ]
        )
    ])
