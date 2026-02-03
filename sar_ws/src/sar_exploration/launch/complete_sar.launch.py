#!/usr/bin/env python3
"""
Complete SAR Multi-Robot Launch for Gazebo Classic
Loads disaster world and spawns 2 robots with all sensors
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Arguments
    algorithm_arg = DeclareLaunchArgument(
        'algorithm',
        default_value='frontier',
        description='Exploration algorithm: frontier or coverage'
    )
    
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch Gazebo with GUI'
    )
    
    algorithm = LaunchConfiguration('algorithm')
    gui = LaunchConfiguration('gui')
    
    # Get package paths
    world_pkg = get_package_share_directory('sar_world')
    robot_pkg = get_package_share_directory('sar_robot_description')
    
    world_file = os.path.join(world_pkg, 'worlds', 'disaster_world.world')
    robot1_urdf = os.path.join(robot_pkg, 'urdf', 'sar_robot_robot1.urdf')
    robot2_urdf = os.path.join(robot_pkg, 'urdf', 'sar_robot_robot2.urdf')
    
    # Launch Gazebo with world
    gazebo_server = ExecuteProcess(
        cmd=['gzserver', world_file, '--verbose'],
        output='screen'
    )
    
    gazebo_client = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        condition=IfCondition(gui)
    )
    
    # Spawn Robot 1
    spawn_robot1 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'robot1',
            '-file', robot1_urdf,
            '-x', '-2.0',
            '-y', '-2.0',
            '-z', '0.1',
            '-robot_namespace', 'robot1'
        ],
        output='screen'
    )
    
    # Spawn Robot 2
    spawn_robot2 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'robot2',
            '-file', robot2_urdf,
            '-x', '2.0',
            '-y', '-2.0',
            '-z', '0.1',
            '-robot_namespace', 'robot2'
        ],
        output='screen'
    )
    
    # Robot State Publishers
    robot1_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace='robot1',
        parameters=[{
            'robot_description': open(robot1_urdf).read(),
            'use_sim_time': True
        }],
        output='screen'
    )
    
    robot2_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace='robot2',
        parameters=[{
            'robot_description': open(robot2_urdf).read(),
            'use_sim_time': True
        }],
        output='screen'
    )
    
    # Exploration nodes
    robot1_explorer = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        namespace='robot1',
        parameters=[{
            'robot_namespace': 'robot1',
            'use_sim_time': True
        }],
        output='screen'
    )
    
    robot2_explorer = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        namespace='robot2',
        parameters=[{
            'robot_namespace': 'robot2',
            'use_sim_time': True
        }],
        output='screen'
    )
    
    # Vision nodes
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
    
    # Metrics nodes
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
        gui_arg,
        # Start Gazebo
        gazebo_server,
        gazebo_client,
        # Wait for Gazebo to start, then spawn robots
        TimerAction(
            period=5.0,
            actions=[
                robot1_state_publisher,
                robot2_state_publisher,
                spawn_robot1,
                spawn_robot2
            ]
        ),
        # Wait for robots to spawn, then start nodes
        TimerAction(
            period=15.0,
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
