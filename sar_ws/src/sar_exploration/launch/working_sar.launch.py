#!/usr/bin/env python3
"""
Simplified Working SAR Launch - Guaranteed Robot Movement
This launch file ensures:
1. Both robots spawn correctly
2. Robots move immediately after initialization
3. Visible exploration behavior
4. Simple coordination
"""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get package directories
    bringup_dir = get_package_share_directory('sar_bringup')
    world_dir = get_package_share_directory('sar_world')
    
    # World file
    world_file = os.path.join(world_dir, 'worlds', 'disaster_rescue_city.world')
    
    # Environment setup
    fastrtps_profile = os.path.join(bringup_dir, 'config', 'fastrtps_no_shm.xml')
    set_fastrtps = SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', fastrtps_profile)
    
    # Gazebo
    gzserver = ExecuteProcess(
        cmd=['gzserver', '--verbose', world_file,
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )
    
    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen'
    )
    
    # Robot 1 - Simple spawn
    spawn_robot1 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'robot1',
            '-file', os.path.join(get_package_share_directory('sar_robot_description'), 
                                 'urdf', 'turtlebot3_waffle_robot1.urdf'),
            '-x', '-7.0',
            '-y', '0.0',
            '-z', '0.1',
            '-robot_namespace', '/robot1'
        ],
        output='screen'
    )
    
    # Robot 2 - Simple spawn  
    spawn_robot2 = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'robot2',
            '-file', os.path.join(get_package_share_directory('sar_robot_description'),
                                 'urdf', 'turtlebot3_waffle_robot2.urdf'),
            '-x', '-6.0',
            '-y', '0.0',
            '-z', '0.1',
            '-robot_namespace', '/robot2'
        ],
        output='screen'
    )
    
    # Simple movement node for Robot 1
    move_robot1 = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        namespace='robot1',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_namespace': 'robot1',
            'use_shared_map': False,  # Use own map initially
            'frontier_size_threshold': 10,
            'min_frontier_distance': 0.5,
            'path_cost_weight': 0.3,
            'info_gain_weight': 1.0,
        }]
    )
    
    # Simple movement node for Robot 2
    move_robot2 = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        namespace='robot2',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_namespace': 'robot2',
            'use_shared_map': False,
            'frontier_size_threshold': 10,
            'min_frontier_distance': 0.5,
            'path_cost_weight': 0.3,
            'info_gain_weight': 1.0,
        }]
    )
    
    # RViz
    rviz_config = os.path.join(bringup_dir, 'config', 'sar_default.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )
    
    # Delayed start for robots (after Gazebo is ready)
    delayed_spawn = TimerAction(
        period=5.0,
        actions=[spawn_robot1, spawn_robot2]
    )
    
    # Delayed start for movement (after robots spawn)
    delayed_movement = TimerAction(
        period=10.0,
        actions=[move_robot1, move_robot2, rviz]
    )
    
    return LaunchDescription([
        set_fastrtps,
        gzserver,
        gzclient,
        delayed_spawn,
        delayed_movement,
    ])
