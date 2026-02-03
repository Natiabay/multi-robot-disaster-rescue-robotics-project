#!/usr/bin/env python3
"""
Multi-Robot SAR Launch File
Launches two robots with namespaces, Nav2, SLAM, exploration, and victim detection
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, SetEnvironmentVariable, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
import os
import subprocess


def generate_launch_description():
    # Algorithm argument
    algorithm_arg = DeclareLaunchArgument(
        'algorithm',
        default_value='frontier',
        choices=['frontier', 'coverage'],
        description='Exploration algorithm to use'
    )
    algorithm = LaunchConfiguration('algorithm')
    
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='false',
        choices=['true', 'false'],
        description='If true, start Gazebo GUI'
    )
    gui = LaunchConfiguration('gui')
    
    # Get URDF path
    try:
        result = subprocess.run(['ros2', 'pkg', 'prefix', 'sar_robot_description'],
                               capture_output=True, text=True, check=True, timeout=5)
        pkg_path = result.stdout.strip()
        urdf_path = os.path.join(pkg_path, 'share', 'sar_robot_description', 'urdf', 'sar_robot.urdf')
    except:
        urdf_path = '/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_robot_description/urdf/sar_robot.urdf'
    
    # Read URDF
    try:
        with open(urdf_path, 'r') as f:
            robot_desc = f.read()
    except:
        robot_desc = ""
    
    # Get world path
    try:
        result = subprocess.run(['ros2', 'pkg', 'prefix', 'sar_world'],
                               capture_output=True, text=True, check=True, timeout=5)
        pkg_path = result.stdout.strip()
        world_path = os.path.join(pkg_path, 'share', 'sar_world', 'worlds', 'disaster_world.world')
    except:
        world_path = '/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_world/worlds/disaster_world.world'
    
    world_path_abs = os.path.abspath(world_path) if os.path.exists(world_path) else world_path
    
    # Environment
    set_home = SetEnvironmentVariable('HOME', os.environ.get('HOME', '/home/ubuntu'))
    
    # Gazebo
    gazebo_headless = ExecuteProcess(
        cmd=['bash', '-c', 'gazebo "' + world_path_abs + '" -s'],
        condition=IfCondition(PythonExpression(["'", gui, "' == 'false'"])),
        output='screen',
    )
    gazebo_gui = ExecuteProcess(
        cmd=['bash', '-c', 'gazebo "' + world_path_abs + '"'],
        condition=IfCondition(PythonExpression(["'", gui, "' == 'true'"])),
        output='screen',
    )
    
    # Helper function to create robot group
    def create_robot_group(robot_name, x_pos, y_pos):
        namespace = robot_name
        ns_prefix = f'/{namespace}' if namespace else ''
        
        # Robot state publisher
        robot_state_pub = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace=namespace,
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': True,
                'frame_prefix': f'{namespace}/'
            }],
            remappings=[
                ('/tf', f'{ns_prefix}/tf'),
                ('/tf_static', f'{ns_prefix}/tf_static'),
            ]
        )
        
        # Spawn robot
        spawn_robot = TimerAction(
            period=10.0,
            actions=[ExecuteProcess(
                cmd=['python3', 
                     '/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_exploration/scripts/spawn_robot_gz.py',
                     urdf_path, 'disaster_world', f'{namespace}_robot', str(x_pos), str(y_pos), '0.1'],
                output='screen'
            )]
        )
        
        # SLAM
        slam = Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            namespace=namespace,
            parameters=[{
                'use_sim_time': True,
                'odom_frame': f'{namespace}/odom',
                'map_frame': f'{namespace}/map',
                'base_frame': f'{namespace}/base_link',
                'scan_topic': f'{ns_prefix}/scan',
            }],
            remappings=[
                ('/tf', f'{ns_prefix}/tf'),
                ('/tf_static', f'{ns_prefix}/tf_static'),
            ]
        )
        
        # Nav2
        nav2_bringup = Node(
            package='nav2_bringup',
            executable='bringup',
            name='nav2_bringup',
            namespace=namespace,
            parameters=[
                os.path.join(
                    FindPackageShare('sar_nav2').find('sar_nav2'),
                    'config',
                    'nav2_params.yaml'
                ),
                {
                    'use_sim_time': True,
                    'autostart': True,
                    'default_nav_to_pose_bt_xml': os.path.join(
                        FindPackageShare('nav2_bt_navigator'),
                        'behavior_trees',
                        'navigate_to_pose_w_replanning_and_recovery.xml'
                    ),
                }
            ],
            remappings=[
                ('/tf', f'{ns_prefix}/tf'),
                ('/tf_static', f'{ns_prefix}/tf_static'),
            ]
        )
        
        # Nav2 goal bridge
        nav2_bridge = Node(
            package='sar_exploration',
            executable='nav2_goal_bridge.py',
            name='nav2_goal_bridge',
            namespace=namespace,
            parameters=[{
                'robot_namespace': namespace,
                'use_sim_time': True,
            }]
        )
        
        # Exploration algorithm
        explorer_frontier = Node(
            package='sar_exploration',
            executable='frontier_explorer.py',
            name='frontier_explorer',
            namespace=namespace,
            condition=IfCondition(PythonExpression(["'", algorithm, "' == 'frontier'"])),
            parameters=[{
                'robot_namespace': namespace,
                'use_sim_time': True,
            }]
        )
        
        explorer_coverage = Node(
            package='sar_exploration',
            executable='coverage_explorer.py',
            name='coverage_explorer',
            namespace=namespace,
            condition=IfCondition(PythonExpression(["'", algorithm, "' == 'coverage'"])),
            parameters=[{
                'robot_namespace': namespace,
                'use_sim_time': True,
            }]
        )
        
        # Victim detection
        victim_detector = Node(
            package='sar_vision',
            executable='victim_detector.py',
            name='victim_detector',
            namespace=namespace,
            parameters=[{
                'robot_namespace': namespace,
                'use_sim_time': True,
            }]
        )
        
        # Victim localization
        victim_localizer = Node(
            package='sar_vision',
            executable='victim_localizer.py',
            name='victim_localizer',
            namespace=namespace,
            parameters=[{
                'robot_namespace': namespace,
                'use_sim_time': True,
            }]
        )
        
        # Metrics
        metrics = Node(
            package='sar_metrics',
            executable='metrics_logger.py',
            name='metrics_logger',
            namespace=namespace,
            parameters=[{
                'robot_namespace': namespace,
                'algorithm_name': algorithm,
                'use_sim_time': True,
            }]
        )
        
        # Group all nodes for this robot
        return GroupAction([
            PushRosNamespace(namespace),
            robot_state_pub,
            spawn_robot,
            TimerAction(
                period=12.0,
                actions=[slam, nav2_bringup, nav2_bridge, explorer_frontier, explorer_coverage, 
                        victim_detector, victim_localizer, metrics]
            )
        ])
    
    # Create robot groups
    robot1_group = create_robot_group('robot1', 0.0, 0.0)
    robot2_group = create_robot_group('robot2', 1.0, 0.0)
    
    return LaunchDescription([
        algorithm_arg,
        gui_arg,
        set_home,
        gazebo_headless,
        gazebo_gui,
        robot1_group,
        robot2_group,
    ])

