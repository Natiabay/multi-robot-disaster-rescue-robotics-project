#!/usr/bin/env python3
"""
COMPLETE Working SAR System
- 2 Robots with SLAM
- 2 Robots with Nav2
- Automatic victim search
- Guaranteed movement
"""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, SetEnvironmentVariable, GroupAction
from launch_ros.actions import Node, PushRosNamespace
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def robot_nodes(namespace, urdf_file, x, y):
    """Create all nodes for one robot"""
    
    # Read URDF
    pkg_share = get_package_share_directory("sar_robot_description")
    urdf_path = os.path.join(pkg_share, "urdf", urdf_file)
    with open(urdf_path, "r") as f:
        robot_description = f.read()
    
    # Robot state publisher
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"use_sim_time": True, "robot_description": robot_description}],
        output="screen"
    )
    
    # Spawn in Gazebo
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity", namespace,
            "-topic", "robot_description",
            "-x", str(x), "-y", str(y), "-z", "0.1",
            "-robot_namespace", f"/{namespace}"
        ],
        output="screen"
    )
    
    # SLAM Toolbox
    slam_params = PathJoinSubstitution([
        FindPackageShare("sar_bringup"), "config", f"slam_{namespace}.yaml"
    ])
    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        parameters=[slam_params],
        output="screen"
    )
    
    # Nav2 - Simplified (just controller and planner)
    nav2_params = PathJoinSubstitution([
        FindPackageShare("sar_bringup"), "config", f"nav2_{namespace}.yaml"
    ])
    
    controller = Node(
        package="nav2_controller",
        executable="controller_server",
        parameters=[nav2_params],
        output="screen"
    )
    
    planner = Node(
        package="nav2_planner",
        executable="planner_server",
        parameters=[nav2_params],
        output="screen"
    )
    
    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        parameters=[nav2_params],
        output="screen"
    )
    
    lifecycle_mgr = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        parameters=[nav2_params],
        output="screen"
    )
    
    # Exploration
    explorer = Node(
        package="sar_exploration",
        executable="frontier_explorer.py",
        parameters=[{
            "use_sim_time": True,
            "robot_namespace": namespace,
            "use_shared_map": False,
            "frontier_size_threshold": 5,
            "min_frontier_distance": 0.3,
        }],
        output="screen"
    )
    
    # Vision
    detector = Node(
        package="sar_vision",
        executable="victim_detector.py",
        parameters=[{
            "use_sim_time": True,
            "robot_namespace": namespace,
        }],
        output="screen"
    )
    
    # Delayed stack (wait for spawn)
    delayed = TimerAction(
        period=3.0,
        actions=[slam, controller, planner, bt_navigator, lifecycle_mgr, explorer, detector]
    )
    
    return GroupAction([
        PushRosNamespace(namespace),
        robot_state_pub,
        spawn,
        delayed
    ])


def generate_launch_description():
    # Environment
    bringup_dir = get_package_share_directory('sar_bringup')
    fastrtps_profile = os.path.join(bringup_dir, 'config', 'fastrtps_no_shm.xml')
    set_fastrtps = SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', fastrtps_profile)
    
    # World
    world_file = PathJoinSubstitution([
        FindPackageShare("sar_world"), "worlds", "disaster_rescue_city.world"
    ])
    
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
    
    # Robots
    robot1 = robot_nodes("robot1", "turtlebot3_waffle_robot1.urdf", -7.0, 0.0)
    robot2 = robot_nodes("robot2", "turtlebot3_waffle_robot2.urdf", -6.0, 0.0)
    
    # RViz
    rviz_config = PathJoinSubstitution([
        FindPackageShare("sar_bringup"), "config", "sar_default.rviz"
    ])
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        output="screen"
    )
    
    # Delayed robots (after Gazebo ready)
    delayed_robots = TimerAction(
        period=5.0,
        actions=[robot1, robot2, rviz]
    )
    
    return LaunchDescription([
        set_fastrtps,
        gzserver,
        gzclient,
        delayed_robots,
    ])
