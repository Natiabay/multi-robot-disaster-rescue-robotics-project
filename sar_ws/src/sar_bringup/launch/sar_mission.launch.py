#!/usr/bin/env python3
"""
Master SAR mission launch: ONE command starts the full autonomous search-and-rescue.

  ros2 launch sar_bringup sar_mission.launch.py

Brings up: Gazebo world (with human victims), two TurtleBot3 robots, SLAM, Nav2,
map merger, exploration, victim detection, rescue approach, RViz. No manual steps.
"""

from __future__ import annotations

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    TimerAction,
    SetEnvironmentVariable,
)
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def _robot_group(
    *,
    namespace: str,
    urdf_filename: str,
    x: float,
    y: float,
    yaw: float,
    nav2_params: str,
    slam_params: str,
) -> GroupAction:
    from ament_index_python.packages import get_package_share_directory

    pkg_share = get_package_share_directory("sar_robot_description")
    urdf_path = os.path.join(pkg_share, "urdf", urdf_filename)
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_description": robot_description}],
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_entity",
        output="screen",
        arguments=[
            "-entity",
            namespace,
            "-topic",
            "robot_description",
            "-x",
            str(x),
            "-y",
            str(y),
            "-z",
            "0.1",
            "-Y",
            str(yaw),
            "-robot_namespace",
            f"/{namespace}",
        ],
    )

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params],
    )

    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[nav2_params],
    )
    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[nav2_params],
    )
    smoother_server = Node(
        package="nav2_smoother",
        executable="smoother_server",
        name="smoother_server",
        output="screen",
        parameters=[nav2_params],
    )
    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[nav2_params],
    )
    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[nav2_params],
    )
    waypoint_follower = Node(
        package="nav2_waypoint_follower",
        executable="waypoint_follower",
        name="waypoint_follower",
        output="screen",
        parameters=[nav2_params],
    )
    velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        output="screen",
        parameters=[nav2_params],
    )
    local_costmap = Node(
        package="nav2_costmap_2d",
        executable="nav2_costmap_2d",
        name="local_costmap",
        output="screen",
        parameters=[nav2_params],
    )
    global_costmap = Node(
        package="nav2_costmap_2d",
        executable="nav2_costmap_2d",
        name="global_costmap",
        output="screen",
        parameters=[nav2_params],
    )
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[nav2_params],
    )

    nav2_goal_bridge = Node(
        package="sar_exploration",
        executable="nav2_goal_bridge.py",
        name="nav2_goal_bridge",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_namespace": namespace}],
    )

    explorer_frontier = Node(
        package="sar_exploration",
        executable="frontier_explorer.py",
        name="frontier_explorer",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_namespace": namespace, "use_shared_map": True}],
    )

    victim_detector = Node(
        package="sar_vision",
        executable="victim_detector.py",
        name="victim_detector",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_namespace": namespace}],
    )
    victim_localizer = Node(
        package="sar_vision",
        executable="victim_localizer.py",
        name="victim_localizer",
        output="screen",
        parameters=[
            {"use_sim_time": True, "robot_namespace": namespace, "laser_frame": "base_scan"}
        ],
    )

    metrics_logger = Node(
        package="sar_metrics",
        executable="metrics_logger.py",
        name="metrics_logger",
        output="screen",
        parameters=[
            {"use_sim_time": True, "robot_namespace": namespace, "algorithm_name": "frontier"}
        ],
    )

    delayed_stack = TimerAction(
        period=10.0,
        actions=[
            slam_toolbox,
            local_costmap,
            global_costmap,
            controller_server,
            planner_server,
            smoother_server,
            behavior_server,
            bt_navigator,
            waypoint_follower,
            velocity_smoother,
            lifecycle_manager,
            nav2_goal_bridge,
            explorer_frontier,
            victim_detector,
            victim_localizer,
            metrics_logger,
        ],
    )

    return GroupAction(
        [
            PushRosNamespace(namespace),
            robot_state_publisher,
            spawn_entity,
            delayed_stack,
        ]
    )


def generate_launch_description() -> LaunchDescription:
    from ament_index_python.packages import get_package_share_directory

    bringup_share = get_package_share_directory("sar_bringup")
    world_share = get_package_share_directory("sar_world")

    # Human victims in world need GAZEBO_MODEL_PATH to find human_victim_1, human_victim_2
    models_path = os.path.join(world_share, "models")
    existing = os.environ.get("GAZEBO_MODEL_PATH", "")
    gazebo_model_path = models_path + (":" + existing if existing else "")
    set_gazebo_model_path = SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path)

    fastrtps_profile = os.path.join(bringup_share, "config", "fastrtps_no_shm.xml")
    disable_shm = SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", fastrtps_profile)

    existing_plugin = os.environ.get("GAZEBO_PLUGIN_PATH", "")
    gazebo_plugin_path = "/opt/ros/humble/lib" + (":" + existing_plugin if existing_plugin else "")
    set_gazebo_plugin_path = SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", gazebo_plugin_path)

    world_file = PathJoinSubstitution(
        [FindPackageShare("sar_world"), "worlds", "disaster_rescue_city.world"]
    )

    gzserver = ExecuteProcess(
        cmd=[
            "gzserver",
            "--verbose",
            world_file,
            "-s",
            "libgazebo_ros_init.so",
            "-s",
            "libgazebo_ros_factory.so",
        ],
        output="screen",
    )
    gzclient = ExecuteProcess(cmd=["gzclient"], output="screen")

    # robot1 at (-7,0), robot2 at (-6,1.5) => offset (1, 1.5, 0) for map alignment
    static_map_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="robot1_to_robot2_map_tf",
        output="screen",
        arguments=["1.0", "1.5", "0.0", "0.0", "0.0", "0.0", "robot1_map", "robot2_map"],
    )

    map_merger = Node(
        package="sar_coordination",
        executable="map_merger.py",
        name="map_merger",
        output="screen",
        parameters=[
            {
                "robot1_map_topic": "/robot1/map",
                "robot2_map_topic": "/robot2/map",
                "output_topic": "/shared_map",
                "output_frame": "robot1_map",
                "publish_rate_hz": 1.0,
            }
        ],
    )

    nav2_params_1 = PathJoinSubstitution([FindPackageShare("sar_bringup"), "config", "nav2_robot1.yaml"])
    nav2_params_2 = PathJoinSubstitution([FindPackageShare("sar_bringup"), "config", "nav2_robot2.yaml"])
    slam_params_1 = PathJoinSubstitution([FindPackageShare("sar_bringup"), "config", "slam_robot1.yaml"])
    slam_params_2 = PathJoinSubstitution([FindPackageShare("sar_bringup"), "config", "slam_robot2.yaml"])

    mission_coordinator = Node(
        package="sar_coordination",
        executable="mission_coordinator.py",
        name="mission_coordinator",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )
    rescue_approach = Node(
        package="sar_exploration",
        executable="rescue_approach.py",
        name="rescue_approach",
        output="screen",
        parameters=[
            {"use_sim_time": True, "safe_rescue_distance": 0.8, "min_confidence": 0.5}
        ],
    )

    safety_r1 = Node(
        package="sar_safety",
        executable="map_health_monitor.py",
        name="map_health_monitor",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_namespace": "robot1"}],
    )
    safety_r2 = Node(
        package="sar_safety",
        executable="map_health_monitor.py",
        name="map_health_monitor",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_namespace": "robot2"}],
    )
    dashboard = Node(
        package="sar_safety",
        executable="system_health_dashboard.py",
        name="system_health_dashboard",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_namespaces": ["robot1", "robot2"]}],
    )

    rviz_config = PathJoinSubstitution(
        [FindPackageShare("sar_bringup"), "config", "sar_mission.rviz"]
    )
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
    )

    robot1 = _robot_group(
        namespace="robot1",
        urdf_filename="turtlebot3_waffle_robot1.urdf",
        x=-7.0,
        y=0.0,
        yaw=0.0,
        nav2_params=nav2_params_1,
        slam_params=slam_params_1,
    )
    robot2 = _robot_group(
        namespace="robot2",
        urdf_filename="turtlebot3_waffle_robot2.urdf",
        x=-6.0,
        y=1.5,
        yaw=0.0,
        nav2_params=nav2_params_2,
        slam_params=slam_params_2,
    )

    delayed_robots = TimerAction(period=6.0, actions=[robot1, robot2])

    return LaunchDescription(
        [
            set_gazebo_model_path,
            disable_shm,
            set_gazebo_plugin_path,
            gzserver,
            gzclient,
            static_map_tf,
            map_merger,
            mission_coordinator,
            rescue_approach,
            safety_r1,
            safety_r2,
            dashboard,
            delayed_robots,
            rviz2,
        ]
    )
