#!/usr/bin/env python3
"""
Complete two-robot SAR bringup (ROS 2 Humble + Gazebo Classic + Nav2 + SLAM Toolbox).

Single command launch entry point:
  ros2 launch sar_bringup sar_system.launch.py algorithm:=frontier gui:=true rviz:=true

Algorithm switch:
  algorithm:=frontier  -> Algorithm 1 (Wavefront Frontier + Utility-Based Assignment)
  algorithm:=nbv       -> Algorithm 2 (NBV Random Sampling Exploration)

Note:
- This launch intentionally avoids requiring `xacro` at runtime (some WSL installs
  do not have `ros-humble-xacro` installed). It loads pre-generated, per-robot URDFs
  from `sar_robot_description/urdf/`.
"""

from __future__ import annotations

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, TimerAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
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
    algorithm: LaunchConfiguration,
) -> GroupAction:
    # Robot description (TurtleBot3 Waffle Pi URDF)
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

    # Nav2 core nodes (no map_server / AMCL; SLAM provides map->odom TF and /map topic)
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
    # Nav2 Humble packaging differs by installation: some provide `costmap_server`,
    # others provide `nav2_costmap_2d`. We target the latter (present in this environment).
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
        condition=IfCondition(PythonExpression(["'", algorithm, "' == 'frontier'"])),
        parameters=[{"use_sim_time": True, "robot_namespace": namespace}],
    )
    explorer_nbv = Node(
        package="sar_exploration",
        executable="coverage_explorer.py",
        name="nbv_explorer",
        output="screen",
        condition=IfCondition(PythonExpression(["'", algorithm, "' == 'nbv'"])),
        parameters=[{"use_sim_time": True, "robot_namespace": namespace}],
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
        parameters=[{"use_sim_time": True, "robot_namespace": namespace, "laser_frame": "base_scan"}],
    )

    metrics_logger = Node(
        package="sar_metrics",
        executable="metrics_logger.py",
        name="metrics_logger",
        output="screen",
        parameters=[{"use_sim_time": True, "robot_namespace": namespace, "algorithm_name": algorithm}],
    )

    # Delay Nav2/SLAM startup until Gazebo spawn is complete
    delayed_stack = TimerAction(
        period=8.0,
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
            explorer_nbv,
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
    algorithm_arg = DeclareLaunchArgument(
        "algorithm",
        default_value="frontier",
        choices=["frontier", "nbv"],
        description="Exploration algorithm: frontier (Alg1) or nbv (Alg2)",
    )
    gui_arg = DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"], description="Gazebo GUI")
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"], description="RViz2")

    algorithm = LaunchConfiguration("algorithm")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")

    # WSL / FastDDS stability: disable shared-memory transport for all processes started by this launch.
    from ament_index_python.packages import get_package_share_directory
    bringup_share = get_package_share_directory("sar_bringup")
    fastrtps_profile = os.path.join(bringup_share, "config", "fastrtps_no_shm.xml")
    disable_shm = SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", fastrtps_profile)

    # Gazebo must be able to locate gazebo_ros plugins (diff_drive, camera, factory, init).
    # Many WSL setups have GAZEBO_PLUGIN_PATH unset even after sourcing ROS.
    existing_gazebo_plugin_path = os.environ.get("GAZEBO_PLUGIN_PATH", "")
    gazebo_plugin_path = "/opt/ros/humble/lib"
    if existing_gazebo_plugin_path:
        gazebo_plugin_path = gazebo_plugin_path + ":" + existing_gazebo_plugin_path
    set_gazebo_plugin_path = SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", gazebo_plugin_path)

    # Default: disaster_rescue_city (two collapsed + two intact buildings, human victims) for >95% integration
    world_file = PathJoinSubstitution([FindPackageShare("sar_world"), "worlds", "disaster_rescue_city.world"])

    # Gazebo Classic: always run gzserver; run gzclient only if gui:=true.
    # Gazebo ROS initialization requires both init + factory plugins.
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
    gzclient = ExecuteProcess(
        cmd=["gzclient"],
        output="screen",
        condition=IfCondition(PythonExpression(["'", gui, "' == 'true'"])),
    )

    # Static map-frame alignment for shared exploration map.
    # Spawn: robot1 at (-7, 0), robot2 at (-6, 0) — far from collapse zones; offset = 1m in x.
    static_map_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="robot1_to_robot2_map_tf",
        output="screen",
        arguments=["1.0", "0.0", "0.0", "0.0", "0.0", "0.0", "robot1_map", "robot2_map"],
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

    # Safety/compliance layer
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

    snapshot = Node(
        package="sar_safety",
        executable="run_config_snapshot.py",
        name="run_config_snapshot",
        output="screen",
        parameters=[
            {
                "output_dir": "results",
                "algorithm": algorithm,
                "nav2_robot1_yaml": nav2_params_1,
                "nav2_robot2_yaml": nav2_params_2,
                "slam_robot1_yaml": slam_params_1,
                "slam_robot2_yaml": slam_params_2,
            }
        ],
    )

    # TurtleBot3 Waffle (research-grade); spawn far from collapse so exploration is required
    robot1 = _robot_group(
        namespace="robot1",
        urdf_filename="turtlebot3_waffle_robot1.urdf",
        x=-7.0,
        y=0.0,
        yaw=0.0,
        nav2_params=nav2_params_1,
        slam_params=slam_params_1,
        algorithm=algorithm,
    )
    robot2 = _robot_group(
        namespace="robot2",
        urdf_filename="turtlebot3_waffle_robot2.urdf",
        x=-6.0,
        y=0.0,
        yaw=0.0,
        nav2_params=nav2_params_2,
        slam_params=slam_params_2,
        algorithm=algorithm,
    )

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
        parameters=[{"use_sim_time": True, "safe_rescue_distance": 0.8, "min_confidence": 0.5}],
    )
    rviz_config = PathJoinSubstitution([FindPackageShare("sar_bringup"), "config", "sar_default.rviz"])
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(PythonExpression(["'", rviz, "' == 'true'"])),
    )

    # Delay robot/node startup to allow Gazebo to fully initialize
    spawn_robots_and_nodes = TimerAction(
        period=5.0,
        actions=[
            robot1,
            robot2,
            map_merger,
            mission_coordinator,
            rescue_approach,
            safety_r1,
            safety_r2,
            dashboard,
            snapshot,
            rviz2,
        ],
    )

    return LaunchDescription(
        [
            algorithm_arg,
            gui_arg,
            rviz_arg,
            disable_shm,
            set_gazebo_plugin_path,
            gzserver,
            gzclient,
            static_map_tf,
            spawn_robots_and_nodes,
        ]
    )

