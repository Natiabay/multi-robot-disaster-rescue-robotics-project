from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import os
import subprocess


def generate_launch_description():
    # Algorithm argument
    algorithm_arg = DeclareLaunchArgument(
        'algorithm',
        default_value='frontier',
        choices=['frontier', 'coverage'],
        description='Exploration algorithm'
    )
    algorithm = LaunchConfiguration('algorithm')

    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='false',
        choices=['true', 'false'],
        description='If true, start Gazebo GUI (requires WSLg/X11). If false, run headless server (-s).'
    )
    gui = LaunchConfiguration('gui')
    
    # Get URDF path
    try:
        result = subprocess.run(['ros2', 'pkg', 'prefix', 'sar_robot_description'],
                               capture_output=True, text=True, check=True, timeout=5)
        pkg_path = result.stdout.strip()
        urdf_path = os.path.join(pkg_path, 'share', 'sar_robot_description', 'urdf', 'sar_robot.urdf')
        if not os.path.exists(urdf_path):
            urdf_path = os.path.join(pkg_path, 'share', 'sar_robot_description', 'urdf', 'sar_robot.urdf.xacro')
    except:
        urdf_path = '/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_robot_description/urdf/sar_robot.urdf'
    
    # Read URDF
    try:
        with open(urdf_path, 'r') as f:
            robot_desc = f.read()
    except:
        robot_desc = ""
    
    # Get world path
    # For Gazebo Classic, we need .world file, not .sdf
    try:
        result = subprocess.run(['ros2', 'pkg', 'prefix', 'sar_world'],
                               capture_output=True, text=True, check=True, timeout=5)
        pkg_path = result.stdout.strip()
        # Use .world file for Gazebo Classic
        world_path = os.path.join(pkg_path, 'share', 'sar_world', 'worlds', 'disaster_world.world')
        if not os.path.exists(world_path):
            # Fallback to source directory
            world_path = '/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_world/worlds/disaster_world.world'
    except:
        world_path = '/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_world/worlds/disaster_world.world'
    
    # Environment fixes:
    # - Don't wipe the environment (doing env={...} overrides HOME and breaks gz logging).
    # - Ensure HOME exists for gz sim.
    set_home = SetEnvironmentVariable('HOME', os.environ.get('HOME', '/home/ubuntu'))

    # Gazebo Classic (not Harmonic):
    # - Headless: gazebo <world> -s
    # - GUI:      gazebo <world>     (needs WSLg / X server)
    # Ensure world_path is properly quoted for paths with spaces
    # Use os.path.abspath to resolve symlinks and get absolute path
    world_path_abs = os.path.abspath(world_path) if os.path.exists(world_path) else world_path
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
    
    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }],
        output='screen'
    )
    
    # Spawn robot after delay using Python script (handles paths with spaces better)
    spawn_robot_script = os.path.join(
        os.path.dirname(__file__).replace('launch', 'scripts'),
        'spawn_robot_gz.py'
    )
    # Fallback to absolute path if relative doesn't work
    if not os.path.exists(spawn_robot_script):
        spawn_robot_script = '/mnt/c/Users/HP/Desktop/Robotics Project Lab/sar_ws/src/sar_exploration/scripts/spawn_robot_gz.py'
    
    # Wait longer for Gazebo to fully start and services to be available
    spawn_robot = TimerAction(
        period=10.0,
        actions=[ExecuteProcess(
            cmd=['python3', spawn_robot_script, urdf_path, 'disaster_world', 'sar_robot', '0.0', '0.0', '0.1'],
            output='screen'
        )]
    )
    
    # SLAM
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        parameters=[{
            'use_sim_time': True,
            'odom_frame': 'odom',
            'map_frame': 'map',
            'base_frame': 'base_link',
        }],
        output='screen'
    )
    
    # Exploration - Frontier
    explorer_frontier = Node(
        package='sar_exploration',
        executable='frontier_explorer.py',
        condition=IfCondition(PythonExpression(["'", algorithm, "' == 'frontier'"])),
        parameters=[{
            'robot_namespace': '',
            'use_sim_time': True,
        }],
        output='screen'
    )
    
    # Exploration - Coverage
    explorer_coverage = Node(
        package='sar_exploration',
        executable='coverage_explorer.py',
        condition=IfCondition(PythonExpression(["'", algorithm, "' == 'coverage'"])),
        parameters=[{
            'robot_namespace': '',
            'use_sim_time': True,
        }],
        output='screen'
    )
    
    # Victim detection
    victim_detector = Node(
        package='sar_vision',
        executable='victim_detector.py',
        parameters=[{
            'robot_namespace': '',
            'use_sim_time': True,
        }],
        output='screen'
    )
    
    # Victim localization
    victim_localizer = Node(
        package='sar_vision',
        executable='victim_localizer.py',
        parameters=[{
            'robot_namespace': '',
            'use_sim_time': True,
        }],
        output='screen'
    )
    
    # Metrics
    metrics = Node(
        package='sar_metrics',
        executable='metrics_logger.py',
        parameters=[{
            'robot_namespace': '',
            'algorithm_name': algorithm,
            'use_sim_time': True,
        }],
        output='screen'
    )
    
    # Start nodes after Gazebo is ready
    delayed_nodes = TimerAction(
        period=8.0,
        actions=[slam, explorer_frontier, explorer_coverage, victim_detector, victim_localizer, metrics]
    )
    
    return LaunchDescription([
        algorithm_arg,
        gui_arg,
        set_home,
        gazebo_headless,
        gazebo_gui,
        robot_state_publisher,
        spawn_robot,
        delayed_nodes,
    ])

