from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # Arguments
    robot_namespace_arg = DeclareLaunchArgument(
        'robot_namespace',
        default_value='',
        description='Namespace for the robot'
    )
    
    x_pos_arg = DeclareLaunchArgument(
        'x_pos',
        default_value='0.0',
        description='Initial X position'
    )
    
    y_pos_arg = DeclareLaunchArgument(
        'y_pos',
        default_value='0.0',
        description='Initial Y position'
    )
    
    robot_namespace = LaunchConfiguration('robot_namespace')
    x_pos = LaunchConfiguration('x_pos')
    y_pos = LaunchConfiguration('y_pos')
    
    # Get URDF file
    pkg_share = FindPackageShare(package='sar_robot_description').find('sar_robot_description')
    urdf_file = os.path.join(pkg_share, 'urdf', 'sar_robot.urdf.xacro')
    
    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace=robot_namespace,
        parameters=[{
            'robot_description': open(urdf_file, 'r').read(),
            'use_sim_time': True,
            'frame_prefix': f'{robot_namespace}/' if robot_namespace.perform(None) else ''
        }],
        remappings=[
            ('/tf', f'/{robot_namespace}/tf' if robot_namespace.perform(None) else '/tf'),
            ('/tf_static', f'/{robot_namespace}/tf_static' if robot_namespace.perform(None) else '/tf_static'),
        ]
    )
    
    # Spawn robot in Gazebo
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'sar_robot' if not robot_namespace.perform(None) else f'sar_robot_{robot_namespace.perform(None)}',
            '-topic', f'/{robot_namespace}/robot_description' if robot_namespace.perform(None) else '/robot_description',
            '-x', x_pos,
            '-y', y_pos,
            '-z', '0.1',
            '-robot_namespace', robot_namespace
        ],
        output='screen'
    )
    
    return LaunchDescription([
        robot_namespace_arg,
        x_pos_arg,
        y_pos_arg,
        robot_state_publisher,
        spawn_entity,
    ])



