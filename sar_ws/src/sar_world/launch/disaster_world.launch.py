from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # Get world file
    pkg_share = FindPackageShare(package='sar_world').find('sar_world')
    world_file = os.path.join(pkg_share, 'worlds', 'disaster_world.world')
    
    # Gazebo
    gazebo = ExecuteProcess(
        cmd=['gazebo', '--verbose', world_file, '-s', 'libgazebo_ros_factory.so'],
        output='screen'
    )
    
    return LaunchDescription([
        gazebo,
    ])



