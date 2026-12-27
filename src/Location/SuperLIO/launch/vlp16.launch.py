"""SuperLIO frontend sensor profile. Run rpgo separately for loop optimization."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    share = FindPackageShare('super_lio_slam')
    return LaunchDescription([
        DeclareLaunchArgument('sensor_config', default_value=PathJoinSubstitution([share, 'config', 'common/vlp16_narrowide.yaml'])),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'lio.launch.py'])),
            launch_arguments={'sensor_config': LaunchConfiguration('sensor_config'), 'rviz': LaunchConfiguration('rviz')}.items()),
    ])
