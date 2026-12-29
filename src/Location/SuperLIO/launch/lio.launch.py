"""Start only the SuperLIO frontend (no keyframe or loop implementation)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def _lio_node(context):
    overrides = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    mode = LaunchConfiguration('downsample_mode').perform(context)
    if mode:
        overrides['lio.downsample.mode'] = mode
    return [Node(package='super_lio_slam', executable='super_lio_node', name='super_lio_node', namespace='',
                 output='screen', parameters=[LaunchConfiguration('sensor_config'), overrides],
                 arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')])]

def generate_launch_description():
    share = FindPackageShare('super_lio_slam')
    return LaunchDescription([
        DeclareLaunchArgument('sensor_config', default_value=PathJoinSubstitution([share, 'config', 'common/robosense_airy.yaml'])),
        DeclareLaunchArgument('downsample_mode', default_value='', choices=['', 'fixed', 'adaptive']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([share, 'rviz', 'lio.rviz'])),
        OpaqueFunction(function=_lio_node),
        Node(package='rviz2', executable='rviz2', name='super_lio_rviz', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
