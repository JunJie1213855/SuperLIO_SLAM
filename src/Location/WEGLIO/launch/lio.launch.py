"""Start only the WEG-LIO frontend (no keyframe or loop implementation)."""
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
    return [Node(package='weg_lio', executable='weg_lio_node', name='weg_lio_node', namespace='',
                 output='screen', parameters=[LaunchConfiguration('sensor_config'), overrides],
                 arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')])]

def generate_launch_description():
    share = FindPackageShare('weg_lio')
    return LaunchDescription([
        DeclareLaunchArgument('sensor_config', default_value=PathJoinSubstitution([share, 'config', 'common/robosense_airy.yaml'])),
        DeclareLaunchArgument('downsample_mode', default_value='', choices=['', 'fixed', 'adaptive']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([share, 'rviz', 'lio.rviz'])),
        OpaqueFunction(function=_lio_node),
        Node(package='rviz2', executable='rviz2', name='weg_lio_rviz', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
