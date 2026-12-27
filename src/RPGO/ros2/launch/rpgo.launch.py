"""Run the generic RPGO backend on an existing LIO's standard topics."""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _backend(context):
    share = Path(FindPackageShare('rpgo').perform(context))
    runtime = share / 'config' / 'loop_runtime_library_dirs.txt'
    directories = [line.strip() for line in runtime.read_text().splitlines() if line.strip()]
    inherited = context.environment.get('LD_LIBRARY_PATH', '').split(os.pathsep)
    path = os.pathsep.join(dict.fromkeys(p for p in [*directories, *inherited] if p))
    overrides = {}
    for name, kind in [('use_sim_time', bool), ('registration_algorithm', str), ('registration_device', str),
                       ('registration_num_threads', int), ('registration_voxel_resolution_m', float),
                       ('descriptor', str), ('session_dir', str), ('timing_dir', str), ('enable_loop_closing', bool),
                       ('coarse_registration_method', str), ('graph_solver', str), ('pcm_odom_threshold', float), ('pcm_lc_threshold', float),
                       ('graph_odom_covariance_mode', str), ('input_mode', str), ('cloud_topic', str), ('odom_topic', str),
                       ('cloud_coordinates', str), ('map_frame_id', str), ('odom_frame_id', str),
                       ('body_frame_id', str), ('sensor_frame_id', str), ('save_map_path', str),
                       ('save_map_voxel_size', float), ('save_map_on_shutdown', bool)]:
        if LaunchConfiguration(name).perform(context):
            overrides[name] = ParameterValue(LaunchConfiguration(name), value_type=kind)
    parameters = [LaunchConfiguration('backend_config'), LaunchConfiguration('registration_config'),
                  LaunchConfiguration('adapter_config')]
    descriptor_config = LaunchConfiguration('descriptor_config').perform(context)
    if descriptor_config:
        descriptor_path = Path(descriptor_config).expanduser().resolve()
        if not descriptor_path.is_file():
            raise ValueError(f'Descriptor config does not exist: {descriptor_path}')
        parameters.append(str(descriptor_path))
    parameters.append(overrides)
    log_level = LaunchConfiguration('log_level').perform(context)
    if log_level.rpartition(':=')[2].strip().lower() == 'debug':
        log_level = 'info'
    return [Node(package='rpgo', executable='rpgo_backend_node', name='loop_backend_node',
                 output='screen', namespace='', additional_env={'LD_LIBRARY_PATH': path},
                 parameters=parameters,
                 arguments=['--ros-args', '--log-level', log_level],
                 sigterm_timeout='120', sigkill_timeout='120')]


def generate_launch_description():
    share = FindPackageShare('rpgo')
    config = lambda name: PathJoinSubstitution([share, 'config', name])
    args = [DeclareLaunchArgument('backend_config', default_value=config('backend/slam.yaml')),
            DeclareLaunchArgument('registration_config', default_value=config('registration/loop_indoor_gicp.yaml')),
            DeclareLaunchArgument('adapter_config', default_value=config('adapter/default.yaml')),
            DeclareLaunchArgument('descriptor_config', default_value='',
                                 description='Descriptor YAML; empty preserves legacy backend YAML/defaults'),
            DeclareLaunchArgument('log_level', default_value='info', description='ROS log level (minimum: info)'),
            DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false'])]
    for name in ['descriptor', 'session_dir', 'timing_dir', 'enable_loop_closing', 'coarse_registration_method', 'graph_solver', 'pcm_odom_threshold', 'pcm_lc_threshold', 'registration_algorithm', 'registration_device', 'registration_num_threads',
                 'registration_voxel_resolution_m', 'graph_odom_covariance_mode', 'input_mode', 'cloud_topic', 'odom_topic',
                 'cloud_coordinates', 'map_frame_id', 'odom_frame_id', 'body_frame_id', 'sensor_frame_id',
                 'save_map_path', 'save_map_voxel_size', 'save_map_on_shutdown']:
        args.append(DeclareLaunchArgument(name, default_value='', description='Empty uses YAML'))
    args.extend([
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([share, 'rviz', 'slam.rviz'])),
    ])
    return LaunchDescription([*args, OpaqueFunction(function=_backend),
        Node(package='rviz2', executable='rviz2', name='rpgo_rviz', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}])])
