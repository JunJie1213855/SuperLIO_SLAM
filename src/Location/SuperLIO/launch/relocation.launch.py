"""Motion-compensated local LIO -> coarse registration / GICP -> world-map tracking."""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _relocation_node(context):
    share=Path(FindPackageShare('super_lio_slam').perform(context))
    runtime=share/'config'/'runtime_library_dirs.txt'
    if not runtime.is_file():
        raise RuntimeError('Missing runtime library configuration; rebuild super_lio_slam')
    directories=[line.strip() for line in runtime.read_text().splitlines() if line.strip()]
    if not directories or any(not Path(path).is_dir() for path in directories):
        raise RuntimeError('Build-time libraries moved; rebuild super_lio_slam')
    inherited=context.environment.get('LD_LIBRARY_PATH','').split(os.pathsep)
    library_path=os.pathsep.join(dict.fromkeys(path for path in [*directories,*inherited] if path))
    overrides={'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}
    map_path=LaunchConfiguration('map_path').perform(context)
    if map_path:
        overrides['relocation.map_path']=map_path
    session=LaunchConfiguration('reference_session').perform(context)
    if session:
        overrides['relocation.reference_session']=session
    mode=LaunchConfiguration('downsample_mode').perform(context)
    if mode:
        overrides['lio.downsample.mode']=mode
    coarse=LaunchConfiguration('coarse_registration_method').perform(context)
    if coarse:
        overrides['coarse_registration_method']=coarse
    init_mode=LaunchConfiguration('imu_initialization_mode').perform(context)
    if init_mode:
        overrides['relocation.imu_initialization_mode']=init_mode
    window_size=LaunchConfiguration('window_size').perform(context)
    if window_size:
        try:
            frames=int(window_size)
        except ValueError as error:
            raise ValueError('window_size must be an integer frame count, for example window_size:=5') from error
        if not 1 <= frames <= 1000:
            raise ValueError('window_size must be between 1 and 1000 frames')
        overrides['window_size']=frames
    return [Node(package='super_lio_slam',executable='relocation_node',name='relocation_node',namespace='',
                 output='screen',parameters=[LaunchConfiguration('sensor_config'),
                 LaunchConfiguration('relocation_config'),overrides],additional_env={
                     'LD_LIBRARY_PATH':library_path,
                     'SUPERLIO_WARN_MISSING_TIME':context.environment.get('SUPERLIO_WARN_MISSING_TIME','0')},
                 arguments=['--ros-args','--log-level',LaunchConfiguration('log_level')],
                 sigterm_timeout='120',sigkill_timeout='120')]


def generate_launch_description():
    share=FindPackageShare('super_lio_slam')
    config=lambda name: PathJoinSubstitution([share,'config',name])
    return LaunchDescription([
        DeclareLaunchArgument('sensor_config',default_value=config('common/robosense_airy.yaml')),
        DeclareLaunchArgument('downsample_mode',default_value='',choices=['','fixed','adaptive'],
                              description='LIO sampling; empty uses sensor YAML (default fixed)'),
        DeclareLaunchArgument('relocation_config',default_value=config('relocation/relocation.yaml')),
        DeclareLaunchArgument('window_size',default_value='',
                              description='Recent tracked scan count in the fixed local frame; empty uses YAML'),
        DeclareLaunchArgument('imu_initialization_mode',default_value='',choices=['','stationary','imu_orientation','dynamic'],
                              description='Empty uses YAML; default startup uses sensor_msgs/Imu orientation'),
        DeclareLaunchArgument('coarse_registration_method',default_value='',choices=['','kiss_matcher'],
                              description='Coarse alignment method; empty uses relocation YAML'),
        DeclareLaunchArgument('map_path',default_value='',description='Absolute reference PCD path; empty uses YAML'),
        DeclareLaunchArgument('reference_session',default_value='',
                              description='RPGO Session matched to the PCD; empty uses YAML or the sibling session/'),
        DeclareLaunchArgument('use_sim_time',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('rviz',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('rviz_config',default_value=PathJoinSubstitution([share,'rviz','relocation.rviz'])),
        DeclareLaunchArgument('log_level',default_value='info'),
        DeclareLaunchArgument('rviz_log_level',default_value='warn'),
        OpaqueFunction(function=_relocation_node),
        Node(package='rviz2',executable='rviz2',name='super_lio_slam_rviz',namespace='',output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d',LaunchConfiguration('rviz_config'),'--ros-args','--log-level',LaunchConfiguration('rviz_log_level')],
             parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}]),
    ])
