import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("kiss_matcher_ros")
    return LaunchDescription([
        DeclareLaunchArgument("base_dir", default_value=os.path.join(os.getcwd(), "example-data")),
        Node(package="kiss_matcher_ros", executable="registration_visualizer",
             name="registration_visualizer",
             parameters=[os.path.join(share, "config", "params.yaml"),
                         {"base_dir": LaunchConfiguration("base_dir")}], output="screen"),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "kiss_matcher_reg.rviz")], output="screen"),
    ])
