import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory("haptx_bridge"), "config",
                                  "haptx_bridge.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config,
                              description="parameter file of haptx_bridge"),
        Node(
            package="haptx_bridge",
            executable="haptx_bridge",
            name="haptx_bridge",
            parameters=[LaunchConfiguration("config")],
            output="screen",
        ),
    ])
