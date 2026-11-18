import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory("lidar_filter")
    default_config = os.path.join(package_dir, "config", "virtual_walls.yaml")

    config_file = DeclareLaunchArgument(
        "config_file",
        default_value=default_config,
        description="virtual_wall_filter parameter file",
    )
    walls_path = DeclareLaunchArgument(
        "walls_path",
        description="Path to the <map>.walls.yaml file made with virtual_wall_editor",
    )

    node = Node(
        package="lidar_filter",
        executable="virtual_wall_filter",
        name="virtual_wall_filter",
        parameters=[
            LaunchConfiguration("config_file"),
            {"walls_path": LaunchConfiguration("walls_path")},
        ],
        output="screen",
    )
    return LaunchDescription([config_file, walls_path, node])
