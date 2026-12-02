import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Resolve package's directory and file paths
    pkg_dir = get_package_share_directory("zebra_description")
    rviz_config_file = os.path.join(pkg_dir, "config", "display.rviz")

    # Arguments.
    use_sim_time = LaunchConfiguration("use_sim_time", default=True)

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_file],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            rviz_node,
        ]
    )
