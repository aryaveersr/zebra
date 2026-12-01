import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Resolve package's directory and file paths
    pkg_dir = get_package_share_directory("zebra_description")
    xacro_file = os.path.join(pkg_dir, "urdf", "zebra.xacro")
    rviz_config_file = os.path.join(pkg_dir, "config", "display.rviz")

    # Launch argument to show or hide the GUI for the Joint State Publisher.
    # Selects between `joint_state_publisher_gui` and `joint_state_publisher`.
    gui_arg = DeclareLaunchArgument(name="gui", default_value="True")
    gui_value = LaunchConfiguration("gui")

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{"robot_description": xacro.process(xacro_file)}],
    )

    joint_state_publisher_node = Node(
        condition=UnlessCondition(gui_value),
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
    )

    joint_state_publisher_gui_node = Node(
        condition=IfCondition(gui_value),
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_file],
        output="screen",
    )

    return LaunchDescription(
        [
            gui_arg,
            robot_state_publisher_node,
            joint_state_publisher_node,
            joint_state_publisher_gui_node,
            rviz_node,
        ]
    )
