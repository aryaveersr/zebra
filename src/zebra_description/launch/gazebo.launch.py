import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Resolve package's directory and file paths
    pkg_dir = get_package_share_directory("zebra_description")
    xacro_file = os.path.join(pkg_dir, "urdf", "zebra.xacro")
    ros_gz_bridge_config = os.path.join(pkg_dir, "config", "ros_gz_bridge_gazebo.yaml")
    world_file = os.path.join(pkg_dir, "worlds", "empty.sdf")

    # Arguments.
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": xacro.process(xacro_file),
                "use_sim_time": use_sim_time,
            }
        ],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"]
            )
        ),
        launch_arguments={"gz_args": f"-r -v 3 {world_file}"}.items(),
    )

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": ros_gz_bridge_config}],
        output="screen",
    )

    robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            *["-topic", "/robot_description"],
            *["-name", "zebra"],
            *["-allow_renaming", "false"],  # prevents "_1" duplicate
            *["-x", "0.0", "-y", "0.0", "-z", "0.32", "-Y", "0.0"],
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    swerve_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["swerve_controller"],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            gazebo,
            robot,
            ros_gz_bridge,
            robot_state_publisher,
            joint_state_broadcaster_spawner,
            swerve_controller_spawner,
        ]
    )
