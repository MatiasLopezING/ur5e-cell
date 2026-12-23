"""Milestone 1: the UR5e standing in RViz, nothing else running.

This is the thinnest possible wrapper over the official `ur_description`
launch file. It exists so that the cell always has one entry point of its
own, and so you have somewhere to add things later.

    ros2 launch cell_bringup view_robot.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    ur_type = LaunchConfiguration("ur_type")

    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e",
            description="UR model to display: ur3, ur3e, ur5, ur5e, ur10, ur10e, ur16e, ur20, ur30.",
        ),
    ]

    view_ur = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_description"), "launch", "view_ur.launch.py"]
            )
        ),
        launch_arguments={"ur_type": ur_type}.items(),
    )

    return LaunchDescription(declared_arguments + [view_ur])
