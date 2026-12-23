"""Milestone 2: the UR5e in Gazebo, driven by ros2_control.

Wraps `ur_simulation_gz`, which already wires gz_ros2_control to the UR
description and starts a joint trajectory controller. Everything this file
adds is a default: the robot model, and whether the heavy GUIs come up.

    ros2 launch cell_bringup sim_gazebo.launch.py
    ros2 launch cell_bringup sim_gazebo.launch.py gazebo_gui:=false launch_rviz:=false

The second form is the one the test harness uses later: no windows, no
rendering, so it can run on a CI machine that has no screen.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    ur_type = LaunchConfiguration("ur_type")
    launch_rviz = LaunchConfiguration("launch_rviz")
    gazebo_gui = LaunchConfiguration("gazebo_gui")

    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e",
            description="UR model to simulate.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Start RViz alongside the simulation.",
        ),
        DeclareLaunchArgument(
            "gazebo_gui",
            default_value="true",
            description="Start the Gazebo window. Set false for headless runs.",
        ),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_simulation_gz"),
                    "launch",
                    "ur_sim_control.launch.py",
                ]
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "launch_rviz": launch_rviz,
            "gazebo_gui": gazebo_gui,
        }.items(),
    )

    return LaunchDescription(declared_arguments + [sim])
