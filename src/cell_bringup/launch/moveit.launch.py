"""Milestone 3: the whole cell, with MoveIt 2 planning.

Wraps `ur_simulation_gz`, which brings up Gazebo, ros2_control and MoveIt
together. Everything this file adds is a default and a single entry point of
our own, so that the rest of the project never names a third-party launch
file directly.

    ros2 launch cell_bringup moveit.launch.py
    ros2 launch cell_bringup moveit.launch.py gazebo_gui:=false

The second form leaves RViz up but drops the Gazebo window, which is what you
want while iterating: the physics still runs, and one less renderer fights for
the GPU.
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
            description="Start RViz with the MoveIt motion planning panel.",
        ),
        DeclareLaunchArgument(
            "gazebo_gui",
            default_value="true",
            description="Start the Gazebo window. Set false for headless runs.",
        ),
    ]

    cell = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_simulation_gz"),
                    "launch",
                    "ur_sim_moveit.launch.py",
                ]
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "launch_rviz": launch_rviz,
            "gazebo_gui": gazebo_gui,
        }.items(),
    )

    return LaunchDescription(declared_arguments + [cell])
