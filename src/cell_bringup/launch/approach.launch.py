"""Bring the tool to a stop above the workpiece.

Run it once the bring-up is up and the arm has homed. The scene builder comes
first, because this node no longer puts the workpiece in the planning scene
itself. It checks that the workpiece is there and refuses if it is not.

    ros2 launch cell_bringup moveit.launch.py
    ros2 run cell_task scene_builder                      # owns the scene
    ros2 launch cell_bringup manipulability.launch.py     # so the pose is checked
    ros2 launch cell_bringup home.launch.py
    ros2 launch cell_bringup approach.launch.py

The node exits when it is done: 0 if the tool is above the workpiece in a
configuration fit to descend from, 1 if the planning scene lacks the workpiece
or the move failed, 2 if the configured grasp is unusable, 3 if the arm
arrived in a poor configuration.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config_file = PathJoinSubstitution(
        [FindPackageShare("cell_bringup"), "config", "cell.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Follow the simulation clock. Set false against real hardware.",
            ),
            DeclareLaunchArgument(
                "velocity_scaling",
                default_value="0.3",
                description="Fraction of each joint's maximum speed, in (0, 1].",
            ),
            Node(
                package="cell_task",
                executable="approach",
                name="approach_node",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "velocity_scaling": ParameterValue(
                            LaunchConfiguration("velocity_scaling"), value_type=float
                        ),
                    },
                ],
            ),
        ]
    )
