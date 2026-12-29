"""Watch how close the arm is to a singularity.

Run this alongside a bring-up that is already publishing joint states, for
instance the one in moveit.launch.py:

    ros2 launch cell_bringup moveit.launch.py
    ros2 launch cell_bringup manipulability.launch.py     # second terminal

Then watch the figures go by:

    ros2 topic echo /manipulability_node/manipulability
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
            Node(
                package="cell_kinematics",
                executable="manipulability_node",
                name="manipulability_node",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                    },
                ],
            ),
        ]
    )
