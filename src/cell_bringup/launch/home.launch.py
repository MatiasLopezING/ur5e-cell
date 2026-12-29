"""Send the arm to the cell's home pose.

Run it once the bring-up is up and move_group is answering:

    ros2 launch cell_bringup moveit.launch.py
    ros2 launch cell_bringup home.launch.py     # second terminal

The node exits when it is done: 0 if the arm is home, 1 if planning or
execution failed, 2 if the configured pose is unusable.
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
                executable="home",
                name="home_node",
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
