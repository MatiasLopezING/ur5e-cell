"""Put the cell back where a run starts, so the experiment can be repeated.

Run it between two runs of the sequence, with the bring-up, MoveIt and the
workpiece still up:

    ros2 launch cell_bringup reset.launch.py
    ros2 launch cell_bringup task.launch.py

It hands the workpiece back to the world, opens the jaws, waits for the body
to settle, and then puts it back at the centre `cell.yaml` gives — in Gazebo
and in the planning scene both, so the two cannot drift.

This exists because of what GRASP does. Attaching the workpiece removes it
from the planner's world, which is MoveIt working as designed, and it leaves
a cell that cannot start a second run: LOCATE finds an empty world and
refuses. Before this, repeating a measurement meant restarting five processes,
which in practice meant not repeating it.

`settle_seconds` is the one number worth touching. Gazebo's `set_pose` moves a
body without stopping it, so the cube is given time to land before it is
moved; two seconds is comfortable for a 10 cm drop and can be shortened if the
lift is lower.

Exit codes: 0 the cell is back to its starting state, 1 something could not be
put back, 2 the configuration is unusable.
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
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "world",
                default_value="empty",
                description="Name of the Gazebo world the workpiece lives in.",
            ),
            DeclareLaunchArgument(
                "settle_seconds",
                default_value="2.0",
                description=(
                    "How long to let the workpiece fall and come to rest "
                    "before moving it. A pose can be set; a speed cannot."
                ),
            ),
            Node(
                package="cell_task",
                executable="reset",
                name="reset_node",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "world": ParameterValue(
                            LaunchConfiguration("world"), value_type=str
                        ),
                        "settle_seconds": ParameterValue(
                            LaunchConfiguration("settle_seconds"), value_type=float
                        ),
                    },
                ],
            ),
        ]
    )
