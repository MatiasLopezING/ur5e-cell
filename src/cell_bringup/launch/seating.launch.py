"""Measure where the part sits between the jaws, while the arm holds it.

Run it with the bring-up and the simulation up, after a run that has stopped
holding the part:

    ros2 launch cell_bringup task.launch.py stop_after:=LIFT
    ros2 launch cell_bringup seating.launch.py label:=A1

It prints three lines: the tool in the world, which is the arm's motion; the
part in the world, which is what every measurement so far recorded; and the
part in the tool's frame, which is the seating, with the motion divided out.
That third line is the one the benchmark compares, because the first two cannot
be told apart inside a single world coordinate.

This exists as a launch file rather than a bare `ros2 run` for one reason:
`cell.yaml` is where the cell says that the tool is `grasp_link` and not the
bare flange. Run without it, the node would measure against the flange and say
so in its output, but it would still have measured the wrong thing.

`label` goes into every line, so a measurement can be found again in a log.

Exit codes: 0 a measurement was taken, 1 one of the two readings could not be
had, 2 the configuration is unusable.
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
                "label",
                default_value="",
                description=(
                    "Free text put in every line, so one run's measurement "
                    "can be found again in a log."
                ),
            ),
            DeclareLaunchArgument(
                "tf_seconds",
                default_value="15.0",
                description=(
                    "How long to wait for TF to offer the tool frame. A buffer "
                    "that has just started has not heard the chain yet: being "
                    "handed the latched /tf_static took five seconds when this "
                    "was measured, so the wait has threefold margin over that."
                ),
            ),
            Node(
                package="cell_task",
                executable="seating",
                name="seating_node",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "label": ParameterValue(
                            LaunchConfiguration("label"), value_type=str
                        ),
                        "tf_seconds": ParameterValue(
                            LaunchConfiguration("tf_seconds"), value_type=float
                        ),
                    },
                ],
            ),
        ]
    )
