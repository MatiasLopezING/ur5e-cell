"""Run the pick-and-place sequence end to end.

This replaces running home, approach and descent by hand, one terminal each.
It drives the same code: the goal messages come from the same builders and go
through the same shared base, so a step behaves identically whether it runs
alone or inside the sequence.

    ros2 launch cell_bringup task.launch.py
    ros2 launch cell_bringup task.launch.py stop_after:=DESCEND

The whole cycle runs by default: home, locate, approach, descend, grasp, lift,
transfer, release, retreat. The sequence stops at `stop_after`, or at the first
step that is not implemented, and says which it was. Stopping for that reason
is not a failure and exits 0.

Two of the steps are worth knowing about before watching it. The lift is the
first motion planned with the workpiece attached to the arm rather than sitting
in the world, so it is the first that can fail because of what is being carried
rather than where the arm is. The release lowers the part onto the place before
it opens: letting go from the transfer height would drop it the whole approach
height, and a part that bounces is not a part that was placed.

The cycle ends where it began, at the home pose, so the arm is ready for
another run. The workpiece is not: it is at the place now, so a second run
needs `reset.launch.py` first.

Before this, the bring-up and the workpiece have to be up:

    ros2 launch cell_bringup cell_gazebo.launch.py
    ros2 launch cell_moveit_config cell_moveit.launch.py
    ros2 launch cell_bringup workpiece.launch.py
    ros2 run cell_task scene_builder
    ros2 launch cell_bringup manipulability.launch.py

Exit codes: 0 the sequence reached where it was asked to, or stopped at a step
that does not exist yet; 1 a step failed, with the reason logged; 2 the
configuration is unusable.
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
                "stop_after",
                default_value="RETREAT",
                description=(
                    "Stop after this step and report success. One of HOME, "
                    "LOCATE, APPROACH, DESCEND, GRASP, LIFT, TRANSFER, "
                    "RELEASE, RETREAT."
                ),
            ),
            DeclareLaunchArgument(
                "lift_height",
                default_value="0.10",
                description="How far to take the workpiece up, in metres.",
            ),
            DeclareLaunchArgument(
                "grip_position",
                default_value="0.023",
                description=(
                    "Half-opening to close to, in metres. Deliberately tighter "
                    "than half the workpiece, so the part is what stops the "
                    "fingers and the stall is the evidence of a grasp."
                ),
            ),
            Node(
                package="cell_task",
                executable="pick_place",
                name="task_node",
                output="screen",
                parameters=[
                    config_file,
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "stop_after": ParameterValue(
                            LaunchConfiguration("stop_after"), value_type=str
                        ),
                        "grip_position": ParameterValue(
                            LaunchConfiguration("grip_position"), value_type=float
                        ),
                        "lift_height": ParameterValue(
                            LaunchConfiguration("lift_height"), value_type=float
                        ),
                    },
                ],
            ),
        ]
    )
