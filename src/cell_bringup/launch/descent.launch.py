"""Lower the tool onto the workpiece in a straight line.

Run it after the approach has left the tool above the part:

    ros2 launch cell_bringup moveit.launch.py
    ros2 launch cell_bringup workpiece.launch.py          # the cube, in Gazebo
    ros2 run cell_task scene_builder                      # the cube, to the planner
    ros2 launch cell_bringup manipulability.launch.py
    ros2 launch cell_bringup home.launch.py
    ros2 launch cell_bringup approach.launch.py
    ros2 launch cell_bringup descent.launch.py

Those two lines are not a duplication. One spawns a physical body in the
simulator and the other tells the planner a volume exists; a cell that runs
only the first descends with collision avoidance switched on against a world
the planner believes is empty.

Exit codes: 0 down, 1 the path could not be computed or executed, 2 the
configured descent is unusable, 3 the arm is in too poor a configuration to
start a straight line from, 4 the planning scene does not hold the workpiece.

The speed defaults lower than the other moves. A Cartesian path is resolved
through the inverse Jacobian, so the joint speeds it asks for are not bounded
by the tool speed alone; going slowly costs nothing here and leaves room.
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
                "velocity_scaling",
                default_value="0.15",
                description="Fraction of each joint's maximum speed, in (0, 1].",
            ),
            DeclareLaunchArgument(
                "grasp_clearance",
                default_value="0.01",
                description=(
                    "How far above the top face the tool stops. Touching is "
                    "colliding, so a descent to zero is refused by collision "
                    "avoidance."
                ),
            ),
            Node(
                package="cell_task",
                executable="descend",
                name="descent_node",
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
                        "grasp_clearance": ParameterValue(
                            LaunchConfiguration("grasp_clearance"), value_type=float
                        ),
                    },
                ],
            ),
        ]
    )
