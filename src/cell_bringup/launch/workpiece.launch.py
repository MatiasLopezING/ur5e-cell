"""Put the workpiece into the running simulation, with mass and friction.

Until now the workpiece existed only as a collision object in MoveIt's planning
scene: real to the planner, drawn in RViz, invisible to Gazebo. That is enough
to plan around, and not enough to pick up. This spawns the same box as a body
the physics engine integrates, so it has weight, rests on the floor, casts a
shadow and can be pushed.

Both descriptions are built from the one entry in cell.yaml, so they cannot
drift apart.

    ros2 launch cell_bringup moveit.launch.py
    ros2 launch cell_bringup workpiece.launch.py                # second terminal
    ros2 launch cell_bringup workpiece.launch.py friction:=1.5  # while tuning

The SDF is built inside an OpaqueFunction rather than at the top level, because
a launch description is assembled before its arguments are resolved: building
it outside would quietly bake in the defaults and ignore anything passed on the
command line.

Spawning twice is refused rather than quietly creating `workpiece_1`. Remove
the model from Gazebo's entity tree, or restart the simulation, before running
it again.
"""

from typing import List

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from cell_task.scene import Box
from cell_task.sdf import DEFAULT_DENSITY, DEFAULT_FRICTION, box_sdf


def _cell_parameters() -> dict:
    """The one source of truth for where the workpiece is and how big it is."""
    path = get_package_share_directory("cell_bringup") + "/config/cell.yaml"
    with open(path, encoding="utf-8") as handle:
        return yaml.safe_load(handle)["/**"]["ros__parameters"]


def _workpiece(params: dict) -> Box:
    return Box(
        name=params.get("object_name", "workpiece"),
        size=tuple(params["object_size"]),
        centre=tuple(params["object_centre"]),
        frame=params.get("frame", "world"),
    )


def _spawn(context: LaunchContext, *args, **kwargs) -> List[Node]:
    params = _cell_parameters()
    box = _workpiece(params)
    x, y, z = box.centre
    density = float(LaunchConfiguration("density").perform(context))
    friction = float(LaunchConfiguration("friction").perform(context))

    return [
        Node(
            package="ros_gz_sim",
            executable="create",
            name="spawn_workpiece",
            output="screen",
            arguments=[
                "-world", LaunchConfiguration("world").perform(context),
                "-name", box.name,
                "-allow_renaming", "false",
                "-x", f"{x:.6f}",
                "-y", f"{y:.6f}",
                "-z", f"{z:.6f}",
                "-string", box_sdf(box, density=density, friction=friction),
            ],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    params = _cell_parameters()
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="empty",
                description="Name of the Gazebo world to spawn into.",
            ),
            DeclareLaunchArgument(
                "density",
                default_value=str(params.get("workpiece_density", DEFAULT_DENSITY)),
                description="kg/m3. A 5 cm cube at 1000 weighs 125 grams.",
            ),
            DeclareLaunchArgument(
                "friction",
                default_value=str(params.get("workpiece_friction", DEFAULT_FRICTION)),
                description=(
                    "Coefficient of friction of the workpiece. A parallel jaw "
                    "holds a part by friction alone, so this is the first "
                    "number to raise when a grasp slips."
                ),
            ),
            OpaqueFunction(function=_spawn),
        ]
    )
