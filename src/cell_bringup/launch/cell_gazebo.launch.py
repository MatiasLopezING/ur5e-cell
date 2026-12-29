"""Bring up the cell: the UR5e with its gripper, in Gazebo.

This hands ur_simulation_gz's own bring-up a different robot description
through its description_file argument and lets it do everything else. Nothing
in that package is modified or copied; the only thing that changes is which
robot it is asked to spawn, and which world it is asked to load.

    ros2 launch cell_bringup cell_gazebo.launch.py
    ros2 launch cell_bringup cell_gazebo.launch.py physics_engine:=bullet

Two consequences worth knowing before anything else is run against it.

The arm boots at the pose ADR-005 chose rather than the stock one, so the
wrist singularity that the stock description starts in is simply not there any
more. The manipulability node will report a healthy index from the first
message instead of 0.00000.

The gripper adds links that the stock MoveIt configuration has never heard of,
so planning against this description is not yet safe: MoveIt would happily
drive the fingers through the workpiece. Use sim_gazebo.launch.py and
moveit.launch.py for planning until the cell has its own SRDF.

Choosing the engine
~~~~~~~~~~~~~~~~~~~
`physics_engine` takes a short name, `dart` or `bullet`, and the world is
expanded for it before Gazebo starts. The default is `dart`, which is what
every measurement in the worklog was taken under.

It has to work this way round. The bring-up above builds its own gz_args and
offers only `world_file`, so a flag on the command line never reaches the
simulator; the engine is named inside the world instead. The expanded world is
written to a predictable path and the path is printed, so the exact world a run
used can be read back afterwards rather than reconstructed.

The engine matters to this cell for one concrete reason. The gripper's
follower finger is a URDF mimic, dartsim does not implement mimic constraints
and says so at every boot, and the emulation that stands in for it is not
reliable. bullet-featherstone implements them. Which of the two to run is the
question milestone 7 is about, and this argument is how it gets asked.
"""

from __future__ import annotations

import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

#: Short name to engine plugin. The short names are what a person types; the
#: plugin names are what gz-sim loads, and they are long enough to get wrong.
ENGINES = {
    "dart": "gz-physics-dartsim-plugin",
    "bullet": "gz-physics-bullet-featherstone-plugin",
}


class UnknownEngine(ValueError):
    """The engine asked for is not one this cell knows how to run."""


def plugin_for(engine: str) -> str:
    """The gz-physics plugin a short name selects.

    Refusing here rather than letting the name through means an unknown engine
    fails while the launch is still being described, with the list of the ones
    that exist, instead of as a Gazebo that loads and quietly falls back.
    """
    try:
        return ENGINES[engine]
    except KeyError:
        known = ", ".join(sorted(ENGINES))
        raise UnknownEngine(f"unknown physics engine {engine!r}; known: {known}") from None


def _expand_world(context, *args, **kwargs):
    """Write the world for the chosen engine, then hand it to the bring-up."""
    engine = LaunchConfiguration("physics_engine").perform(context)
    friction = LaunchConfiguration("ground_friction").perform(context)
    plugin = plugin_for(engine)

    source = os.path.join(
        get_package_share_directory("cell_bringup"), "worlds", "cell.sdf.xacro"
    )
    expanded = xacro.process_file(
        source, mappings={"engine": plugin, "ground_friction": friction}
    ).toxml()

    # A predictable path rather than a random one, so the world a run used can
    # be read afterwards. One per engine, so two engines never overwrite each
    # other's file while both are being compared.
    path = os.path.join(tempfile.gettempdir(), f"cell-world-{engine}.sdf")
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(expanded)
    print(f"[cell_gazebo] physics engine {plugin}, world written to {path}")

    return [
        IncludeLaunchDescription(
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
                "ur_type": LaunchConfiguration("ur_type"),
                "description_file": PathJoinSubstitution(
                    [FindPackageShare("cell_description"), "urdf", "cell.urdf.xacro"]
                ),
                "launch_rviz": LaunchConfiguration("launch_rviz"),
                "gazebo_gui": LaunchConfiguration("gazebo_gui"),
                "world_file": path,
            }.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    # The arm's controllers are started by the bring-up above. This one is
    # ours, and it is spawned the same way. The timeout is generous because
    # the controller manager only appears once Gazebo has loaded the model.
    gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "gripper_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("ur_type", default_value="ur5e"),
            DeclareLaunchArgument("launch_rviz", default_value="false"),
            DeclareLaunchArgument("gazebo_gui", default_value="true"),
            DeclareLaunchArgument(
                "physics_engine",
                default_value="dart",
                description="Which physics engine to run, dart or bullet.",
            ),
            DeclareLaunchArgument(
                "ground_friction",
                default_value="1.0",
                description=(
                    "Friction of the ground plane, written in both engine "
                    "dialects. A condition of the experiment, not a detail."
                ),
            ),
            OpaqueFunction(function=_expand_world),
            gripper_spawner,
        ]
    )
