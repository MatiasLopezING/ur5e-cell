"""Bring up the cell: the UR5e with its gripper, in Gazebo.

This hands ur_simulation_gz's own bring-up a different robot description
through its description_file argument and lets it do everything else. Nothing
in that package is modified or copied; the only thing that changes is which
robot it is asked to spawn.

    ros2 launch cell_bringup cell_gazebo.launch.py

Two consequences worth knowing before anything else is run against it.

The arm boots at the pose ADR-005 chose rather than the stock one, so the
wrist singularity that the stock description starts in is simply not there any
more. The manipulability node will report a healthy index from the first
message instead of 0.00000.

The gripper adds links that the stock MoveIt configuration has never heard of,
so planning against this description is not yet safe: MoveIt would happily
drive the fingers through the workpiece. Use sim_gazebo.launch.py and
moveit.launch.py for planning until the cell has its own SRDF.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    description_file = PathJoinSubstitution(
        [FindPackageShare("cell_description"), "urdf", "cell.urdf.xacro"]
    )

    ur = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("ur_simulation_gz"), "launch", "ur_sim_control.launch.py"]
            )
        ),
        launch_arguments={
            "ur_type": LaunchConfiguration("ur_type"),
            "description_file": description_file,
            "launch_rviz": LaunchConfiguration("launch_rviz"),
            "gazebo_gui": LaunchConfiguration("gazebo_gui"),
        }.items(),
    )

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
            ur,
            gripper_spawner,
        ]
    )
