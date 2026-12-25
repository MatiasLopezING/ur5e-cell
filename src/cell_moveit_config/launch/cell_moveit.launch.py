"""Planning for the cell, gripper included.

    ros2 launch cell_bringup cell_gazebo.launch.py
    ros2 launch cell_moveit_config cell_moveit.launch.py

This mirrors ur_moveit_config's own launch and changes two things. The
semantics come from this package, so MoveIt knows about the gripper and has a
collision matrix for it. And the planning group the cell uses is
cell_manipulator, which ends at grasp_link rather than tool0.

move_group takes the URDF from the robot_description topic rather than from a
file, which is why wait_for_robot_description runs first. Without it move_group
can come up before the description has been published and find no robot.

The RViz configuration is this package's own rather than ur_moveit_config's,
and it is that package's file with one line changed: the planning group, from
ur_manipulator to cell_manipulator. RViz does not layer configurations, so
there is no way to override a single setting; opening the stock one puts the
interactive marker on the flange and plans with the bare arm's group, which is
a misleading first thing to see in a cell that has a gripper. The original is
Universal Robots' work under BSD-3-Clause.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration("use_sim_time")
    launch_rviz = LaunchConfiguration("launch_rviz")

    moveit_config = (
        MoveItConfigsBuilder(robot_name="ur", package_name="cell_moveit_config")
        .robot_description_semantic(Path("srdf") / "cell.srdf.xacro", {"name": "ur"})
        .robot_description_kinematics(Path("config") / "kinematics.yaml")
        .trajectory_execution(Path("config") / "moveit_controllers.yaml")
        .joint_limits(Path("config") / "joint_limits.yaml")
        # OMPL alone, named rather than discovered.
        #
        # Left to itself the builder searches this package's config folder for
        # *_planning.yaml, finds none, and then — because load_all defaults to
        # true — adds every pipeline that ships with moveit_configs_utils:
        # ompl, pilz, stomp and chomp. Pilz is the problem. The builder
        # requires config/pilz_cartesian_limits.yaml whenever that pipeline is
        # in the list, this package has no such file, and the launch dies with
        # an error that names the missing file and never the reason it is
        # being looked for.
        #
        # So the list is given explicitly. This cell plans with OMPL and does
        # its straight lines through /compute_cartesian_path, so the other
        # three were never going to be used. ompl_planning.yaml and the
        # planner defaults come from moveit_configs_utils itself, which is why
        # nothing has to be added here to make this work.
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )

    wait_for_description = Node(
        package="ur_robot_driver",
        executable="wait_for_robot_description",
        output="screen",
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": use_sim_time,
                "publish_robot_description_semantic": True,
            },
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        condition=IfCondition(launch_rviz),
        arguments=[
            "-d",
            PathJoinSubstitution(
                [FindPackageShare("cell_moveit_config"), "config", "moveit.rviz"]
            ),
        ],
        parameters=[
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("launch_rviz", default_value="true"),
            wait_for_description,
            move_group,
            rviz,
        ]
    )
