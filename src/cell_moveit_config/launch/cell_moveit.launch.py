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
                [FindPackageShare("ur_moveit_config"), "config", "moveit.rviz"]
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
