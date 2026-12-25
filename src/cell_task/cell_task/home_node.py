"""Send the arm to the cell's home pose and confirm it got there.

Why this node exists: gz_ros2_control boots the arm into a configuration whose
Jacobian is rank deficient -- wrist_2 at zero puts axes 4 and 6 in line. Nothing
goes wrong while the trajectory controller only tracks joint positions, which is
why the arm appears to work, but every Cartesian motion runs through the inverse
Jacobian and asks for runaway joint speeds from there. ADR-005 chose a home pose
by manipulability; this is the node that actually goes to it.

It drives MoveIt through the moveit_msgs/MoveGroup action rather than a
convenience wrapper, so the task layer depends on nothing but the message
package it already used. ADR-006 records that decision.
"""

from __future__ import annotations

import math
import time
from typing import Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes

from cell_task.homing import HomePose, InvalidHomePose, reorder

#: Error codes worth naming when a plan or an execution is refused.
_ERROR_NAMES = {
    getattr(MoveItErrorCodes, name): name
    for name in dir(MoveItErrorCodes)
    if name.isupper() and isinstance(getattr(MoveItErrorCodes, name), int)
}


def _describe(code: int) -> str:
    return f"{_ERROR_NAMES.get(code, 'UNKNOWN')} ({code})"


def build_goal(
    pose: HomePose,
    group_name: str,
    prefix: str,
    tolerance: float,
    planning_time: float,
    velocity_scaling: float,
    acceleration_scaling: float,
) -> MoveGroup.Goal:
    """Turn a home pose into a MoveGroup goal with one joint constraint per joint."""
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = group_name
    request.num_planning_attempts = 10
    request.allowed_planning_time = planning_time
    request.max_velocity_scaling_factor = velocity_scaling
    request.max_acceleration_scaling_factor = acceleration_scaling

    # An empty start state marked as a diff means "whatever the arm is doing now".
    request.start_state.is_diff = True

    constraints = Constraints(name="home")
    for joint, position in pose.named(prefix):
        constraints.joint_constraints.append(
            JointConstraint(
                joint_name=joint,
                position=position,
                tolerance_above=tolerance,
                tolerance_below=tolerance,
                weight=1.0,
            )
        )
    request.goal_constraints.append(constraints)

    # Both diffs must be set, or an empty scene is read as the whole scene and
    # everything already in it, obstacles included, is wiped on the way past.
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    goal.planning_options.plan_only = False
    return goal


class HomeNode(Node):
    def __init__(self) -> None:
        super().__init__("home_node")
        self._prefix = self.declare_parameter("tf_prefix", "").value
        self._group = self.declare_parameter("group_name", "ur_manipulator").value
        self._tolerance = float(self.declare_parameter("goal_tolerance", 0.01).value)
        self._planning_time = float(self.declare_parameter("planning_time", 10.0).value)
        self._velocity = float(self.declare_parameter("velocity_scaling", 0.3).value)
        self._acceleration = float(
            self.declare_parameter("acceleration_scaling", 0.3).value
        )
        self._wait = float(self.declare_parameter("server_timeout", 20.0).value)
        raw = self.declare_parameter("home_pose", [0.0] * 6).value

        self.home = HomePose.from_sequence(raw)
        self._current: Optional[tuple[float, ...]] = None
        self.create_subscription(JointState, "joint_states", self._on_joint_state, 10)
        self._client = ActionClient(self, MoveGroup, "move_action")

    def _on_joint_state(self, msg: JointState) -> None:
        ordered = reorder(msg.name, msg.position, self._prefix)
        if ordered is not None:
            self._current = ordered

    def _spin_for(self, seconds: float) -> None:
        """Spin for `seconds` of wall time, waiting for messages to arrive.

        Deliberately not the node clock. Under use_sim_time that clock reads
        zero until the first /clock message lands, so a deadline computed from
        it sits two seconds past the epoch; the moment /clock arrives the time
        jumps to the simulation's own, which is already far beyond it, and the
        wait ends without having waited at all. Waiting for a subscription to
        deliver is a real-time concern, so it is measured in real time.
        """
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self) -> int:
        self.get_logger().info(
            f"Home pose, in degrees: {list(self.home.degrees())}"
        )

        self._spin_for(2.0)
        if self._current is None:
            self.get_logger().warn(
                "No joint states yet; going ahead and letting MoveIt use its own "
                "view of the arm."
            )
        else:
            deviation = self.home.deviation_from(self._current)
            if self.home.reached_by(self._current, self._tolerance):
                self.get_logger().info(
                    f"Already home, every joint within {self._tolerance} rad."
                )
                return 0
            self.get_logger().info(
                f"Largest joint error from home: {deviation:.4f} rad "
                f"({math.degrees(deviation):.1f} degrees)."
            )

        if not self._client.wait_for_server(timeout_sec=self._wait):
            self.get_logger().error(
                "move_group never answered on 'move_action'. Is the bring-up running?"
            )
            return 1

        goal = build_goal(
            self.home,
            self._group,
            self._prefix,
            self._tolerance,
            self._planning_time,
            self._velocity,
            self._acceleration,
        )
        self.get_logger().info("Planning and executing the move home...")

        send = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("move_group rejected the goal.")
            return 1

        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        outcome = result.result()
        if outcome is None:
            self.get_logger().error("No result came back from move_group.")
            return 1

        code = outcome.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f"Homing failed: {_describe(code)}")
            return 1

        self._spin_for(1.0)
        if self._current is not None:
            deviation = self.home.deviation_from(self._current)
            if not self.home.reached_by(self._current, self._tolerance * 5.0):
                self.get_logger().error(
                    f"move_group reported success but the arm sits {deviation:.4f} rad "
                    "away from home."
                )
                return 1
            self.get_logger().info(
                f"Home, within {deviation:.4f} rad on the worst joint. "
                f"Planning took {outcome.result.planning_time:.2f} s."
            )
        else:
            self.get_logger().info("Home, as far as move_group is concerned.")
        return 0


def main(argv=None) -> int:
    rclpy.init(args=argv)
    try:
        node = HomeNode()
    except InvalidHomePose as error:
        print(f"home_node: the configured home pose is unusable: {error}")
        rclpy.shutdown()
        return 2
    try:
        return node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
