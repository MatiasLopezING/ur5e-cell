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
from typing import Optional

from rclpy.action import ActionClient
from sensor_msgs.msg import JointState

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint

from cell_task.cell_node import CellNode, moveit_goal, run_node

from cell_task.homing import HomePose, InvalidHomePose, reorder

#: Error codes worth naming when a plan or an execution is refused.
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
    goal = moveit_goal(
        group_name, planning_time, velocity_scaling, acceleration_scaling
    )
    request = goal.request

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
    return goal


class HomeNode(CellNode):
    def __init__(self) -> None:
        super().__init__("home_node")

        self._tolerance = float(self.declare_parameter("goal_tolerance", 0.01).value)
        self._planning_time = float(self.declare_parameter("planning_time", 10.0).value)
        self.declare_scaling(0.3)
        raw = self.declare_parameter("home_pose", [0.0] * 6).value

        self.home = HomePose.from_sequence(raw)
        self._current: Optional[tuple[float, ...]] = None
        self.create_subscription(JointState, "joint_states", self._on_joint_state, 10)
        self._client = ActionClient(self, MoveGroup, "move_action")

    def _on_joint_state(self, msg: JointState) -> None:
        ordered = reorder(msg.name, msg.position, self.tf_prefix)
        if ordered is not None:
            self._current = ordered

    def run(self) -> int:
        self.get_logger().info(
            f"Home pose, in degrees: {list(self.home.degrees())}"
        )

        self.spin_for(2.0)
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

        if not self._client.wait_for_server(timeout_sec=self.server_timeout):
            self.get_logger().error(
                "move_group never answered on 'move_action'. Is the bring-up running?"
            )
            return 1

        goal = build_goal(
            self.home,
            self.group_name,
            self.tf_prefix,
            self._tolerance,
            self._planning_time,
            self.velocity_scaling,
            self.acceleration_scaling,
        )
        self.get_logger().info("Planning and executing the move home...")

        outcome = self.moveit_action(self._client, goal, "move home")
        if outcome is None:
            return 1

        self.spin_for(1.0)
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
                f"Planning took {outcome.planning_time:.2f} s."
            )
        else:
            self.get_logger().info("Home, as far as move_group is concerned.")
        return 0


def main(argv=None) -> int:
    return run_node(HomeNode, InvalidHomePose, argv)


if __name__ == "__main__":
    raise SystemExit(main())
