"""Place the workpiece, then bring the tool to a stop above it.

This is the first motion in the cell that is commanded in Cartesian terms
rather than as a set of joint angles: the goal says where the tool must be and
which way it must point, and leaves the configuration to the planner. That
matters because the arm can reach the same point in several configurations and
they are not equally good. ADR-005 chose the home pose by manipulability for
the same reason, and this node checks the one the planner picked instead of
assuming it.

The check is not decoration. From the configuration Gazebo boots into, a
straight descent of five centimetres per second has no exact solution at all,
because the Jacobian has lost rank; the least-squares answer asks for about
136000 radians per second. From a well-conditioned pose the same descent costs
roughly three per cent of the fastest joint's limit. The DESCEND step that
follows this one runs through the inverse Jacobian, so arriving in a bad
configuration is the difference between a motion and a fault.
"""

from __future__ import annotations


from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from shape_msgs.msg import SolidPrimitive

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    OrientationConstraint,
    PositionConstraint,
)

from cell_task.cell_node import CellNode, moveit_goal, run_node
from cell_task.grasp import Grasp, InvalidGrasp


def build_pose_goal(
    grasp: Grasp,
    group_name: str,
    link_name: str,
    position_tolerance: float,
    orientation_tolerance: float,
    planning_time: float,
    velocity_scaling: float,
    acceleration_scaling: float,
) -> MoveGroup.Goal:
    """A goal that fixes where the tool is and which way it points, not how.

    The position tolerance becomes a small box centred on the target rather
    than a point, because a planner that has to hit a point exactly never
    finishes. The orientation tolerance is applied about each axis separately.
    """
    goal = moveit_goal(
        group_name, planning_time, velocity_scaling, acceleration_scaling
    )
    request = goal.request
    request.start_state.is_diff = True

    x, y, z = grasp.approach_point
    qx, qy, qz, qw = grasp.orientation

    region = BoundingVolume()
    side = 2.0 * position_tolerance
    region.primitives.append(
        SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[side, side, side])
    )
    target = Pose()
    target.position.x, target.position.y, target.position.z = x, y, z
    target.orientation.w = 1.0  # the region is a box in space; it does not turn
    region.primitive_poses.append(target)

    position = PositionConstraint()
    position.header.frame_id = grasp.frame
    position.link_name = link_name
    position.constraint_region = region
    position.weight = 1.0

    orientation = OrientationConstraint()
    orientation.header.frame_id = grasp.frame
    orientation.link_name = link_name
    orientation.orientation.x = qx
    orientation.orientation.y = qy
    orientation.orientation.z = qz
    orientation.orientation.w = qw
    orientation.absolute_x_axis_tolerance = orientation_tolerance
    orientation.absolute_y_axis_tolerance = orientation_tolerance
    orientation.absolute_z_axis_tolerance = orientation_tolerance
    orientation.weight = 1.0

    constraints = Constraints(name="approach")
    constraints.position_constraints.append(position)
    constraints.orientation_constraints.append(orientation)
    request.goal_constraints.append(constraints)

    return goal


class ApproachNode(CellNode):
    def __init__(self) -> None:
        super().__init__("approach_node")
        self.grasp = self.declare_workpiece()
        self._pos_tol = float(self.declare_parameter("position_tolerance", 0.005).value)
        self._rot_tol = float(
            self.declare_parameter("orientation_tolerance", 0.05).value
        )
        self._planning_time = float(self.declare_parameter("planning_time", 10.0).value)
        self.declare_scaling(0.3)

        self.watch_manipulability()
        self._move = ActionClient(self, MoveGroup, "move_action")

    def approach(self) -> bool:
        if not self._move.wait_for_server(timeout_sec=self.server_timeout):
            self.get_logger().error(
                "move_group never answered on 'move_action'. Is the bring-up running?"
            )
            return False

        x, y, z = self.grasp.approach_point
        self.get_logger().info(
            f"Approach point: ({x:.3f}, {y:.3f}, {z:.3f}), tool down, "
            f"{self.grasp.descent * 100:.0f} cm above the grasp."
        )

        goal = build_pose_goal(
            self.grasp,
            self.group_name,
            self.tip_link,
            self._pos_tol,
            self._rot_tol,
            self._planning_time,
            self.velocity_scaling,
            self.acceleration_scaling,
        )
        return self.moveit_action(self._move, goal, "approach") is not None

    def check_configuration(self) -> int:
        """0 if the pose the planner chose is fit to descend from, 3 if not.

        This runs after the move rather than before it, because the question is
        about the configuration the planner picked and nobody knows that until
        it has picked it.
        """
        if self.fit_to_move("descend from the pose it arrived in"):
            return 0
        return 3

    def run(self) -> int:
        if not self.require_in_scene():
            return 1
        if not self.approach():
            return 1
        return self.check_configuration()


def main(argv=None) -> int:
    return run_node(ApproachNode, InvalidGrasp, argv)


if __name__ == "__main__":
    raise SystemExit(main())
