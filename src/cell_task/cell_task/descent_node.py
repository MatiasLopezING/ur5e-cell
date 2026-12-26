"""Lower the tool onto the workpiece in a straight line.

Every motion before this one handed MoveIt a goal and let it choose the path.
This one fixes the path, which is a different and harder request: the tool must
travel in a straight line, and a straight line in Cartesian space is resolved
through the inverse Jacobian at every step. The joint speeds that asks for
depend entirely on the configuration the arm is in.

Measured on this cell: from a well-conditioned pose, descending at 5 cm/s costs
about 3 % of the fastest joint's limit. From the configuration Gazebo boots
into, the same descent has no exact solution at all, because the Jacobian has
lost rank; the least-squares answer asks for roughly 136000 radians per second.
So the node reads the manipulability the kinematics node publishes and refuses
to start below the floor, rather than discovering it halfway down onto a part.

The jump detection is on for the same reason. A Cartesian path is computed
waypoint by waypoint, and near a singularity two neighbouring points on the
line can sit in configurations far apart in joint space. Executing that is a
lurch. With a revolute threshold set, the service truncates the path instead,
and the fraction it reports is how much of the line survived.
"""

from __future__ import annotations

from typing import Optional

import rclpy
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient

from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath

from cell_task.cell_node import CellNode, describe, run_node
from cell_task.straight_line import InvalidLine, StraightLine
from cell_task.grasp import InvalidGrasp

CARTESIAN_SERVICE = "/compute_cartesian_path"
EXECUTE_ACTION = "/execute_trajectory"

def build_cartesian_request(
    descent: StraightLine,
    orientation: tuple[float, float, float, float],
    frame: str,
    group_name: str,
    link_name: str,
    velocity_scaling: float,
    acceleration_scaling: float,
    revolute_jump_threshold: float,
) -> GetCartesianPath.Request:
    """Ask for the straight line from where the tool is to the end point.

    Only the end is given as a waypoint: the service interpolates the line to
    `max_step` by itself, and naming the start would fight with the arm's
    actual position.
    """
    request = GetCartesianPath.Request()
    request.header.frame_id = frame
    request.start_state.is_diff = True
    request.group_name = group_name
    request.link_name = link_name

    target = Pose()
    x, y, z = descent.end
    target.position.x, target.position.y, target.position.z = x, y, z
    qx, qy, qz, qw = orientation
    target.orientation.x = qx
    target.orientation.y = qy
    target.orientation.z = qz
    target.orientation.w = qw
    request.waypoints.append(target)

    request.max_step = descent.max_step

    # The old scaling-factor form of jump detection is left off in favour of
    # the absolute per-joint thresholds, which say what they mean. Every UR
    # joint is revolute, so only that one is set.
    request.jump_threshold = 0.0
    request.prismatic_jump_threshold = 0.0
    request.revolute_jump_threshold = revolute_jump_threshold

    request.avoid_collisions = True
    request.max_velocity_scaling_factor = velocity_scaling
    request.max_acceleration_scaling_factor = acceleration_scaling
    return request


class DescentNode(CellNode):
    def __init__(self) -> None:
        super().__init__("descent_node")
        self.grasp = self.declare_workpiece()
        self.declare_scaling(0.15)
        self._clearance = float(self.declare_parameter("grasp_clearance", 0.01).value)
        self._max_step = float(self.declare_parameter("cartesian_max_step", 0.005).value)
        self._min_fraction = float(
            self.declare_parameter("cartesian_min_fraction", 0.99).value
        )
        self._jump = float(
            self.declare_parameter("revolute_jump_threshold", 0.5).value
        )
        gx, gy, gz = self.grasp.grasp_point
        self.descent = StraightLine(
            start=self.grasp.approach_point,
            end=(gx, gy, gz + self._clearance),
            max_step=self._max_step,
            min_fraction=self._min_fraction,
        )

        self.watch_manipulability()
        self._cartesian = self.create_client(GetCartesianPath, CARTESIAN_SERVICE)
        self._execute = ActionClient(self, ExecuteTrajectory, EXECUTE_ACTION)

    def solve(self) -> Optional[object]:
        if not self._cartesian.wait_for_service(timeout_sec=self.server_timeout):
            self.get_logger().error(f"{CARTESIAN_SERVICE} never answered.")
            return None

        self.get_logger().info(
            f"Descending {self.descent.drop * 100:.1f} cm in a straight line, "
            f"{self.descent.steps} steps of {self.descent.max_step * 1000:.0f} mm."
        )
        request = build_cartesian_request(
            self.descent,
            self.grasp.orientation,
            self.frame,
            self.group_name,
            self.tip_link,
            self.velocity_scaling,
            self.acceleration_scaling,
            self._jump,
        )
        future = self._cartesian.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.server_timeout * 2)
        response = future.result()
        if response is None:
            self.get_logger().error("No answer from the Cartesian path service.")
            return None

        code = response.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f"The path could not be computed: {describe(code)}")
            return None

        fraction = response.fraction
        if not self.descent.accepts(fraction):
            self.get_logger().error(
                f"Only {fraction * 100:.1f} % of the line could be solved: the path "
                f"stops {self.descent.shortfall(fraction) * 100:.1f} cm short of the "
                "workpiece. Something truncated it: a joint limit, a collision, or "
                "a joint-space jump near a singularity. Not executing a partial "
                "descent onto a part."
            )
            return None

        self.get_logger().info(f"Solved {fraction * 100:.1f} % of the line.")
        return response.solution

    def execute(self, trajectory) -> bool:
        if not self._execute.wait_for_server(timeout_sec=self.server_timeout):
            self.get_logger().error(f"{EXECUTE_ACTION} never answered.")
            return False
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        if self.moveit_action(self._execute, goal, "descent") is None:
            return False
        x, y, z = self.descent.end
        self.get_logger().info(
            f"Down. The tool is at ({x:.3f}, {y:.3f}, {z:.3f}), "
            f"{self._clearance * 1000:.0f} mm above the workpiece."
        )
        return True

    def run(self) -> int:
        if not self.require_in_scene():
            return 4
        if not self.fit_to_move("descend"):
            return 3
        trajectory = self.solve()
        if trajectory is None:
            return 1
        return 0 if self.execute(trajectory) else 1


def main(argv=None) -> int:
    return run_node(DescentNode, (InvalidGrasp, InvalidLine), argv)


if __name__ == "__main__":
    raise SystemExit(main())
