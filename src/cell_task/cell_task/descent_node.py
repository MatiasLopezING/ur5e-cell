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

import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from rclpy.node import Node

from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetCartesianPath

from cell_kinematics.msg import Manipulability

from cell_task.descent import Descent, InvalidDescent
from cell_task.grasp import Grasp, InvalidGrasp

CARTESIAN_SERVICE = "/compute_cartesian_path"
EXECUTE_ACTION = "/execute_trajectory"

_ERROR_NAMES = {
    getattr(MoveItErrorCodes, name): name
    for name in dir(MoveItErrorCodes)
    if name.isupper() and isinstance(getattr(MoveItErrorCodes, name), int)
}


def _describe(code: int) -> str:
    return f"{_ERROR_NAMES.get(code, 'UNKNOWN')} ({code})"


def build_cartesian_request(
    descent: Descent,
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


class DescentNode(Node):
    def __init__(self) -> None:
        super().__init__("descent_node")
        prefix = self.declare_parameter("tf_prefix", "").value
        self._group = self.declare_parameter("group_name", "ur_manipulator").value
        self._link = prefix + self.declare_parameter("tip_link", "tool0").value
        self._frame = self.declare_parameter("frame", "world").value
        centre = tuple(self.declare_parameter("object_centre", [0.60, 0.0, 0.025]).value)
        size = tuple(self.declare_parameter("object_size", [0.05, 0.05, 0.05]).value)
        height = float(self.declare_parameter("approach_height", 0.12).value)
        yaw = float(self.declare_parameter("grasp_yaw", 0.0).value)
        self._clearance = float(self.declare_parameter("grasp_clearance", 0.01).value)
        self._max_step = float(self.declare_parameter("cartesian_max_step", 0.005).value)
        self._min_fraction = float(
            self.declare_parameter("cartesian_min_fraction", 0.99).value
        )
        self._jump = float(
            self.declare_parameter("revolute_jump_threshold", 0.5).value
        )
        self._velocity = float(self.declare_parameter("velocity_scaling", 0.15).value)
        self._acceleration = float(
            self.declare_parameter("acceleration_scaling", 0.15).value
        )
        self._threshold = float(
            self.declare_parameter("singularity_threshold", 0.02).value
        )
        self._measure_wait = float(
            self.declare_parameter("manipulability_timeout", 5.0).value
        )
        self._wait = float(self.declare_parameter("server_timeout", 20.0).value)

        self.grasp = Grasp(
            object_centre=centre,
            object_size=size,
            approach_height=height,
            yaw=yaw,
            frame=self._frame,
        )
        gx, gy, gz = self.grasp.grasp_point
        self.descent = Descent(
            start=self.grasp.approach_point,
            end=(gx, gy, gz + self._clearance),
            max_step=self._max_step,
            min_fraction=self._min_fraction,
        )

        self._measure: Optional[Manipulability] = None
        self.create_subscription(
            Manipulability, "/manipulability_node/manipulability", self._on_measure, 10
        )
        self._cartesian = self.create_client(GetCartesianPath, CARTESIAN_SERVICE)
        self._execute = ActionClient(self, ExecuteTrajectory, EXECUTE_ACTION)

    def _on_measure(self, msg: Manipulability) -> None:
        self._measure = msg

    def _spin_for(self, seconds: float) -> None:
        """Wall time, not the node clock: see the note in home_node."""
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def fit_to_descend(self) -> bool:
        self._measure = None
        self._spin_for(self._measure_wait)
        if self._measure is None:
            self.get_logger().warn(
                "Nothing is publishing manipulability. Descending without the "
                "check; start cell_bringup/manipulability.launch.py to have it."
            )
            return True
        if self._measure.yoshikawa < self._threshold:
            self.get_logger().error(
                f"Refusing to descend: manipulability {self._measure.yoshikawa:.5f} "
                f"against a floor of {self._threshold:.5f}, condition number "
                f"{self._measure.condition_number:.1f}. A straight line from here "
                "runs through the inverse Jacobian and would ask for very large "
                "joint speeds."
            )
            return False
        self.get_logger().info(
            f"Manipulability {self._measure.yoshikawa:.5f}, condition number "
            f"{self._measure.condition_number:.1f}. Fit to descend."
        )
        return True

    def solve(self) -> Optional[object]:
        if not self._cartesian.wait_for_service(timeout_sec=self._wait):
            self.get_logger().error(f"{CARTESIAN_SERVICE} never answered.")
            return None

        self.get_logger().info(
            f"Descending {self.descent.drop * 100:.1f} cm in a straight line, "
            f"{self.descent.steps} steps of {self.descent.max_step * 1000:.0f} mm."
        )
        request = build_cartesian_request(
            self.descent,
            self.grasp.orientation,
            self._frame,
            self._group,
            self._link,
            self._velocity,
            self._acceleration,
            self._jump,
        )
        future = self._cartesian.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self._wait * 2)
        response = future.result()
        if response is None:
            self.get_logger().error("No answer from the Cartesian path service.")
            return None

        code = response.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f"The path could not be computed: {_describe(code)}")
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
        if not self._execute.wait_for_server(timeout_sec=self._wait):
            self.get_logger().error(f"{EXECUTE_ACTION} never answered.")
            return False
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        send = self._execute.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("move_group rejected the trajectory.")
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        outcome = result.result()
        if outcome is None:
            self.get_logger().error("No result came back from the execution.")
            return False
        code = outcome.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f"The descent failed: {_describe(code)}")
            return False
        x, y, z = self.descent.end
        self.get_logger().info(
            f"Down. The tool is at ({x:.3f}, {y:.3f}, {z:.3f}), "
            f"{self._clearance * 1000:.0f} mm above the workpiece."
        )
        return True

    def run(self) -> int:
        if not self.fit_to_descend():
            return 3
        trajectory = self.solve()
        if trajectory is None:
            return 1
        return 0 if self.execute(trajectory) else 1


def main(argv=None) -> int:
    rclpy.init(args=argv)
    try:
        node = DescentNode()
    except (InvalidGrasp, InvalidDescent) as error:
        print(f"descent_node: the configured descent is unusable: {error}")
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
