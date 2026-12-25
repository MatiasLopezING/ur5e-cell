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

import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Pose
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningScene,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene

from cell_kinematics.msg import Manipulability

from cell_task.grasp import Grasp, InvalidGrasp
from cell_task.scene import Box
from cell_task.scene_node import to_collision_object

SCENE_SERVICE = "/apply_planning_scene"

_ERROR_NAMES = {
    getattr(MoveItErrorCodes, name): name
    for name in dir(MoveItErrorCodes)
    if name.isupper() and isinstance(getattr(MoveItErrorCodes, name), int)
}


def _describe(code: int) -> str:
    return f"{_ERROR_NAMES.get(code, 'UNKNOWN')} ({code})"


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
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = group_name
    request.num_planning_attempts = 10
    request.allowed_planning_time = planning_time
    request.max_velocity_scaling_factor = velocity_scaling
    request.max_acceleration_scaling_factor = acceleration_scaling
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

    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    goal.planning_options.plan_only = False
    return goal


class ApproachNode(Node):
    def __init__(self) -> None:
        super().__init__("approach_node")
        prefix = self.declare_parameter("tf_prefix", "").value
        self._group = self.declare_parameter("group_name", "ur_manipulator").value
        self._link = prefix + self.declare_parameter("tip_link", "tool0").value
        self._frame = self.declare_parameter("frame", "world").value
        self._name = self.declare_parameter("object_name", "workpiece").value
        centre = tuple(self.declare_parameter("object_centre", [0.60, 0.0, 0.025]).value)
        size = tuple(self.declare_parameter("object_size", [0.05, 0.05, 0.05]).value)
        height = float(self.declare_parameter("approach_height", 0.12).value)
        yaw = float(self.declare_parameter("grasp_yaw", 0.0).value)
        self._pos_tol = float(self.declare_parameter("position_tolerance", 0.005).value)
        self._rot_tol = float(
            self.declare_parameter("orientation_tolerance", 0.05).value
        )
        self._planning_time = float(self.declare_parameter("planning_time", 10.0).value)
        self._velocity = float(self.declare_parameter("velocity_scaling", 0.3).value)
        self._acceleration = float(
            self.declare_parameter("acceleration_scaling", 0.3).value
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
        self.workpiece = Box(
            name=self._name, size=size, centre=centre, frame=self._frame
        )

        self._measure: Optional[Manipulability] = None
        self.create_subscription(
            Manipulability,
            "/manipulability_node/manipulability",
            self._on_measure,
            10,
        )
        self._scene = self.create_client(ApplyPlanningScene, SCENE_SERVICE)
        self._move = ActionClient(self, MoveGroup, "move_action")

    def _on_measure(self, msg: Manipulability) -> None:
        self._measure = msg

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

    def place_workpiece(self) -> bool:
        if not self._scene.wait_for_service(timeout_sec=self._wait):
            self.get_logger().error(f"{SCENE_SERVICE} never answered.")
            return False
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(to_collision_object(self.workpiece))
        future = self._scene.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self, future, timeout_sec=self._wait)
        response = future.result()
        if response is None or not response.success:
            self.get_logger().error("move_group refused the workpiece.")
            return False
        x, y, z = self.workpiece.centre
        self.get_logger().info(
            f"Workpiece '{self._name}' placed at ({x:.3f}, {y:.3f}, {z:.3f}) "
            f"in '{self._frame}'."
        )
        return True

    def approach(self) -> bool:
        if not self._move.wait_for_server(timeout_sec=self._wait):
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
            self._group,
            self._link,
            self._pos_tol,
            self._rot_tol,
            self._planning_time,
            self._velocity,
            self._acceleration,
        )
        send = self._move.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("move_group rejected the approach.")
            return False

        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        outcome = result.result()
        if outcome is None:
            self.get_logger().error("No result came back from move_group.")
            return False
        code = outcome.result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f"The approach failed: {_describe(code)}")
            return False
        return True

    def check_configuration(self) -> int:
        """0 if the arm is fit to descend, 3 if it is not, 0 with a warning if
        nothing is measuring."""
        self._measure = None
        self._spin_for(self._measure_wait)
        if self._measure is None:
            self.get_logger().warn(
                "Nothing is publishing manipulability, so the configuration the "
                "planner chose has not been checked. Start "
                "cell_bringup/manipulability.launch.py to have it checked."
            )
            return 0

        measure = self._measure
        if measure.yoshikawa < self._threshold:
            self.get_logger().error(
                f"Arrived, but in a poor configuration: manipulability "
                f"{measure.yoshikawa:.5f} against a floor of {self._threshold:.5f}, "
                f"condition number {measure.condition_number:.1f}. A straight "
                "descent from here would ask for very large joint speeds. "
                "Refusing to go on."
            )
            return 3
        self.get_logger().info(
            f"Above the workpiece, manipulability {measure.yoshikawa:.5f}, "
            f"condition number {measure.condition_number:.1f}. Fit to descend."
        )
        return 0

    def run(self) -> int:
        if not self.place_workpiece():
            return 1
        if not self.approach():
            return 1
        return self.check_configuration()


def main(argv=None) -> int:
    rclpy.init(args=argv)
    try:
        node = ApproachNode()
    except InvalidGrasp as error:
        print(f"approach_node: the configured grasp is unusable: {error}")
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
