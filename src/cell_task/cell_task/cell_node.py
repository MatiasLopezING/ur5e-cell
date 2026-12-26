"""What the cell's motion nodes all do, in one place.

Three nodes move this arm and each one needs the same four things: a way to
name a MoveIt error code, a way to wait in real time, a check that the arm is
in a configuration worth moving from, and a check that the planner knows about
the workpiece. Before this module each of them carried its own copy.

That cost something real. The bug where a deadline computed from the node
clock expired instantly under simulated time existed in three files because
`_spin_for` existed in three files, and fixing it took two separate commits.
The scene check was duplicated the same afternoon it was written.

A node that inherits from `CellNode` gets the shared behaviour and keeps only
the goal it builds and the thing it is for.
"""

from __future__ import annotations

import time
from typing import Optional

import rclpy
from rclpy.node import Node

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes, PlanningScene

from cell_kinematics.msg import Manipulability

from cell_task.grasp import Grasp
from cell_task.scene_node import (
    apply_scene,
    missing_objects,
    to_attached_object,
    world_object_names,
)

MANIPULABILITY_TOPIC = "/manipulability_node/manipulability"

_ERROR_NAMES = {
    getattr(MoveItErrorCodes, name): name
    for name in dir(MoveItErrorCodes)
    if name.isupper() and isinstance(getattr(MoveItErrorCodes, name), int)
}


def describe(code: int) -> str:
    """A MoveIt error code as something a person can read.

    The numbers are meaningless on their own and the message that carries them
    is usually the only thing a failing run leaves behind.
    """
    return f"{_ERROR_NAMES.get(code, 'UNKNOWN')} ({code})"


def moveit_goal(
    group_name: str,
    planning_time: float,
    velocity_scaling: float,
    acceleration_scaling: float,
) -> MoveGroup.Goal:
    """The envelope of a MoveGroup goal, with no constraints in it yet.

    Both of this cell's planned moves, the joint-space homing and the
    Cartesian-goal approach, send the same message and differ only in what
    they put in `request.goal_constraints`. Everything here is that sameness.

    `is_diff` on both halves of the planning scene matters: without it the
    message is read as the whole scene and everything it does not mention,
    the robot's own state included, is wiped.

    `plan_only` is false, so the goal plans and executes in one call.
    """
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = group_name
    # Ten attempts rather than one. OMPL is randomised, so a single failure
    # says little; ten failures say the goal is unreachable.
    request.num_planning_attempts = 10
    request.allowed_planning_time = planning_time
    request.max_velocity_scaling_factor = velocity_scaling
    request.max_acceleration_scaling_factor = acceleration_scaling
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    goal.planning_options.plan_only = False
    return goal


class CellNode(Node):
    """A node that moves the cell."""

    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.server_timeout = float(
            self.declare_parameter("server_timeout", 20.0).value
        )
        self.tf_prefix = self.declare_parameter("tf_prefix", "").value
        self.group_name = self.declare_parameter("group_name", "ur_manipulator").value
        self._measure: Optional[Manipulability] = None
        self._threshold = 0.0
        self._measure_wait = 0.0
        self._watching = False

    def declare_scaling(self, default: float) -> None:
        """Declare how fast this node moves, as a fraction of the joint limits.

        The default is the caller's rather than this class's, because the
        nodes genuinely disagree and the disagreement is the point. Homing and
        the approach run at 0.3; the descent runs at half that, because a
        Cartesian path is resolved through the inverse Jacobian and the joint
        speeds it asks for are not bounded by the tool speed alone. Folding
        that into one default here would have quietly doubled the descent.
        """
        self.velocity_scaling = float(
            self.declare_parameter("velocity_scaling", default).value
        )
        self.acceleration_scaling = float(
            self.declare_parameter("acceleration_scaling", default).value
        )

    def declare_workpiece(self) -> "Grasp":
        """Declare where the workpiece is and what to do above it.

        Returns the grasp geometry, which both the approach and the descent
        need and neither of them should be computing twice.
        """
        self.tip_link = self.tf_prefix + self.declare_parameter("tip_link", "tool0").value
        self.frame = self.declare_parameter("frame", "world").value
        self.object_name = self.declare_parameter("object_name", "workpiece").value
        # The gripper's own links. Once the workpiece belongs to the robot the
        # fingers closed around it are a self collision, unless these are named
        # as allowed to touch it. The tip link is always allowed and is not
        # listed here.
        self.gripper_links = list(
            self.declare_parameter(
                "gripper_links", ["gripper_palm", "left_finger", "right_finger"]
            ).value
        )
        return Grasp(
            object_centre=tuple(
                self.declare_parameter("object_centre", [0.60, 0.0, 0.025]).value
            ),
            object_size=tuple(
                self.declare_parameter("object_size", [0.05, 0.05, 0.05]).value
            ),
            approach_height=float(
                self.declare_parameter("approach_height", 0.12).value
            ),
            yaw=float(self.declare_parameter("grasp_yaw", 0.0).value),
            frame=self.frame,
        )

    def spin_for(self, seconds: float) -> None:
        """Spin for `seconds` of wall time, waiting for messages to arrive.

        Deliberately not the node clock. Under use_sim_time that clock reads
        zero until the first /clock message lands, so a deadline computed from
        it sits a couple of seconds past the epoch; the moment /clock arrives
        the time jumps to the simulation's own, which is already far beyond it,
        and the wait ends without having waited at all. Waiting for a
        subscription to deliver is a real-time concern, so it is measured in
        real time.
        """
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def watch_manipulability(self) -> None:
        """Start listening to the kinematics node. Call once, in __init__."""
        if self._watching:
            return
        self._threshold = float(
            self.declare_parameter("singularity_threshold", 0.02).value
        )
        self._measure_wait = float(
            self.declare_parameter("manipulability_timeout", 5.0).value
        )
        self.create_subscription(
            Manipulability, MANIPULABILITY_TOPIC, self._on_measure, 10
        )
        self._watching = True

    def _on_measure(self, msg: Manipulability) -> None:
        self._measure = msg

    @property
    def measure(self) -> Optional[Manipulability]:
        """The most recent manipulability message, if any has arrived."""
        return self._measure

    def fit_to_move(self, what: str) -> bool:
        """Whether the arm's configuration is good enough to do `what`.

        `what` completes both 'Refusing to ...' and 'Fit to ...', so it reads
        as a verb phrase.

        When nothing is publishing, this allows the motion and says so. The
        measurement is a guard, not a dependency: a cell with the kinematics
        node switched off should still work, just unguarded. The cost of that
        choice is that the guard is only as present as the node is, which
        ADR-009 records.
        """
        if not self._watching:
            raise RuntimeError(
                "fit_to_move needs watch_manipulability to have been called"
            )

        self._measure = None
        self.spin_for(self._measure_wait)

        if self._measure is None:
            self.get_logger().warn(
                f"Nothing is publishing manipulability, so the configuration "
                f"has not been checked before going on to {what}. Start "
                "cell_bringup/manipulability.launch.py to have it checked."
            )
            return True

        if self._measure.yoshikawa < self._threshold:
            self.get_logger().error(
                f"Refusing to {what}: manipulability "
                f"{self._measure.yoshikawa:.5f} against a floor of "
                f"{self._threshold:.5f}, condition number "
                f"{self._measure.condition_number:.1f}. A straight line from "
                "here runs through the inverse Jacobian and would ask for very "
                "large joint speeds."
            )
            return False

        self.get_logger().info(
            f"Manipulability {self._measure.yoshikawa:.5f}, condition number "
            f"{self._measure.condition_number:.1f}. Fit to {what}."
        )
        return True

    def send_goal(self, client, goal, what: str):
        """Send one goal to an action server and wait for its result.

        Returns the action's own result message, or None if the server
        refused the goal or never answered. The result is not interpreted
        here, because the three actions this cell uses do not agree on what a
        result looks like: MoveGroup and ExecuteTrajectory carry an error
        code, and GripperCommand carries a position and a stall flag.
        """
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().error(f"The server rejected the {what}.")
            return None

        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        outcome = result.result()
        if outcome is None:
            self.get_logger().error(f"No result came back from the {what}.")
            return None
        return outcome.result

    def moveit_action(self, client, goal, what: str):
        """Send a goal to one of MoveIt's actions and check its error code.

        For MoveGroup and ExecuteTrajectory, which both report success the
        same way. The gripper does not, and uses send_goal directly.

        Returns the result on success and None on failure, rather than a flag,
        because a caller sometimes wants what else the result carries: homing
        reports the planning time out of it.
        """
        result = self.send_goal(client, goal, what)
        if result is None:
            return None
        code = result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f"The {what} failed: {describe(code)}")
            return None
        return result

    def hold(self, name: str, weight: float = 0.0) -> bool:
        """Hand the workpiece from the world to the robot.

        Until this happens the planner sees a gripper closed around an
        obstacle, which is a collision, and refuses to move the arm at all.
        Afterwards the object travels with the tip link and is checked against
        the table and the arm but not against the fingers holding it.
        """
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [
            to_attached_object(name, self.tip_link, self.gripper_links, weight)
        ]
        if not apply_scene(self, scene, self.server_timeout):
            self.get_logger().error(f"Could not attach {name!r} to {self.tip_link!r}")
            return False
        self.get_logger().info(
            f"{name!r} is attached to {self.tip_link!r} and travels with the arm "
            f"from here, at {weight:.3f} kg."
        )
        return True

    def let_go(self, name: str) -> bool:
        """Hand the workpiece back to the world, where the robot left it."""
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [
            to_attached_object(name, self.tip_link, (), detach=True)
        ]
        if not apply_scene(self, scene, self.server_timeout):
            self.get_logger().error(f"Could not detach {name!r}")
            return False
        self.get_logger().info(
            f"{name!r} is not attached to the arm any more. The planner has "
            "it back in the world, in mid-air where the robot was holding it."
        )
        return True

    def require_in_scene(self, *names: str) -> bool:
        """Refuse unless the planner already knows about these objects.

        The motion nodes used to put the workpiece in the scene themselves.
        Two writers to one piece of global state is how a descent came to plan
        a collision-free path against a scene with nothing in it, so the
        writing belongs to scene_builder and what is left here is a question.
        """
        present = world_object_names(self, self.server_timeout)
        if present is None:
            return False

        absent = missing_objects(names, present)
        if absent:
            listed = ", ".join(repr(n) for n in absent)
            self.get_logger().error(
                f"The planning scene does not hold {listed}, so planning would "
                "ignore it entirely. Run this first:\n"
                "    ros2 run cell_task scene_builder"
            )
            return False

        self.get_logger().info(
            f"The planning scene holds {len(names)} object(s) this node needs, "
            f"out of {len(present)} in the world."
        )
        return True


def run_node(factory, unusable_configuration=(), argv=None) -> int:
    """Start a node, run it, and shut down cleanly whatever happens.

    The same fifteen lines sat at the bottom of all three motion nodes. The
    exceptions a node raises when its configuration cannot be used are passed
    in as a class or a tuple of them, because each node validates a different
    thing and the message should say which. `argv` is passed through to
    rclpy.init so that --ros-args still reaches the node.

    Exit codes follow the convention the launch files document: 2 means the
    configuration is unusable, so nothing was attempted.
    """
    rclpy.init(args=argv)
    try:
        node = factory()
    except unusable_configuration as error:
        print(f"{factory.__name__}: the configuration is unusable: {error}")
        rclpy.shutdown()
        return 2
    try:
        return node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
