"""Drive the pick-and-place sequence end to end.

`task.py` decides what runs after what and what a failure means. It has no
ROS in it and never will. This file is the other half: it executes one step
when asked and reports an Outcome, and it is deliberately thin, because
everything it needs already exists.

Homing, the approach and the descent are not reimplemented here. Their goal
messages come from the same `build_goal`, `build_pose_goal` and
`build_cartesian_request` the single-step nodes use, and they are sent through
the same `moveit_action` on the shared base. Running one step on its own and
running it inside the sequence therefore exercise the same code.

    ros2 launch cell_bringup task.launch.py
    ros2 launch cell_bringup task.launch.py stop_after:=DESCEND

The sequence runs to `stop_after` and reports success there. Every step of the
cycle is implemented, so the default runs the whole of it: home, locate,
approach, descend, grasp, lift, transfer, release, retreat. A step the cell
cannot perform is still refused by name rather than faked, which is what keeps
milestone 6 honest when perception adds one.
"""

from __future__ import annotations

from typing import Optional

from control_msgs.action import GripperCommand
from rclpy.action import ActionClient

import rclpy
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.srv import GetCartesianPath

from cell_task.approach_node import build_pose_goal
from cell_task.cell_node import CellNode, run_node
from cell_task.straight_line import InvalidLine, StraightLine
from cell_task.descent_node import CARTESIAN_SERVICE, EXECUTE_ACTION, build_cartesian_request
from cell_task.grasp import Grasp, InvalidGrasp
from cell_task.home_node import build_goal
from cell_task.homing import HomePose, InvalidHomePose
from cell_task.task import Outcome, PickPlaceTask, Step

GRIPPER_ACTION = "/gripper_controller/gripper_cmd"

#: The steps this cell can perform. The whole sequence, as of the cycle being
#: closed; the tuple stays because the driver loop refuses an unknown step by
#: name rather than faking it, and milestone 6 will add steps before LOCATE.
IMPLEMENTED = (
    Step.HOME,
    Step.LOCATE,
    Step.APPROACH,
    Step.DESCEND,
    Step.GRASP,
    Step.LIFT,
    Step.TRANSFER,
    Step.RELEASE,
    Step.RETREAT,
)


class TaskNode(CellNode):
    def __init__(self) -> None:
        super().__init__("task_node")

        self.grasp = self.declare_workpiece()
        self.declare_scaling(0.3)
        self.watch_manipulability()

        self._planning_time = float(self.declare_parameter("planning_time", 10.0).value)
        self._tolerance = float(self.declare_parameter("goal_tolerance", 0.001).value)
        self._pos_tol = float(self.declare_parameter("position_tolerance", 0.005).value)
        self._rot_tol = float(
            self.declare_parameter("orientation_tolerance", 0.05).value
        )
        self._clearance = float(self.declare_parameter("grasp_clearance", 0.01).value)
        self._max_step = float(self.declare_parameter("cartesian_max_step", 0.005).value)
        self._min_fraction = float(
            self.declare_parameter("cartesian_min_fraction", 0.99).value
        )
        self._jump = float(self.declare_parameter("revolute_jump_threshold", 0.5).value)
        self._grip = float(self.declare_parameter("grip_position", 0.023).value)
        self._open = float(self.declare_parameter("grip_open", 0.04).value)
        self._lift_height = float(self.declare_parameter("lift_height", 0.10).value)
        self._object_mass = float(self.declare_parameter("object_mass", 0.125).value)
        self._grip_effort = float(self.declare_parameter("grip_effort", 50.0).value)
        self._stop_after = str(
            self.declare_parameter("stop_after", "RETREAT").value
        ).upper()

        self.home = HomePose.from_sequence(
            self.declare_parameter(
                "home_pose", [0.0, -1.2217, 1.4835, -1.6144, -1.5708, 0.0]
            ).value
        )

        gx, gy, gz = self.grasp.grasp_point
        self.descent = StraightLine(
            start=self.grasp.approach_point,
            end=(gx, gy, gz + self._clearance),
            max_step=self._max_step,
            min_fraction=self._min_fraction,
        )

        lx, ly, lz = self.descent.end
        self.lift = StraightLine(
            start=self.descent.end,
            end=(lx, ly, lz + self._lift_height),
            max_step=self._max_step,
            min_fraction=self._min_fraction,
        )

        # The same object, set down the same way, somewhere else. Size, the
        # approach height and the yaw come from the pick rather than from new
        # parameters: a second set would be a second opinion about one part.
        # Grasp validates reach on construction, so a place outside the arm's
        # usable band is refused here with a readable message rather than by
        # the planner three motions later.
        self.place = Grasp(
            object_centre=tuple(
                self.declare_parameter("place_centre", [0.60, 0.25, 0.025]).value
            ),
            object_size=self.grasp.object_size,
            approach_height=self.grasp.approach_height,
            yaw=self.grasp.yaw,
            frame=self.frame,
        )

        px, py, pz = self.place.grasp_point
        self.set_down = StraightLine(
            start=self.place.approach_point,
            end=(px, py, pz + self._clearance),
            max_step=self._max_step,
            min_fraction=self._min_fraction,
        )

        sx, sy, sz = self.set_down.end
        self.retreat = StraightLine(
            start=self.set_down.end,
            end=(sx, sy, sz + self._lift_height),
            max_step=self._max_step,
            min_fraction=self._min_fraction,
        )

        self._move = ActionClient(self, MoveGroup, "move_action")
        self._execute = ActionClient(self, ExecuteTrajectory, EXECUTE_ACTION)
        self._gripper = ActionClient(self, GripperCommand, GRIPPER_ACTION)
        self._cartesian = self.create_client(GetCartesianPath, CARTESIAN_SERVICE)

    # ---------------------------------------------------------------- steps

    def _home(self) -> Outcome:
        if not self._move.wait_for_server(timeout_sec=self.server_timeout):
            return Outcome(False, "move_group never answered on 'move_action'")
        goal = build_goal(
            self.home, self.group_name, self.tf_prefix, self._tolerance,
            self._planning_time, self.velocity_scaling, self.acceleration_scaling,
        )
        if self.moveit_action(self._move, goal, "move home") is None:
            return Outcome(False, "the move home did not complete")
        return Outcome(True)

    def _locate(self) -> Outcome:
        """With no camera, locating the part means the planner holding it.

        Milestone 6 replaces this with a measurement. Until then the pose is
        configuration, and the honest check is that something put it in the
        planner's world, because a plan made against an empty world avoids
        nothing.
        """
        if not self.require_in_scene(self.object_name):
            return Outcome(False, f"the planning scene does not hold {self.object_name!r}")
        return Outcome(True)

    def _approach(self) -> Outcome:
        goal = build_pose_goal(
            self.grasp, self.group_name, self.tip_link, self._pos_tol, self._rot_tol,
            self._planning_time, self.velocity_scaling, self.acceleration_scaling,
        )
        if self.moveit_action(self._move, goal, "approach") is None:
            return Outcome(False, "the approach did not complete")
        if not self.fit_to_move("descend from the pose it arrived in"):
            return Outcome(False, "arrived in a configuration too poor to descend from")
        return Outcome(True)

    def _straight(self, line: StraightLine, what: str, orientation=None) -> Outcome:
        """Solve and execute one straight line.

        All four of this cell's straight moves come through here: down onto
        the part, up with it, down again over the place, and up away from it.
        The geometry does not care which way the tool travels, so neither does
        this. What differs is the sentence in a refusal, which is `what`, and
        the orientation the tool holds along the way, which defaults to the
        pick's because three of the four are the pick's.
        """
        if orientation is None:
            orientation = self.grasp.orientation
        if not self._cartesian.wait_for_service(timeout_sec=self.server_timeout):
            return Outcome(False, f"{CARTESIAN_SERVICE} never answered")

        request = build_cartesian_request(
            line, orientation, self.frame, self.group_name,
            self.tip_link, self.velocity_scaling, self.acceleration_scaling, self._jump,
        )
        future = self._cartesian.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.server_timeout * 2)
        response = future.result()
        if response is None:
            return Outcome(False, "the Cartesian path service never answered")

        fraction = response.fraction
        if not line.accepts(fraction):
            return Outcome(
                False,
                f"only {fraction * 100:.1f} % of the {what} solved, "
                f"{line.shortfall(fraction) * 100:.1f} cm short of the end",
            )

        self.get_logger().info(f"Solved {fraction * 100:.1f} % of the {what}.")
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        if self.moveit_action(self._execute, goal, what) is None:
            return Outcome(False, f"the {what} did not execute")
        return Outcome(True)

    def _descend(self) -> Outcome:
        return self._straight(self.descent, "descent")

    def _lift(self) -> Outcome:
        """Take the workpiece up, with it now part of the robot.

        This is the first motion the planner checks with the object attached,
        so it is also the first one that can fail because of what the arm is
        carrying rather than because of where the arm is.
        """
        return self._straight(self.lift, "lift")

    def _transfer(self) -> Outcome:
        """Carry the workpiece over the place, planning with it attached.

        The first move whose plan has to find room for the part as well as for
        the arm, over a distance rather than straight up. If the place is
        somewhere the arm can reach but not while holding something, this is
        the step that says so.
        """
        goal = build_pose_goal(
            self.place, self.group_name, self.tip_link, self._pos_tol, self._rot_tol,
            self._planning_time, self.velocity_scaling, self.acceleration_scaling,
        )
        if self.moveit_action(self._move, goal, "transfer") is None:
            return Outcome(False, "the transfer did not complete")
        if not self.fit_to_move("set the workpiece down from the pose it arrived in"):
            return Outcome(False, "arrived over the place too poorly conditioned to descend")
        return Outcome(True)

    def _release(self) -> Outcome:
        """Set the workpiece down, open the jaws, and hand it back to the world.

        Lowering belongs to this step rather than to one of its own. Opening
        the jaws from the transfer height would drop the part the whole
        approach height, and a part that bounces is not a part that was
        placed. Coming down to the same clearance the grasp used leaves it
        resting on the table before anything lets go of it, so the release is
        a release and not a fall.

        The detach needs no correction afterwards. MoveIt puts a detached
        object back into the world wherever the robot is holding it, and the
        robot is holding it exactly over the place.
        """
        outcome = self._straight(self.set_down, "set-down", self.place.orientation)
        if not outcome.ok:
            return outcome

        goal = GripperCommand.Goal()
        goal.command.position = self._open
        goal.command.max_effort = self._grip_effort
        result = self.send_goal(self._gripper, goal, "release")
        if result is None:
            return Outcome(False, "the gripper never reported back")

        self.get_logger().info(
            f"Jaws at {result.position:.4f} m per finger "
            f"({result.position * 2000:.1f} mm aperture), open around the part."
        )
        if not self.let_go(self.object_name):
            return Outcome(False, "the workpiece could not be handed back to the world")
        return Outcome(True)

    def _retreat(self) -> Outcome:
        """Up and clear of the part, then back to the pose the cycle began in.

        The straight line first, because the jaws are open around the part and
        a planned move from here could sweep them through it. Home second, and
        through the same `_home` the sequence starts with, so the cell has one
        description of where safe is rather than two that can drift.
        """
        outcome = self._straight(self.retreat, "retreat", self.place.orientation)
        if not outcome.ok:
            return outcome
        return self._home()

    def _grasp(self) -> Outcome:
        """Close on the part, and read the result as evidence rather than status.

        A gripper that reaches the position it was commanded has closed on
        nothing: the command is deliberately tighter than the part, so meeting
        the part is what stops it. `stalled` means exerting full effort and
        not moving, which is what holding something looks like. So a grasp
        that reports `reached_goal` and no stall has failed even though the
        action succeeded.
        """
        if not self._gripper.wait_for_server(timeout_sec=self.server_timeout):
            return Outcome(False, f"{GRIPPER_ACTION} never answered")

        goal = GripperCommand.Goal()
        goal.command.position = self._grip
        goal.command.max_effort = self._grip_effort
        result = self.send_goal(self._gripper, goal, "grasp")
        if result is None:
            return Outcome(False, "the gripper never reported back")

        self.get_logger().info(
            f"Gripper at {result.position:.4f} m per finger "
            f"({result.position * 2000:.1f} mm aperture), {result.effort:.1f} N, "
            f"stalled={result.stalled}, reached_goal={result.reached_goal}"
        )
        if result.stalled:
            if not self.hold(self.object_name, self._object_mass):
                return Outcome(False, "the workpiece could not be attached to the arm")
            return Outcome(True)
        if result.reached_goal:
            return Outcome(
                False,
                f"the fingers closed to {self._grip:.4f} m without meeting anything, "
                "so there was nothing between them",
            )
        return Outcome(False, "the gripper neither stalled nor reached its goal")

    # ------------------------------------------------------------ the driver

    def _handler(self, step: Step):
        return {
            Step.HOME: self._home,
            Step.LOCATE: self._locate,
            Step.APPROACH: self._approach,
            Step.DESCEND: self._descend,
            Step.GRASP: self._grasp,
            Step.LIFT: self._lift,
            Step.TRANSFER: self._transfer,
            Step.RELEASE: self._release,
            Step.RETREAT: self._retreat,
        }.get(step)

    def run(self) -> int:
        task = PickPlaceTask()
        stop_after: Optional[Step] = next(
            (s for s in Step if s.name == self._stop_after), None
        )
        if stop_after is None:
            self.get_logger().error(
                f"stop_after={self._stop_after!r} is not a step. One of: "
                + ", ".join(s.name for s in IMPLEMENTED)
            )
            return 2

        task.advance(Outcome(True))          # IDLE is not a step, it is a start

        while not task.finished:
            step = task.step
            handler = self._handler(step)
            if handler is None:
                self.get_logger().warn(
                    f"{step.name} is not implemented yet. The cell can perform "
                    + ", ".join(s.name for s in IMPLEMENTED)
                    + ". Stopping here, which is milestone 4's remaining work."
                )
                return 0

            self.get_logger().info(f"--- {step.name}")
            outcome = handler()
            if not outcome.ok:
                task.advance(outcome)
                self.get_logger().error(f"{step.name} failed: {task.failure}")
                if task.holding_object:
                    self.get_logger().error(
                        "The gripper may be holding the workpiece. Open it before "
                        "moving the arm."
                    )
                return 1

            if step is stop_after:
                self.get_logger().info(
                    f"Reached {step.name} as asked. Sequence stopped there."
                )
                return 0
            task.advance(outcome)

        self.get_logger().info("Done.")
        return 0


def main(argv=None) -> int:
    return run_node(TaskNode, (InvalidGrasp, InvalidLine, InvalidHomePose), argv)


if __name__ == "__main__":
    raise SystemExit(main())
