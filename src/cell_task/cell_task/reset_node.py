"""Put the cell back where a run starts, without restarting anything.

Running the sequence twice in a row fails the second time, and the reason is
not a bug. GRASP hands the workpiece to the robot, and MoveIt's attach removes
it from the planner's world; LOCATE then looks at a world with nothing in it
and refuses, which is correct. The advice it prints — run `scene_builder` —
does not help, because the object is not missing, it is held.

An experiment that costs five terminals to repeat does not get repeated. This
is what makes repeating it cheap:

    ros2 launch cell_bringup reset.launch.py
    ros2 launch cell_bringup task.launch.py

Four steps, in this order, each for a reason.

The workpiece is handed back to the world first, so the planner is never left
believing the robot carries something the jaws have already dropped. The jaws
open second, so the body is free before anything tries to move it. Then it is
left alone to fall and settle, because `set_pose` sets a pose and not a
velocity: a cube teleported while it is still falling arrives in the right
place carrying the wrong speed, and slides off the table a moment later. Only
then is it put back, in Gazebo and in the planning scene, from the same entry
in `cell.yaml` that spawned it, so the two descriptions cannot drift.

The arm is not moved. Homing is the sequence's own first step, and doing it
here as well would be a second opinion about where home is.

Exit codes: 0 the cell is back to its starting state, 1 something could not be
put back, 2 the configuration is unusable.
"""

from __future__ import annotations

import subprocess
import sys

from control_msgs.action import GripperCommand
from moveit_msgs.msg import PlanningScene
from rclpy.action import ActionClient

from cell_task.cell_node import CellNode, run_node
from cell_task.gazebo import InvalidPlacement, moved, set_pose_argv
from cell_task.scene import Box
from cell_task.scene_node import apply_scene, to_collision_object

GRIPPER_ACTION = "/gripper_controller/gripper_cmd"


class ResetNode(CellNode):
    def __init__(self) -> None:
        super().__init__("reset_node")

        # Declares the workpiece's name, size, centre and frame, and the
        # gripper's links. The grasp geometry it returns is not needed here:
        # nothing in a reset reaches for anything.
        self.declare_workpiece()
        self.object_size = tuple(
            float(v) for v in self.get_parameter("object_size").value
        )
        self.object_centre = tuple(
            float(v) for v in self.get_parameter("object_centre").value
        )

        self.world = self.declare_parameter("world", "empty").value
        self.open_to = float(self.declare_parameter("grip_open", 0.04).value)
        self.effort = float(self.declare_parameter("grip_effort", 50.0).value)
        self.settle = float(self.declare_parameter("settle_seconds", 2.0).value)

        self._gripper = ActionClient(self, GripperCommand, GRIPPER_ACTION)

    def run(self) -> int:
        if not self.let_go(self.object_name):
            return 1
        if not self._open_jaws():
            return 1

        self.get_logger().info(
            f"Letting the workpiece fall and settle for {self.settle:.1f} s "
            "before moving it, since a pose can be set and a speed cannot."
        )
        self.spin_for(self.settle)

        if not self._put_it_back():
            return 1
        if not self._tell_the_planner():
            return 1

        self.get_logger().info("The cell is back where a run starts.")
        return 0

    def _open_jaws(self) -> bool:
        """Open the gripper, so the body is free before anything moves it."""
        if not self._gripper.wait_for_server(timeout_sec=self.server_timeout):
            self.get_logger().error(f"{GRIPPER_ACTION} never answered")
            return False

        goal = GripperCommand.Goal()
        goal.command.position = self.open_to
        goal.command.max_effort = self.effort
        result = self.send_goal(self._gripper, goal, "opening")
        if result is None:
            return False

        self.get_logger().info(
            f"Jaws at {result.position:.4f} m per finger "
            f"({result.position * 2000:.1f} mm aperture)."
        )
        return True

    def _put_it_back(self) -> bool:
        """Move the body in Gazebo, through the simulator's own client."""
        try:
            argv = set_pose_argv(self.world, self.object_name, self.object_centre)
        except InvalidPlacement as unusable:
            self.get_logger().error(str(unusable))
            return False

        try:
            finished = subprocess.run(
                argv, capture_output=True, text=True, timeout=10.0
            )
        except FileNotFoundError:
            self.get_logger().error(
                "`gz` is not on PATH, so the body cannot be moved. It is part "
                "of the Gazebo install this cell already depends on."
            )
            return False
        except subprocess.TimeoutExpired:
            self.get_logger().error(
                "`gz service` did not come back. Is the simulation running?"
            )
            return False

        if not moved(finished.stdout):
            said = finished.stdout.strip() or finished.stderr.strip() or "nothing"
            self.get_logger().error(
                f"Gazebo did not move {self.object_name!r} in world "
                f"{self.world!r}, and said: {said}"
            )
            return False

        x, y, z = self.object_centre
        self.get_logger().info(
            f"Gazebo has {self.object_name!r} back on the table at "
            f"({x:.3f}, {y:.3f}, {z:.3f})."
        )
        return True

    def _tell_the_planner(self) -> bool:
        """Put the same box back in the planning scene, at the same place.

        An ADD on a name the scene already holds replaces it, so this is also
        what undoes the detach above: MoveIt puts a detached object back into
        the world wherever the robot was holding it, which is in mid-air.
        """
        box = Box(
            name=self.object_name,
            size=self.object_size,
            centre=self.object_centre,
            frame=self.frame,
        )
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [to_collision_object(box)]

        if not apply_scene(self, scene, self.server_timeout):
            self.get_logger().error("The planning scene would not take the box back")
            return False

        self.get_logger().info(
            "The planner has been told the same, so the two worlds agree again "
            "about where the workpiece is."
        )
        return True


def main(argv=None) -> int:
    return run_node(ResetNode, (ValueError,), argv)


if __name__ == "__main__":
    sys.exit(main())
