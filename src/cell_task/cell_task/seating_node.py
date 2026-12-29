"""Where the part sits between the jaws, measured while the arm holds it.

The benchmark compares two physics engines, and the quantity it would most like
to compare is where the part ends up after a lift. That quantity cannot be used
as it stands. Six runs of the same sequence under the same engine put the part
within a micrometre of the same place along x and spread half a millimetre along
z, and the spread is not noise: the runs fall into two groups according to
whether the part slipped about two millimetres sideways while the jaws closed,
and the groups sit about 520 micrometres apart. A world coordinate is the sum of
where the arm went and how the part came to rest in the fingers, and a sum
cannot be compared when only one of its terms is under test.

This node divides the two. It reads where the tool is from TF and where the part
is from the simulator, at a moment when nothing is moving, and reports the part
in the tool's own frame. That number is the seating, with the arm's motion taken
out of it; the tool's pose in the world, reported alongside, is the motion with
the part taken out of it.

Two sources rather than one, and both on purpose
------------------------------------------------
`grasp_link` is a frame on a fixed joint, and Gazebo collapses fixed joints, so
the simulator has never heard of it and `gz model` cannot be asked. TF has it,
because `robot_state_publisher` publishes the whole chain from the description.

The part is the other way round. TF does not carry it, and the planning scene
holds only where MoveIt believes it to be, which while it is being carried is
wherever it was attached rather than where the physics has it. Reading the
simulator is the point: the question is what the engine did, not what the
planner assumed.

What the seating line reports
-----------------------------
The position is the part's, in the tool's own frame. The orientation is not: it
is how far the part is from sitting square, with the expected turn divided out.
A tool pointing down differs from a squarely held part by a half turn, so
reporting the angle as it comes would put every good measurement near pi and
turn a two-milliradian roll the other way into an apparent change of six
thousand, which is the one thing an instrument must not do. Square reads zero.

Where the frames come from
--------------------------
All four of them from `declare_workpiece`, which is where the rest of this
package gets them, so that there is one name for each and `cell.yaml` can set
them: the part is `object_name`, the world is `frame`, the tool is `tip_link`
and the expected turn follows `grasp_yaw`. Run it through
`cell_bringup/seating.launch.py`, which passes that file. Run bare, `tip_link`
falls back to the flange rather than the jaws, which is why every line this node
prints names the frames it measured in.

The arm is stationary when this runs, so reading the two a moment apart is
sound. It needs the bring-up and the simulation, and no planner.

Exit codes: 0 a measurement was taken, 1 one of the two readings could not be
had, 2 the configuration is unusable.
"""

from __future__ import annotations

import subprocess
from typing import Optional

import rclpy
from tf2_ros import Buffer, TransformException, TransformListener

from cell_task.cell_node import CellNode, run_node
from cell_task.gazebo import UnknownBody, model_pose, model_pose_argv
from cell_task.grasp import top_down_orientation
from cell_task.pose import Pose, conjugate, reading, relative, residual

#: How long to spin before asking TF again, in seconds.
LOOK_AGAIN_AFTER = 0.25


class SeatingNode(CellNode):
    """Reports the part in the tool's frame, and both poses in the world."""

    def __init__(self) -> None:
        super().__init__("seating_node")
        self.grasp = self.declare_workpiece()
        #: Free text put in every line, so a run can be found in the record.
        self.label = str(self.declare_parameter("label", "").value)
        #: Measured, not guessed. A freshly started process took 5.0 s to be
        #: given the latched /tf_static on this machine, which is exactly what
        #: the first guess allowed, so the instrument failed at the boundary
        #: rather than working with no margin. Three times that.
        self.tf_seconds = float(self.declare_parameter("tf_seconds", 15.0).value)
        self.gz_seconds = float(self.declare_parameter("gz_seconds", 10.0).value)

        if self.tf_seconds <= 0.0 or self.gz_seconds <= 0.0:
            raise ValueError("the waits have to be positive")

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def tool_in_world(self) -> Optional[Pose]:
        """The tool frame, from TF, once the buffer has heard enough to say."""
        waited = 0.0
        last: Optional[TransformException] = None
        while waited < self.tf_seconds:
            self.spin_for(LOOK_AGAIN_AFTER)
            waited += LOOK_AGAIN_AFTER
            try:
                found = self.buffer.lookup_transform(
                    self.frame, self.tip_link, rclpy.time.Time()
                )
            except TransformException as error:
                last = error
                continue
            where = found.transform.translation
            turn = found.transform.rotation
            return Pose(
                (where.x, where.y, where.z), (turn.x, turn.y, turn.z, turn.w)
            )

        self.get_logger().error(
            f"TF never offered {self.tip_link!r} in {self.frame!r} within "
            f"{self.tf_seconds:.1f} s. Is the bring-up running? The last thing "
            f"it said was: {last}"
        )
        return None

    def body_in_world(self) -> Optional[Pose]:
        """The part, from the simulator, as it actually has it."""
        try:
            finished = subprocess.run(
                model_pose_argv(self.object_name),
                capture_output=True,
                text=True,
                timeout=self.gz_seconds,
            )
        except FileNotFoundError:
            self.get_logger().error(
                "`gz` is not on PATH, so the part cannot be read. It is part of "
                "the Gazebo install this cell already depends on."
            )
            return None
        except subprocess.TimeoutExpired:
            self.get_logger().error(
                "`gz model` did not come back. Is the simulation running?"
            )
            return None

        try:
            position, rpy = model_pose(finished.stdout)
        except UnknownBody as error:
            said = finished.stdout.strip() or finished.stderr.strip() or "nothing"
            self.get_logger().error(
                f"Gazebo reported no pose for {self.object_name!r}: {error} "
                f"It said: {said}"
            )
            return None

        return Pose.from_rpy(position, rpy)

    def run(self) -> int:
        tool = self.tool_in_world()
        if tool is None:
            return 1

        body = self.body_in_world()
        if body is None:
            return 1

        seated = relative(tool, body)
        square = Pose(
            seated.position,
            residual(
                conjugate(top_down_orientation(self.grasp.yaw)), seated.orientation
            ),
        )

        where = f" [{self.label}]" if self.label else ""
        say = self.get_logger().info
        say(f"{self.tip_link} in {self.frame}{where}: {reading(tool)}")
        say(f"{self.object_name} in {self.frame}{where}: {reading(body)}")
        say(f"SEATING {self.object_name} in {self.tip_link}{where}: {reading(square)}")
        return 0


def main(argv=None) -> int:
    return run_node(SeatingNode, (ValueError,), argv)
