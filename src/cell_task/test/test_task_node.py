"""The task node's own decisions, with the ROS parts taken out.

What is worth testing here is not that it can talk to MoveIt — the single-step
nodes already exercise the same goal builders through the same base class —
but the judgements this file makes that nothing else does: which steps the
cell can perform, and in what order they have to sit for the object to be in
the right hands at each one.
"""

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs")
pytest.importorskip("control_msgs")
pytest.importorskip("cell_kinematics")

from cell_task.task import PickPlaceTask, Outcome, Step  # noqa: E402
from cell_task.task_node import IMPLEMENTED  # noqa: E402

SEQUENCE = [s for s in Step if s not in (Step.IDLE, Step.DONE, Step.FAILED)]


def test_the_implemented_steps_are_a_prefix_of_the_sequence():
    """They must be the first steps, not a scattered subset.

    The cell stops at the first step it cannot perform, so a gap in the middle
    would mean it stops before something it could actually do. This held when
    only six steps existed and still has to hold when milestone 6 adds one.
    """
    assert list(IMPLEMENTED) == SEQUENCE[: len(IMPLEMENTED)]


def test_homing_is_among_them_and_comes_first():
    assert IMPLEMENTED[0] is Step.HOME


def test_the_whole_cycle_is_implemented():
    assert list(IMPLEMENTED) == SEQUENCE


def test_retreating_is_the_last_thing_the_cycle_does():
    assert IMPLEMENTED[-1] is Step.RETREAT


# The lift is the first motion planned with the workpiece attached, so the
# grasp has to come immediately before it: there is no step in between that
# could hand the object over.
def test_the_grasp_comes_immediately_before_the_lift():
    assert IMPLEMENTED.index(Step.GRASP) + 1 == IMPLEMENTED.index(Step.LIFT)


def test_the_part_is_carried_from_the_grasp_to_the_release_and_no_further():
    """The three steps that plan with the object attached, and only those.

    Getting this wrong in either direction is a real failure rather than a
    tidiness problem. Too early and the planner sees a gripper closed around
    an obstacle and refuses to move at all; too late and the part is planned
    around as though it were still sitting on the table while the arm carries
    it across the cell.
    """
    task = PickPlaceTask()
    carrying = []
    task.advance(Outcome(True))
    while not task.finished:
        if task.holding_object:
            carrying.append(task.step)
        task.advance(Outcome(True))
    assert carrying == [Step.GRASP, Step.LIFT, Step.TRANSFER]


def test_the_release_cannot_come_before_the_transfer():
    """Letting go before the part is over the place drops it where it was."""
    assert IMPLEMENTED.index(Step.TRANSFER) < IMPLEMENTED.index(Step.RELEASE)
    assert IMPLEMENTED.index(Step.RELEASE) < IMPLEMENTED.index(Step.RETREAT)
