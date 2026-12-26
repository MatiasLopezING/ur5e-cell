"""The task node's own decisions, with the ROS parts taken out.

What is worth testing here is not that it can talk to MoveIt — the single-step
nodes already exercise the same goal builders through the same base class —
but the two judgements this file makes that nothing else does: which steps the
cell can perform, and how to read a gripper result.
"""

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs")
pytest.importorskip("control_msgs")
pytest.importorskip("cell_kinematics")

from cell_task.task import Step  # noqa: E402
from cell_task.task_node import IMPLEMENTED  # noqa: E402


def test_the_implemented_steps_are_a_prefix_of_the_sequence():
    """They must be the first steps, not a scattered subset.

    The cell stops at the first step it cannot perform, so a gap in the middle
    would mean it stops before something it could actually do.
    """
    order = [s for s in Step if s not in (Step.IDLE, Step.DONE, Step.FAILED)]
    assert list(IMPLEMENTED) == order[: len(IMPLEMENTED)]


def test_homing_is_among_them_and_comes_first():
    assert IMPLEMENTED[0] is Step.HOME


def test_the_unimplemented_steps_are_the_rest_of_milestone_four():
    missing = [
        s for s in Step
        if s not in IMPLEMENTED and s not in (Step.IDLE, Step.DONE, Step.FAILED)
    ]
    assert missing == [Step.TRANSFER, Step.RELEASE, Step.RETREAT]


def test_lifting_is_the_last_thing_the_cell_can_do_today():
    assert IMPLEMENTED[-1] is Step.LIFT


# The lift is the first motion planned with the workpiece attached, so the
# grasp has to come immediately before it: there is no step in between that
# could hand the object over.
def test_the_grasp_comes_immediately_before_the_lift():
    assert IMPLEMENTED.index(Step.GRASP) + 1 == IMPLEMENTED.index(Step.LIFT)
