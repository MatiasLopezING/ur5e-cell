"""The shared behaviour of the motion nodes.

The error-code description used to be tested three times, once in each node's
test file, because the function existed three times. It exists once now.
"""

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs")
pytest.importorskip("cell_kinematics")

from moveit_msgs.msg import MoveItErrorCodes  # noqa: E402

from cell_task.cell_node import describe  # noqa: E402


def test_a_known_code_is_named():
    assert "SUCCESS" in describe(MoveItErrorCodes.SUCCESS)
    assert "PLANNING_FAILED" in describe(MoveItErrorCodes.PLANNING_FAILED)
    assert "NO_IK_SOLUTION" in describe(MoveItErrorCodes.NO_IK_SOLUTION)
    assert "GOAL_IN_COLLISION" in describe(MoveItErrorCodes.GOAL_IN_COLLISION)


def test_the_number_is_kept_alongside_the_name():
    assert str(MoveItErrorCodes.NO_IK_SOLUTION) in describe(
        MoveItErrorCodes.NO_IK_SOLUTION
    )


# A code MoveIt never defined must still produce something a person can read,
# because the message is usually all a failing run leaves behind.
def test_an_unknown_code_is_still_readable():
    for bad in (-12345, -99999999, -7777777):
        assert "UNKNOWN" in describe(bad)
        assert str(bad) in describe(bad)
