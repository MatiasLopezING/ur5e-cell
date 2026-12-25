import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs")

from moveit_msgs.msg import MoveItErrorCodes  # noqa: E402

from cell_task.home_node import build_goal, _describe  # noqa: E402
from cell_task.homing import JOINT_NAMES, HomePose  # noqa: E402

HOME = (0.0, -1.2217, 1.4835, -1.6144, -1.5708, 0.0)


def _goal(prefix=""):
    return build_goal(
        HomePose.from_sequence(HOME),
        group_name="ur_manipulator",
        prefix=prefix,
        tolerance=0.01,
        planning_time=10.0,
        velocity_scaling=0.3,
        acceleration_scaling=0.3,
    )


def test_one_joint_constraint_per_joint_in_kinematic_order():
    goal = _goal()
    assert len(goal.request.goal_constraints) == 1
    constraints = goal.request.goal_constraints[0].joint_constraints
    assert [c.joint_name for c in constraints] == list(JOINT_NAMES)
    assert constraints[2].position == pytest.approx(1.4835)
    assert constraints[2].tolerance_above == pytest.approx(0.01)
    assert constraints[2].tolerance_below == pytest.approx(0.01)


def test_the_prefix_reaches_the_constraints():
    constraints = _goal("left_").request.goal_constraints[0].joint_constraints
    assert constraints[0].joint_name == "left_shoulder_pan_joint"


# An empty start state only means "use the current one" when it is marked as a
# diff, and an unmarked empty scene is read as the whole scene, which wipes any
# obstacle already in it. Both have bitten this project once.
def test_the_diffs_that_keep_the_scene_and_the_start_state_intact():
    goal = _goal()
    assert goal.request.start_state.is_diff is True
    assert goal.planning_options.planning_scene_diff.is_diff is True
    assert goal.planning_options.planning_scene_diff.robot_state.is_diff is True


def test_the_goal_asks_for_execution_not_just_a_plan():
    assert _goal().planning_options.plan_only is False


def test_scaling_and_planning_budget_are_carried_through():
    request = _goal().request
    assert request.group_name == "ur_manipulator"
    assert request.allowed_planning_time == pytest.approx(10.0)
    assert request.max_velocity_scaling_factor == pytest.approx(0.3)
    assert request.max_acceleration_scaling_factor == pytest.approx(0.3)
    assert request.num_planning_attempts >= 1


def test_error_codes_are_reported_by_name():
    assert "SUCCESS" in _describe(MoveItErrorCodes.SUCCESS)
    assert "PLANNING_FAILED" in _describe(MoveItErrorCodes.PLANNING_FAILED)
    assert "UNKNOWN" in _describe(-12345)
