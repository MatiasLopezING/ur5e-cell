import math

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs")
pytest.importorskip("cell_kinematics")

from moveit_msgs.msg import MoveItErrorCodes  # noqa: E402
from shape_msgs.msg import SolidPrimitive  # noqa: E402

from cell_task.approach_node import _describe, build_pose_goal  # noqa: E402
from cell_task.grasp import Grasp  # noqa: E402

CUBE = Grasp(
    object_centre=(0.60, 0.0, 0.025),
    object_size=(0.05, 0.05, 0.05),
    approach_height=0.12,
)


def _goal(pos_tol=0.005, rot_tol=0.05):
    return build_pose_goal(CUBE, "ur_manipulator", "tool0", pos_tol, rot_tol,
                           10.0, 0.3, 0.3)


def test_the_goal_says_where_and_which_way_not_which_joints():
    c = _goal().request.goal_constraints[0]
    assert len(c.position_constraints) == 1
    assert len(c.orientation_constraints) == 1
    assert len(c.joint_constraints) == 0


def test_both_constraints_apply_to_the_tool_in_the_scene_frame():
    c = _goal().request.goal_constraints[0]
    for constraint in (c.position_constraints[0], c.orientation_constraints[0]):
        assert constraint.link_name == "tool0"
        assert constraint.header.frame_id == "world"
        assert constraint.weight == pytest.approx(1.0)


# A planner asked to hit a point exactly never finishes, so the tolerance has
# to become a volume. It is a box centred on the target, with sides twice the
# tolerance so the tolerance is the half width.
def test_the_position_tolerance_becomes_a_box_around_the_target():
    region = _goal(pos_tol=0.005).request.goal_constraints[0] \
        .position_constraints[0].constraint_region
    primitive = region.primitives[0]
    assert primitive.type == SolidPrimitive.BOX
    assert list(primitive.dimensions) == pytest.approx([0.01, 0.01, 0.01])

    pose = region.primitive_poses[0]
    assert (pose.position.x, pose.position.y, pose.position.z) == pytest.approx(
        (0.60, 0.0, 0.17)
    )
    # The region is a box in space; an all-zero quaternion is not a rotation.
    assert pose.orientation.w == pytest.approx(1.0)


def test_the_target_is_the_approach_point_not_the_object():
    pose = _goal().request.goal_constraints[0].position_constraints[0] \
        .constraint_region.primitive_poses[0]
    assert pose.position.z == pytest.approx(0.17)
    assert pose.position.z - CUBE.top_of_object == pytest.approx(0.12)


def test_the_tool_is_asked_to_point_straight_down():
    q = _goal().request.goal_constraints[0].orientation_constraints[0].orientation
    assert (q.x, q.y, q.z, q.w) == pytest.approx((1.0, 0.0, 0.0, 0.0))
    assert math.hypot(q.x, q.y, q.z, q.w) == pytest.approx(1.0)


def test_the_orientation_tolerance_is_applied_about_every_axis():
    o = _goal(rot_tol=0.05).request.goal_constraints[0].orientation_constraints[0]
    assert o.absolute_x_axis_tolerance == pytest.approx(0.05)
    assert o.absolute_y_axis_tolerance == pytest.approx(0.05)
    assert o.absolute_z_axis_tolerance == pytest.approx(0.05)


def test_the_diffs_that_keep_the_scene_and_the_start_state_intact():
    goal = _goal()
    assert goal.request.start_state.is_diff is True
    assert goal.planning_options.planning_scene_diff.is_diff is True
    assert goal.planning_options.planning_scene_diff.robot_state.is_diff is True
    assert goal.planning_options.plan_only is False


def test_error_codes_are_reported_by_name():
    assert "GOAL_IN_COLLISION" in _describe(MoveItErrorCodes.GOAL_IN_COLLISION)
    assert "NO_IK_SOLUTION" in _describe(MoveItErrorCodes.NO_IK_SOLUTION)
    assert "UNKNOWN" in _describe(-99999999)
