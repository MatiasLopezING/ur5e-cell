import pytest

pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs")
pytest.importorskip("cell_kinematics")

from moveit_msgs.msg import MoveItErrorCodes  # noqa: E402

from cell_task.descent import Descent  # noqa: E402
from cell_task.descent_node import _describe, build_cartesian_request  # noqa: E402
from cell_task.grasp import Grasp  # noqa: E402

GRASP = Grasp(
    object_centre=(0.60, 0.0, 0.025),
    object_size=(0.05, 0.05, 0.05),
    approach_height=0.12,
)
DESCENT = Descent(start=GRASP.approach_point, end=(0.60, 0.0, 0.06))


def _request(jump=0.5):
    return build_cartesian_request(
        DESCENT, GRASP.orientation, "world", "ur_manipulator", "tool0",
        0.15, 0.15, jump,
    )


# Only the end is a waypoint. Naming the start as well would fight with
# wherever the arm actually is when the service is called.
def test_the_line_is_given_by_its_end_alone():
    waypoints = _request().waypoints
    assert len(waypoints) == 1
    p = waypoints[0].position
    assert (p.x, p.y, p.z) == pytest.approx((0.60, 0.0, 0.06))


def test_the_tool_keeps_pointing_down_all_the_way_down():
    q = _request().waypoints[0].orientation
    assert (q.x, q.y, q.z, q.w) == pytest.approx((1.0, 0.0, 0.0, 0.0))


def test_the_request_names_the_group_the_link_and_the_frame():
    r = _request()
    assert r.group_name == "ur_manipulator"
    assert r.link_name == "tool0"
    assert r.header.frame_id == "world"
    assert r.start_state.is_diff is True


def test_the_line_is_interpolated_at_the_descent_resolution():
    assert _request().max_step == pytest.approx(DESCENT.max_step)


# A Cartesian path is solved waypoint by waypoint, and near a singularity two
# neighbouring points on the line can sit far apart in joint space. Executing
# that is a lurch. The absolute per-joint threshold makes the service truncate
# instead; the old scaling-factor form is left off because it says less.
def test_jump_detection_is_on_and_absolute():
    r = _request(jump=0.5)
    assert r.revolute_jump_threshold == pytest.approx(0.5)
    assert r.jump_threshold == pytest.approx(0.0)
    assert r.prismatic_jump_threshold == pytest.approx(0.0)


def test_collisions_are_avoided_and_the_speed_is_carried_through():
    r = _request()
    assert r.avoid_collisions is True
    assert r.max_velocity_scaling_factor == pytest.approx(0.15)
    assert r.max_acceleration_scaling_factor == pytest.approx(0.15)


def test_error_codes_are_reported_by_name():
    assert "NO_IK_SOLUTION" in _describe(MoveItErrorCodes.NO_IK_SOLUTION)
    assert "UNKNOWN" in _describe(-7777777)
