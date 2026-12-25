import math

import pytest

from cell_task.grasp import (
    MAX_REACH,
    MIN_REACH,
    Grasp,
    InvalidGrasp,
    top_down_orientation,
)

#: The object cell.yaml places: a 5 cm cube on the floor, 0.60 m in front of
#: the base. That distance is not arbitrary: it is where the tool already
#: points at the home pose, and a straight descent from there costs about
#: three per cent of the fastest joint's limit.
CUBE = dict(object_centre=(0.60, 0.0, 0.025), object_size=(0.05, 0.05, 0.05),
            approach_height=0.12)


def test_the_grasp_point_is_the_top_face_not_the_centre():
    g = Grasp(**CUBE)
    assert g.top_of_object == pytest.approx(0.05)
    assert g.grasp_point == pytest.approx((0.60, 0.0, 0.05))


def test_the_approach_point_sits_straight_above_the_grasp():
    g = Grasp(**CUBE)
    assert g.approach_point == pytest.approx((0.60, 0.0, 0.17))
    assert g.approach_point[0] == g.grasp_point[0]
    assert g.approach_point[1] == g.grasp_point[1]
    assert g.descent == pytest.approx(0.12)


def test_a_top_down_grasp_points_the_tool_straight_down():
    # A half turn about x has a zero scalar part and sends z to -z.
    x, y, z, w = top_down_orientation()
    assert (x, y, z, w) == pytest.approx((1.0, 0.0, 0.0, 0.0))


def test_yaw_spins_the_tool_without_lifting_it():
    for yaw in (0.0, math.pi / 4, math.pi / 2, math.pi, -math.pi / 3):
        x, y, z, w = top_down_orientation(yaw)
        assert math.hypot(x, y, z, w) == pytest.approx(1.0)
        assert z == pytest.approx(0.0)
        assert w == pytest.approx(0.0)


def test_the_quaternion_stays_a_unit_quaternion():
    assert sum(c * c for c in Grasp(**CUBE).orientation) == pytest.approx(1.0)


def test_an_object_with_no_thickness_is_refused():
    for bad in ((0.0, 0.05, 0.05), (0.05, -0.01, 0.05), (0.05, 0.05, 0.0)):
        with pytest.raises(InvalidGrasp, match="positive"):
            Grasp(object_centre=(0.60, 0.0, 0.025), object_size=bad,
                  approach_height=0.12)


def test_the_approach_has_to_go_somewhere():
    for bad in (0.0, -0.05, float("nan")):
        with pytest.raises(InvalidGrasp, match="approach_height"):
            Grasp(object_centre=(0.60, 0.0, 0.025),
                  object_size=(0.05, 0.05, 0.05), approach_height=bad)


# Out of reach is not a planning failure to be discovered after the arm has
# already moved; it is arithmetic, and it is caught before anything is asked
# of MoveIt.
def test_an_object_out_of_reach_is_refused_before_planning():
    with pytest.raises(InvalidGrasp, match="outside"):
        Grasp(object_centre=(1.20, 0.0, 0.025), object_size=(0.05, 0.05, 0.05),
              approach_height=0.12)
    with pytest.raises(InvalidGrasp, match="outside"):
        Grasp(object_centre=(0.05, 0.0, 0.025), object_size=(0.05, 0.05, 0.05),
              approach_height=0.12)


def test_reach_is_horizontal_and_ignores_height():
    g = Grasp(object_centre=(0.30, 0.40, 0.025), object_size=(0.05, 0.05, 0.05),
              approach_height=0.12)
    assert g.reach_at_grasp() == pytest.approx(0.5)
    assert MIN_REACH < g.reach_at_grasp() < MAX_REACH


def test_the_configured_cube_sits_where_the_home_pose_already_points():
    # ADR-005 put the tool at 0.600 m in front of the base. The object goes
    # under it, so the approach is nearly a pure descent.
    assert Grasp(**CUBE).reach_at_grasp() == pytest.approx(0.60)


def test_malformed_triples_are_refused():
    with pytest.raises(InvalidGrasp, match="three numbers"):
        Grasp(object_centre=(0.6, 0.0), object_size=(0.05, 0.05, 0.05),
              approach_height=0.12)
    with pytest.raises(InvalidGrasp, match="finite"):
        Grasp(object_centre=(0.6, 0.0, float("inf")),
              object_size=(0.05, 0.05, 0.05), approach_height=0.12)
