"""Tests for the obstacle geometry. No ROS, no simulator, milliseconds."""
import math

import pytest

from cell_task.scene import DEFAULT_OBSTACLE, Box, Scene


def a_box(**overrides) -> Box:
    args = dict(name="b", size=(2.0, 2.0, 2.0), centre=(0.0, 0.0, 0.0))
    args.update(overrides)
    return Box(**args)


# --- validation -----------------------------------------------------------

@pytest.mark.parametrize("size", [(0.0, 1.0, 1.0), (1.0, -1.0, 1.0)])
def test_a_box_cannot_have_a_non_positive_side(size) -> None:
    with pytest.raises(ValueError, match="non-positive"):
        a_box(size=size)


def test_a_box_needs_a_name() -> None:
    with pytest.raises(ValueError, match="needs a name"):
        a_box(name="   ")


def test_a_box_needs_three_numbers_per_vector() -> None:
    with pytest.raises(ValueError, match="three numbers"):
        a_box(size=(1.0, 1.0))


# --- geometry -------------------------------------------------------------

def test_corners_straddle_the_centre() -> None:
    box = a_box(size=(2.0, 4.0, 6.0), centre=(1.0, 1.0, 1.0))
    assert box.min_corner == (0.0, -1.0, -2.0)
    assert box.max_corner == (2.0, 3.0, 4.0)


def test_the_centre_is_inside_and_a_far_point_is_not() -> None:
    box = a_box()
    assert box.contains(box.centre)
    assert not box.contains((5.0, 0.0, 0.0))


def test_the_boundary_counts_as_inside() -> None:
    assert a_box().contains((1.0, 0.0, 0.0))


def test_clearance_is_zero_inside_and_positive_outside() -> None:
    box = a_box()
    assert box.clearance_to((0.0, 0.0, 0.0)) == 0.0
    assert box.clearance_to((1.0, 0.0, 0.0)) == 0.0          # on the face
    assert box.clearance_to((4.0, 0.0, 0.0)) == pytest.approx(3.0)


def test_clearance_off_a_corner_is_the_diagonal() -> None:
    # Three units past the corner in x and four in y: a 3-4-5 triangle.
    box = a_box()
    assert box.clearance_to((4.0, 5.0, 0.0)) == pytest.approx(5.0)


# --- overlap --------------------------------------------------------------

def test_a_box_overlaps_itself() -> None:
    box = a_box()
    assert box.overlaps(box)


def test_separated_boxes_do_not_overlap() -> None:
    assert not a_box().overlaps(a_box(name="c", centre=(10.0, 0.0, 0.0)))


def test_boxes_that_only_touch_do_not_overlap() -> None:
    # Faces flush at x = 1.0.
    assert not a_box().overlaps(a_box(name="c", centre=(2.0, 0.0, 0.0)))


def test_comparing_across_frames_is_an_error() -> None:
    with pytest.raises(ValueError, match="different frames"):
        a_box().overlaps(a_box(name="c", frame="base_link"))


# --- the scene ------------------------------------------------------------

def test_duplicate_names_are_rejected() -> None:
    with pytest.raises(ValueError, match="duplicate"):
        Scene(boxes=(a_box(), a_box()))


def test_an_empty_scene_has_infinite_clearance() -> None:
    assert Scene().clearance_to((0.0, 0.0, 0.0)) == math.inf


def test_clearance_reports_the_nearest_obstacle() -> None:
    near = a_box(name="near", centre=(4.0, 0.0, 0.0))     # face at x = 3
    far = a_box(name="far", centre=(20.0, 0.0, 0.0))      # face at x = 19
    scene = Scene(boxes=(near, far))
    assert scene.clearance_to((0.0, 0.0, 0.0)) == pytest.approx(3.0)


def test_blocking_names_the_obstacles_a_point_sits_in() -> None:
    scene = Scene(boxes=(a_box(name="one"), a_box(name="two", centre=(1.0, 0.0, 0.0))))
    assert {b.name for b in scene.blocking((0.5, 0.0, 0.0))} == {"one", "two"}
    assert scene.blocking((50.0, 0.0, 0.0)) == ()


# --- the obstacle we actually plan around ---------------------------------

def test_the_default_obstacle_is_within_the_ur5e_reach() -> None:
    # A UR5e reaches 0.85 m. An obstacle further than that is decoration:
    # the planner would route around it without ever noticing.
    distance = math.dist((0.0, 0.0, 0.0), DEFAULT_OBSTACLE.centre)
    assert distance < 0.85


def test_the_default_obstacle_stands_on_the_floor() -> None:
    assert DEFAULT_OBSTACLE.min_corner[2] == pytest.approx(0.0)
