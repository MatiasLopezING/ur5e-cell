import math

import pytest

from cell_task.straight_line import InvalidLine, StraightLine

# The approach stops 12 cm above the top face of the cube; the descent goes
# down to one centimetre above it, because touching is colliding and MoveIt
# refuses the last step with collision avoidance on.
APPROACH = (0.60, 0.0, 0.17)
ABOVE_GRASP = (0.60, 0.0, 0.06)


def test_the_descent_covers_the_gap_the_approach_left():
    d = StraightLine(start=APPROACH, end=ABOVE_GRASP)
    assert d.distance == pytest.approx(0.11)
    assert d.drop == pytest.approx(0.11)


def test_a_descent_straight_down_is_recognised_as_vertical():
    assert StraightLine(start=APPROACH, end=ABOVE_GRASP).is_vertical


def test_a_sideways_move_is_not_vertical():
    assert not StraightLine(start=APPROACH, end=(0.65, 0.0, 0.06)).is_vertical


# The same geometry serves the descent onto the part and the lift away with
# it, so vertical is deliberately blind to direction. A caller that needs to
# know which way it goes asks drop or rise.
def test_a_lift_is_as_vertical_as_a_descent():
    up = StraightLine(start=ABOVE_GRASP, end=APPROACH)
    assert up.is_vertical
    assert up.rise == pytest.approx(0.11)
    assert up.drop == pytest.approx(-0.11)
    assert up.distance == pytest.approx(0.11)


def test_the_number_of_interpolated_steps_follows_the_resolution():
    d = StraightLine(start=APPROACH, end=ABOVE_GRASP, max_step=0.005)
    assert d.steps == 22
    assert StraightLine(start=APPROACH, end=ABOVE_GRASP, max_step=0.01).steps == 11


def test_a_whole_path_is_accepted_and_a_truncated_one_is_not():
    d = StraightLine(start=APPROACH, end=ABOVE_GRASP, min_fraction=0.99)
    assert d.accepts(1.0)
    assert d.accepts(0.99)
    assert not d.accepts(0.98)
    assert not d.accepts(0.0)


# The number worth printing when a descent is refused: 'it solved to within
# 3 cm of the workpiece' says more than '0.73'.
def test_the_shortfall_is_reported_in_metres_not_as_a_fraction():
    d = StraightLine(start=APPROACH, end=ABOVE_GRASP)
    assert d.shortfall(1.0) == pytest.approx(0.0)
    assert d.shortfall(0.5) == pytest.approx(0.055)
    assert d.shortfall(0.0) == pytest.approx(0.11)


def test_a_fraction_outside_zero_to_one_is_a_bug_not_a_short_path():
    d = StraightLine(start=APPROACH, end=ABOVE_GRASP)
    for bad in (-0.01, 1.01, 2.0):
        with pytest.raises(InvalidLine, match="between 0 and 1"):
            d.accepts(bad)
        with pytest.raises(InvalidLine, match="between 0 and 1"):
            d.shortfall(bad)


def test_a_line_that_goes_nowhere_is_refused():
    with pytest.raises(InvalidLine, match="some distance"):
        StraightLine(start=APPROACH, end=APPROACH)


def test_malformed_resolution_or_threshold_is_refused():
    with pytest.raises(InvalidLine, match="max_step"):
        StraightLine(start=APPROACH, end=ABOVE_GRASP, max_step=0.0)
    for bad in (0.0, -0.1, 1.5):
        with pytest.raises(InvalidLine, match="min_fraction"):
            StraightLine(start=APPROACH, end=ABOVE_GRASP, min_fraction=bad)


def test_malformed_points_are_refused():
    with pytest.raises(InvalidLine, match="three numbers"):
        StraightLine(start=(0.6, 0.0), end=ABOVE_GRASP)
    with pytest.raises(InvalidLine, match="finite"):
        StraightLine(start=(0.6, 0.0, float("nan")), end=ABOVE_GRASP)
