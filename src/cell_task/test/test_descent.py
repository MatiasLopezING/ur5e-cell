import math

import pytest

from cell_task.descent import Descent, InvalidDescent

# The approach stops 12 cm above the top face of the cube; the descent goes
# down to one centimetre above it, because touching is colliding and MoveIt
# refuses the last step with collision avoidance on.
APPROACH = (0.60, 0.0, 0.17)
ABOVE_GRASP = (0.60, 0.0, 0.06)


def test_the_descent_covers_the_gap_the_approach_left():
    d = Descent(start=APPROACH, end=ABOVE_GRASP)
    assert d.distance == pytest.approx(0.11)
    assert d.drop == pytest.approx(0.11)


def test_a_descent_straight_down_is_recognised_as_vertical():
    assert Descent(start=APPROACH, end=ABOVE_GRASP).is_vertical


def test_a_sideways_or_upward_move_is_not_a_descent():
    assert not Descent(start=APPROACH, end=(0.65, 0.0, 0.06)).is_vertical
    assert not Descent(start=ABOVE_GRASP, end=APPROACH).is_vertical


def test_the_number_of_interpolated_steps_follows_the_resolution():
    d = Descent(start=APPROACH, end=ABOVE_GRASP, max_step=0.005)
    assert d.steps == 22
    assert Descent(start=APPROACH, end=ABOVE_GRASP, max_step=0.01).steps == 11


def test_a_whole_path_is_accepted_and_a_truncated_one_is_not():
    d = Descent(start=APPROACH, end=ABOVE_GRASP, min_fraction=0.99)
    assert d.accepts(1.0)
    assert d.accepts(0.99)
    assert not d.accepts(0.98)
    assert not d.accepts(0.0)


# The number worth printing when a descent is refused: 'it solved to within
# 3 cm of the workpiece' says more than '0.73'.
def test_the_shortfall_is_reported_in_metres_not_as_a_fraction():
    d = Descent(start=APPROACH, end=ABOVE_GRASP)
    assert d.shortfall(1.0) == pytest.approx(0.0)
    assert d.shortfall(0.5) == pytest.approx(0.055)
    assert d.shortfall(0.0) == pytest.approx(0.11)


def test_a_fraction_outside_zero_to_one_is_a_bug_not_a_short_path():
    d = Descent(start=APPROACH, end=ABOVE_GRASP)
    for bad in (-0.01, 1.01, 2.0):
        with pytest.raises(InvalidDescent, match="between 0 and 1"):
            d.accepts(bad)
        with pytest.raises(InvalidDescent, match="between 0 and 1"):
            d.shortfall(bad)


def test_a_descent_that_goes_nowhere_is_refused():
    with pytest.raises(InvalidDescent, match="some distance"):
        Descent(start=APPROACH, end=APPROACH)


def test_malformed_resolution_or_threshold_is_refused():
    with pytest.raises(InvalidDescent, match="max_step"):
        Descent(start=APPROACH, end=ABOVE_GRASP, max_step=0.0)
    for bad in (0.0, -0.1, 1.5):
        with pytest.raises(InvalidDescent, match="min_fraction"):
            Descent(start=APPROACH, end=ABOVE_GRASP, min_fraction=bad)


def test_malformed_points_are_refused():
    with pytest.raises(InvalidDescent, match="three numbers"):
        Descent(start=(0.6, 0.0), end=ABOVE_GRASP)
    with pytest.raises(InvalidDescent, match="finite"):
        Descent(start=(0.6, 0.0, float("nan")), end=ABOVE_GRASP)
