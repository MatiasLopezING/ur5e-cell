"""Checks on the transform arithmetic the benchmark measures with.

The composition is four lines long and every one of them is the kind of line
that is wrong silently: a conjugate on the wrong side, a product in the wrong
order, an angle convention that disagrees with the simulator's. None of those
raise. They move a measurement by a millimetre or flip a sign, and the number
still looks plausible, which is the worst failure an instrument can have.

So the cases below are not a sweep for coverage. Each one has an answer worked
out independently of the code: by hand from the geometry, or by round trip.
"""

import math

import pytest

from cell_task.grasp import top_down_orientation
from cell_task.pose import (
    IDENTITY,
    InvalidPose,
    Pose,
    conjugate,
    multiply,
    reading,
    relative,
    residual,
    rotate,
)

#: A quarter turn about z, the axis the yaw of a top-down grasp turns about.
QUARTER_TURN_Z = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))


def close(got, want, tolerance=1e-9):
    assert len(got) == len(want)
    for index, (a, b) in enumerate(zip(got, want)):
        assert a == pytest.approx(b, abs=tolerance), f"component {index}"


def test_the_identity_turns_nothing():
    close(rotate(IDENTITY, (1.0, 2.0, 3.0)), (1.0, 2.0, 3.0))


def test_a_quarter_turn_about_z_sends_x_to_y():
    close(rotate(QUARTER_TURN_Z, (1.0, 0.0, 0.0)), (0.0, 1.0, 0.0))


def test_a_turn_and_its_conjugate_cancel():
    close(multiply(QUARTER_TURN_Z, conjugate(QUARTER_TURN_Z)), IDENTITY)


@pytest.mark.parametrize("roll", [-2.0, -0.3, 0.0, 0.7, 3.0])
@pytest.mark.parametrize("pitch", [-1.2, 0.0, 0.4])
@pytest.mark.parametrize("yaw", [-2.5, 0.0, 1.1])
def test_roll_pitch_and_yaw_survive_the_round_trip(roll, pitch, yaw):
    """The convention has to agree with itself before it agrees with tf2.

    Pitch stays well away from a quarter turn, where roll and yaw stop being
    separately defined and a round trip is allowed to disagree.
    """
    close(Pose.from_rpy((0.0, 0.0, 0.0), (roll, pitch, yaw)).rpy(),
          (roll, pitch, yaw), tolerance=1e-12)


def test_the_simulator_s_own_reading_becomes_a_pose():
    """The orientation `gz model -p` printed for the part after a lift.

    Roll of about a milliradian and nothing else, which has to come back out
    as a roll of about a milliradian and nothing else.
    """
    close(Pose.from_rpy((0.600017, -0.000015, 0.125545),
                        (-0.001009, 0.0, 0.0)).rpy(),
          (-0.001009, 0.0, 0.0), tolerance=1e-12)


def test_a_pose_composed_with_its_inverse_is_the_identity():
    pose = Pose((0.6, -0.25, 0.125), QUARTER_TURN_Z)
    both = pose.compose(pose.inverse())
    close(both.position, (0.0, 0.0, 0.0))
    close(both.rpy(), (0.0, 0.0, 0.0))


def test_a_measurement_is_expressed_in_the_reference_s_own_axes():
    """Worked out by hand, and it catches both ways the order can be wrong.

    The reference sits at (1, 0, 0) turned a quarter turn about z, so its x
    axis points along the world's y and its y axis along the world's minus x.
    The measurement sits at (2, 0, 0), which is one metre along the world's x
    from the reference. Along the reference's own axes that metre is zero
    forward and minus one sideways.
    """
    seen = relative(Pose((1.0, 0.0, 0.0), QUARTER_TURN_Z), Pose((2.0, 0.0, 0.0)))
    close(seen.position, (0.0, -1.0, 0.0))


def test_the_part_reads_thirty_five_millimetres_down_the_tool_axis():
    """The cell's designed grasp, in the frame the benchmark will report in.

    With the tool pointing down, `grasp_link` at (0.6, 0, 0.060) and the part
    at (0.6, 0, 0.025), the part is 35 mm below in the world. Because the
    tool's own z points down, that has to come out as a positive 35 mm along
    the tool's z, and as nothing at all sideways.
    """
    seen = relative(
        Pose((0.600, 0.0, 0.060), top_down_orientation()),
        Pose((0.600, 0.0, 0.025)),
    )
    close(seen.position, (0.0, 0.0, 0.035), tolerance=1e-12)


def test_sideways_slip_shows_up_sideways_and_nowhere_else():
    """A part that slipped 2 mm in the world slipped 2 mm between the jaws.

    The yaw of this cell's grasp is zero, so the tool's x axis still lies
    along the world's x and a slip in the world's y is a slip in the tool's y.
    The sign flips because a half turn about x reverses y.
    """
    seen = relative(
        Pose((0.600, 0.0, 0.060), top_down_orientation()),
        Pose((0.600, 0.002, 0.025)),
    )
    close(seen.position, (0.0, -0.002, 0.035), tolerance=1e-12)


def test_an_all_zero_quaternion_is_refused():
    with pytest.raises(InvalidPose):
        Pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0))


def test_a_quaternion_off_unit_comes_back_on_it():
    pose = Pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 7.0))
    assert math.sqrt(sum(c * c for c in pose.orientation)) == pytest.approx(1.0)


@pytest.mark.parametrize(
    "position, orientation",
    [
        ((0.0, 0.0), IDENTITY),
        ((0.0, 0.0, 0.0, 0.0), IDENTITY),
        ((0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
    ],
)
def test_the_wrong_number_of_numbers_is_refused(position, orientation):
    with pytest.raises(InvalidPose):
        Pose(position, orientation)


def test_an_rpy_needs_three_angles():
    with pytest.raises(InvalidPose):
        Pose.from_rpy((0.0, 0.0, 0.0), (0.0, 0.0))


def test_a_reading_is_in_millimetres_and_milliradians():
    """The record is kept in these units, so the conversion is load-bearing.

    These are the numbers `gz model -p` printed for the part after the lift of
    29 December, and the worklog records that run as 600.017 mm.
    """
    said = reading(
        Pose.from_rpy((0.600017, -0.000015, 0.125545), (-0.001009, 0.0, 0.0))
    )
    assert "+600.017" in said
    assert "+125.545" in said
    assert "-1.009" in said
    assert "mm" in said and "mrad" in said


def test_a_reading_signs_every_number():
    """A column of readings only lines up if zero and positive both carry a sign."""
    said = reading(Pose((0.0, 0.0, 0.0)))
    assert said.count("+0.000") == 6


def test_a_square_seat_reads_zero_rather_than_a_half_turn():
    """The trap this function exists to avoid, with the cell's real numbers.

    A part held squarely by a downward-pointing tool differs from that tool by
    a half turn. Reported as it comes, that is a roll of pi and the interesting
    quantity hides in the fifth decimal. With the expected turn divided out it
    is the part's own roll, which here is the milliradian the simulator printed.
    """
    seated = relative(
        Pose((0.600017, -0.000015, 0.160545), top_down_orientation()),
        Pose.from_rpy((0.600017, -0.000015, 0.125545), (-0.001009, 0.0, 0.0)),
    )
    as_it_comes = Pose(seated.position, seated.orientation).rpy()
    assert abs(as_it_comes[0]) == pytest.approx(math.pi, abs=2e-3)

    square = Pose(
        seated.position,
        residual(conjugate(top_down_orientation()), seated.orientation),
    )
    close(square.rpy(), (-0.001009, 0.0, 0.0), tolerance=1e-9)
    close(square.position, (0.0, 0.0, 0.035), tolerance=1e-9)


def test_dividing_out_the_turn_a_part_actually_has_leaves_nothing():
    turn = Pose.from_rpy((0, 0, 0), (0.3, -0.2, 1.1)).orientation
    close(Pose((0.0, 0.0, 0.0), residual(turn, turn)).rpy(), (0.0, 0.0, 0.0))


def test_the_grasp_s_yaw_is_accounted_for():
    """A cell that comes at the part turned about the vertical still reads zero."""
    yaw = 0.7
    seated = relative(
        Pose((0.6, 0.0, 0.060), top_down_orientation(yaw)),
        Pose((0.6, 0.0, 0.025)),
    )
    square = residual(conjugate(top_down_orientation(yaw)), seated.orientation)
    close(Pose((0.0, 0.0, 0.0), square).rpy(), (0.0, 0.0, 0.0))


def _product_written_out(left, right):
    """The quaternion product in the form it is usually written in.

    A scalar `s1 s2 - v1 . v2` over a vector `s1 v2 + s2 v1 + v1 x v2`, with the
    scalar first as the written form has it. Deliberately a second
    implementation and not a call to `multiply`: the point is to have two
    independent routes to the same number, including the transposition between
    scalar-first on paper and scalar-last in every ROS and Gazebo message.
    """
    s1, v1 = left[3], left[:3]
    s2, v2 = right[3], right[:3]
    scalar = s1 * s2 - sum(a * b for a, b in zip(v1, v2))
    cross = (
        v1[1] * v2[2] - v1[2] * v2[1],
        v1[2] * v2[0] - v1[0] * v2[2],
        v1[0] * v2[1] - v1[1] * v2[0],
    )
    vector = tuple(s1 * v2[i] + s2 * v1[i] + cross[i] for i in range(3))
    return vector + (scalar,)


@pytest.mark.parametrize(
    "left, right",
    [
        (QUARTER_TURN_Z, QUARTER_TURN_Z),
        (QUARTER_TURN_Z, IDENTITY),
        (top_down_orientation(), QUARTER_TURN_Z),
        (top_down_orientation(0.7), top_down_orientation(-0.3)),
        ((0.2, -0.5, 0.1, 0.8), (-0.3, 0.4, -0.7, 0.2)),
        ((1.0, 2.0, -3.0, 4.0), (-4.0, 3.0, 2.0, -1.0)),
    ],
)
def test_the_product_agrees_with_the_form_it_is_usually_written_in(left, right):
    close(multiply(left, right), _product_written_out(left, right), tolerance=1e-12)
