import pytest

from cell_task.gazebo import (
    DEFAULT_TIMEOUT_MS,
    InvalidPlacement,
    UnknownBody,
    model_pose,
    model_pose_argv,
    moved,
    set_pose_argv,
    set_pose_request,
)

CENTRE = (0.60, 0.0, 0.025)


def test_the_request_names_the_model_and_its_position():
    request = set_pose_request("workpiece", CENTRE)
    assert 'name: "workpiece"' in request
    assert "x: 0.600000" in request
    assert "z: 0.025000" in request


def test_the_orientation_is_the_identity_and_not_four_zeros():
    # An all-zero quaternion is not a rotation. The service takes it anyway,
    # which is what makes this worth a test rather than a comment.
    assert "w: 1.0" in set_pose_request("workpiece", CENTRE)


def test_a_body_with_no_name_or_a_short_position_is_refused():
    with pytest.raises(InvalidPlacement, match="named"):
        set_pose_request("", CENTRE)
    with pytest.raises(InvalidPlacement, match="three coordinates"):
        set_pose_request("workpiece", (0.60, 0.0))


def test_the_command_line_addresses_the_world_it_was_given():
    argv = set_pose_argv("empty", "workpiece", CENTRE)
    assert "/world/empty/set_pose" in argv
    assert set_pose_argv("cell", "workpiece", CENTRE)[3] == "/world/cell/set_pose"


def test_the_command_line_is_a_list_so_nothing_is_re_split():
    argv = set_pose_argv("empty", "a name with spaces", CENTRE)
    # The whole protobuf text, spaces and all, is one argument.
    assert sum(1 for a in argv if a.startswith("name:")) == 1


def test_the_reply_types_are_the_ones_the_service_speaks():
    argv = set_pose_argv("empty", "workpiece", CENTRE)
    assert argv[argv.index("--reqtype") + 1] == "gz.msgs.Pose"
    assert argv[argv.index("--reptype") + 1] == "gz.msgs.Boolean"
    assert argv[argv.index("--timeout") + 1] == str(DEFAULT_TIMEOUT_MS)


def test_a_world_with_no_name_or_a_timeout_that_never_waits_is_refused():
    with pytest.raises(InvalidPlacement, match="world"):
        set_pose_argv("", "workpiece", CENTRE)
    with pytest.raises(InvalidPlacement, match="timeout"):
        set_pose_argv("empty", "workpiece", CENTRE, timeout_ms=0)


def test_only_a_true_reply_counts_as_moved():
    assert moved("data: true\n")
    assert not moved("data: false\n")


def test_a_service_nobody_answers_is_not_a_move():
    # gz service prints nothing at all rather than failing, so an empty reply
    # has to be read as a failure here or it passes for success.
    assert not moved("")
    assert not moved(None)


#: Exactly what `gz model -m workpiece -p` printed after a lift on 29 December,
#: kept verbatim. A parser checked against invented output is checked against
#: nothing, and this is the one shape that has to keep working.
REPORTED = """Requesting state for world [empty]...

Model: [49]
  - Name: workpiece
  - Pose [ XYZ (m) ] [ RPY (rad) ]:
    [0.600017 -0.000015 0.125545]
    [-0.001009 0.000000 0.000000]
"""


def test_reading_a_pose_names_the_model():
    assert model_pose_argv("workpiece") == ["gz", "model", "-m", "workpiece", "-p"]


def test_a_body_has_to_be_named_to_be_read():
    with pytest.raises(InvalidPlacement):
        model_pose_argv("")


def test_the_position_and_the_orientation_come_out_of_what_gazebo_printed():
    position, rpy = model_pose(REPORTED)
    assert position == (0.600017, -0.000015, 0.125545)
    assert rpy == (-0.001009, 0.0, 0.0)


def test_the_heading_s_own_brackets_are_not_mistaken_for_a_reading():
    """`- Pose [ XYZ (m) ] [ RPY (rad) ]:` is brackets with no numbers in them.

    A parser that took the first two bracketed things rather than the first two
    bracketed triples would read the heading and report the position as the
    orientation, which is a wrong answer and not an error.
    """
    position, _ = model_pose(REPORTED)
    assert position[0] == 0.600017


def test_an_exponent_is_still_a_number():
    printed = (
        "  - Pose [ XYZ (m) ] [ RPY (rad) ]:\n"
        "    [6.0e-01 -1.5e-05 1.25545e-01]\n"
        "    [0 0 0]\n"
    )
    position, rpy = model_pose(printed)
    assert position == (0.6, -1.5e-05, 0.125545)
    assert rpy == (0.0, 0.0, 0.0)


@pytest.mark.parametrize(
    "printed",
    [
        "",
        "Requesting state for world [empty]...\n",
        "  - Pose [ XYZ (m) ] [ RPY (rad) ]:\n    [0.1 0.2 0.3]\n",
    ],
    ids=["nothing at all", "no pose in it", "a position and no orientation"],
)
def test_a_reply_without_a_whole_pose_is_refused(printed):
    """Silence and half an answer both have to be noticed.

    A body Gazebo does not know, and a world nobody is running, both produce a
    reply with no pose in it rather than an error. Parsing that into zeros would
    put the part at the origin and the run would look merely surprising.
    """
    with pytest.raises(UnknownBody):
        model_pose(printed)
