import pytest

from cell_task.gazebo import (
    DEFAULT_TIMEOUT_MS,
    InvalidPlacement,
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
