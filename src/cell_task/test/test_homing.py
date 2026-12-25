import math

import pytest

from cell_task.homing import (
    JOINT_LIMITS,
    JOINT_NAMES,
    HomePose,
    InvalidHomePose,
    reorder,
)

#: The pose cell.yaml configures. Kept here so a change there that lands on an
#: impossible configuration fails the build rather than the robot.
HOME = (0.0, -1.2217, 1.4835, -1.6144, -1.5708, 0.0)


def test_the_configured_home_pose_is_usable():
    pose = HomePose.from_sequence(HOME)
    assert pose.degrees() == (0.0, -70.0, 85.0, -92.5, -90.0, 0.0)


def test_a_pose_needs_exactly_six_joints():
    with pytest.raises(InvalidHomePose):
        HomePose.from_sequence(HOME[:5])
    with pytest.raises(InvalidHomePose):
        HomePose.from_sequence(HOME + (0.0,))


def test_non_finite_values_are_refused():
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(InvalidHomePose):
            HomePose(( bad,) + HOME[1:])


def test_booleans_are_not_joint_positions():
    with pytest.raises(InvalidHomePose):
        HomePose((True,) + HOME[1:])


# UR halve the elbow's range on purpose: the shoulder blocks it past about one
# pi, and the configuration space would otherwise split into two components
# with no path between them. A pose that ignores that plans fine on paper and
# never runs.
def test_the_elbow_is_held_to_its_halved_range():
    low, high = JOINT_LIMITS["elbow_joint"]
    assert (low, high) == (-math.pi, math.pi)
    with pytest.raises(InvalidHomePose, match="elbow_joint"):
        HomePose(HOME[:2] + (math.pi + 0.01,) + HOME[3:])
    HomePose(HOME[:2] + (math.pi - 0.01,) + HOME[3:])


def test_other_joints_keep_their_full_turn_each_way():
    pose = HomePose((6.0, -6.0, 0.0, 6.0, -6.0, 6.0))
    assert pose.positions[0] == 6.0
    with pytest.raises(InvalidHomePose, match="shoulder_pan_joint"):
        HomePose((7.0,) + HOME[1:])


def test_named_pairs_follow_kinematic_order():
    pose = HomePose.from_sequence(HOME)
    assert tuple(n for n, _ in pose.named()) == JOINT_NAMES
    assert pose.named("left_")[0][0] == "left_shoulder_pan_joint"
    assert pose.named()[2] == ("elbow_joint", 1.4835)


def test_deviation_is_the_worst_joint_not_the_average():
    pose = HomePose.from_sequence(HOME)
    current = list(HOME)
    current[0] += 0.5
    current[5] -= 0.1
    assert pose.deviation_from(current) == pytest.approx(0.5)


def test_reaching_home_is_every_joint_inside_the_tolerance():
    pose = HomePose.from_sequence(HOME)
    assert pose.reached_by(HOME, 0.0)
    near = tuple(v + 0.009 for v in HOME)
    assert pose.reached_by(near, 0.01)
    assert not pose.reached_by(near, 0.008)
    with pytest.raises(ValueError):
        pose.reached_by(HOME, -0.1)


def test_the_boot_configuration_is_far_from_home():
    pose = HomePose.from_sequence(HOME)
    boot = (0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0)
    assert pose.deviation_from(boot) == pytest.approx(1.5708, abs=1e-4)


def test_deviation_refuses_a_mismatched_reading():
    with pytest.raises(ValueError):
        HomePose.from_sequence(HOME).deviation_from(HOME[:3])


def test_reorder_puts_a_scrambled_joint_state_in_order():
    names = [
        "elbow_joint",
        "shoulder_lift_joint",
        "shoulder_pan_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]
    positions = [1.4835, -1.2217, 0.0, -1.6144, -1.5708, 0.0]
    assert reorder(names, positions) == pytest.approx(HOME)


def test_reorder_honours_a_prefix_and_refuses_the_wrong_one():
    names = ["left_" + n for n in JOINT_NAMES]
    positions = list(HOME)
    assert reorder(names, positions, "left_") == pytest.approx(HOME)
    assert reorder(names, positions) is None


def test_reorder_refuses_incomplete_or_malformed_input():
    assert reorder(["finger_joint"], [0.0]) is None
    assert reorder(list(JOINT_NAMES), [0.0, 0.0]) is None
