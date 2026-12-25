"""Tests for the translation from our geometry into MoveIt messages.

These need `moveit_msgs`, so they run inside the container and in CI, and
skip on a machine that has only the pure Python installed. The translation is
exactly where the silly mistakes live — a forgotten quaternion, a dimension
in the wrong slot — so it is worth pinning down.
"""
import pytest

pytest.importorskip("moveit_msgs", reason="needs a ROS environment")

from moveit_msgs.msg import CollisionObject  # noqa: E402
from shape_msgs.msg import SolidPrimitive  # noqa: E402

from cell_task.scene import Box  # noqa: E402
from cell_task.scene_node import (  # noqa: E402
    missing_objects,
    to_collision_object,
)


def a_box() -> Box:
    return Box(name="wall", size=(0.1, 0.6, 0.4), centre=(0.45, 0.0, 0.2))


def test_an_add_carries_the_name_and_the_frame() -> None:
    obj = to_collision_object(a_box())
    assert obj.id == "wall"
    assert obj.header.frame_id == "world"
    assert obj.operation == CollisionObject.ADD


def test_the_primitive_is_a_box_with_our_dimensions_in_order() -> None:
    obj = to_collision_object(a_box())
    assert len(obj.primitives) == 1
    assert obj.primitives[0].type == SolidPrimitive.BOX
    assert list(obj.primitives[0].dimensions) == [0.1, 0.6, 0.4]


def test_the_primitive_sits_at_the_centre_we_asked_for() -> None:
    position = to_collision_object(a_box()).primitive_poses[0].position
    assert (position.x, position.y, position.z) == (0.45, 0.0, 0.2)


def test_every_orientation_is_a_valid_quaternion() -> None:
    # An all-zero quaternion is not a rotation and MoveIt rejects the object.
    obj = to_collision_object(a_box())
    for pose in [obj.pose, obj.primitive_poses[0]]:
        norm = (
            pose.orientation.x ** 2
            + pose.orientation.y ** 2
            + pose.orientation.z ** 2
            + pose.orientation.w ** 2
        )
        assert norm == pytest.approx(1.0)


def test_a_removal_is_the_name_and_nothing_else() -> None:
    obj = to_collision_object(a_box(), remove=True)
    assert obj.id == "wall"
    assert obj.operation == CollisionObject.REMOVE
    assert obj.primitives == []
    assert obj.primitive_poses == []


# The planning scene lives in move_group as global state, so until the project
# audit it had two writers and a descent could plan against a scene that did
# not hold the workpiece. The writing is scene_builder's alone now, and the
# motion nodes ask. This is the asking, with the ROS part taken out.
def test_nothing_is_missing_from_a_scene_that_holds_it():
    assert missing_objects(["workpiece"], {"workpiece", "wall"}) == ()


def test_the_missing_object_is_named():
    assert missing_objects(["workpiece"], {"wall"}) == ("workpiece",)


def test_an_empty_scene_is_missing_everything_asked_of_it():
    assert missing_objects(["workpiece", "wall"], set()) == ("workpiece", "wall")


def test_the_order_asked_for_is_the_order_reported():
    assert missing_objects(["b", "a"], set()) == ("b", "a")


def test_asking_for_nothing_is_satisfied_by_anything():
    assert missing_objects([], set()) == ()
    assert missing_objects([], {"wall"}) == ()


def test_extra_objects_in_the_scene_are_not_a_problem():
    assert missing_objects(["workpiece"], {"workpiece", "wall", "table"}) == ()
