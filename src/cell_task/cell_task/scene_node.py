"""Publishes the cell's obstacles to the MoveIt planning scene.

One shot: it applies the scene, says whether it worked, and exits. The
obstacles stay in `move_group` afterwards, so there is nothing to keep
running.

    ros2 run cell_task scene_builder
    ros2 run cell_task scene_builder --ros-args -p remove:=true

Why a service and not the `/collision_object` topic. Publishing to that topic
is fire and forget: if `move_group` has not finished subscribing, the message
is dropped and the box silently never appears, which is a miserable thing to
debug. `/apply_planning_scene` answers, so a failure is a failure you can see
and a test can assert on.
"""

from __future__ import annotations

import sys

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

from cell_task.scene import DEFAULT_OBSTACLE, Box

SERVICE = "/apply_planning_scene"


def to_collision_object(box: Box, remove: bool = False) -> CollisionObject:
    """Translate our geometry into the message MoveIt understands."""
    obj = CollisionObject()
    obj.id = box.name
    obj.header.frame_id = box.frame
    obj.operation = CollisionObject.REMOVE if remove else CollisionObject.ADD

    # A removal is keyed by id alone; sending geometry with it is noise.
    if remove:
        return obj

    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = [float(d) for d in box.size]

    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (
        float(c) for c in box.centre
    )
    # An all-zero quaternion is not a rotation, and MoveIt rejects it. The
    # identity is w = 1, and leaving it implicit is a classic way to lose an
    # afternoon.
    pose.orientation.w = 1.0

    obj.primitives = [primitive]
    obj.primitive_poses = [pose]
    # The object's own frame is the reference frame itself, so the primitive
    # pose above is already world coordinates.
    obj.pose.orientation.w = 1.0
    return obj


class SceneBuilder(Node):
    def __init__(self) -> None:
        super().__init__("scene_builder")

        self.declare_parameter("box_name", DEFAULT_OBSTACLE.name)
        self.declare_parameter("box_size", list(DEFAULT_OBSTACLE.size))
        self.declare_parameter("box_centre", list(DEFAULT_OBSTACLE.centre))
        self.declare_parameter("frame", DEFAULT_OBSTACLE.frame)
        self.declare_parameter("remove", False)

        self._client = self.create_client(ApplyPlanningScene, SERVICE)

    def box_from_parameters(self) -> Box:
        def value(name):
            return self.get_parameter(name).value

        # Box validates itself, so a bad parameter fails here with a readable
        # message rather than inside MoveIt with an unreadable one.
        return Box(
            name=value("box_name"),
            size=tuple(float(v) for v in value("box_size")),
            centre=tuple(float(v) for v in value("box_centre")),
            frame=value("frame"),
        )

    def apply(self, box: Box, remove: bool, timeout: float = 10.0) -> bool:
        if not self._client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(
                f"{SERVICE} did not appear in {timeout:.0f} s. "
                "Is move_group running?"
            )
            return False

        scene = PlanningScene()
        # Without this the message is read as the whole scene, and everything
        # not mentioned in it — the robot's state included — is wiped.
        scene.is_diff = True
        scene.world.collision_objects = [to_collision_object(box, remove)]

        future = self._client.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)

        if future.result() is None:
            self.get_logger().error(f"{SERVICE} never answered")
            return False
        if not future.result().success:
            self.get_logger().error(f"{SERVICE} refused the scene")
            return False

        verb = "removed" if remove else "added"
        self.get_logger().info(
            f"{verb} '{box.name}' {box.size} m at {box.centre} in '{box.frame}'"
        )
        return True


def main(argv=None) -> int:
    rclpy.init(args=argv)
    node = SceneBuilder()
    try:
        remove = node.get_parameter("remove").value
        ok = node.apply(node.box_from_parameters(), remove=remove)
    except ValueError as bad_parameter:
        node.get_logger().error(str(bad_parameter))
        ok = False
    finally:
        node.destroy_node()
        rclpy.shutdown()

    # A non-zero exit lets a launch test or a shell script notice the failure
    # instead of carrying on with an empty scene.
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
