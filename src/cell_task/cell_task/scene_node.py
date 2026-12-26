"""Publishes the cell's world to the MoveIt planning scene.

One shot: it applies the scene, says whether it worked, and exits. The objects
stay in `move_group` afterwards, so there is nothing to keep running.

    ros2 run cell_task scene_builder
    ros2 run cell_task scene_builder --ros-args -p with_obstacle:=true
    ros2 run cell_task scene_builder --ros-args -p remove:=true

This node is the planning scene's only writer, and that is the point of it.
The scene lives in `move_group` as global state, so whoever writes last wins.
Until the project audit it had two writers, this one and the approach node, and
the result was that a descent run on its own planned a Cartesian path with
collision avoidance switched on against a scene that did not contain the
workpiece. The motion nodes now ask instead of writing, through
`world_object_names` below.

The workpiece is always applied. The obstacle is not, because it exists only
here: nothing spawns a wall in Gazebo, so planning around it is a
demonstration rather than a simulation. `with_obstacle:=true` brings it back
for that demonstration.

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
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    PlanningScene,
    PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

from cell_task.scene import DEFAULT_OBSTACLE, Box, Scene

SERVICE = "/apply_planning_scene"
QUERY = "/get_planning_scene"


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


def to_attached_object(
    name: str,
    link: str,
    touch_links,
    weight: float = 0.0,
    detach: bool = False,
) -> AttachedCollisionObject:
    """Hand an object in the world over to the robot, or hand it back.

    The message carries no geometry and no pose, and that is not an omission.
    With an ADD operation and empty shapes, MoveIt looks the name up in the
    world, works out where it sits relative to `link` **from the robot's state
    at that instant**, and then removes it from the world itself. Sending the
    shape and a pose would mean computing that transform here, from a pose the
    cell assumes rather than one the robot reports.

    `touch_links` is what makes the grasp legal. Once the object is part of the
    robot, the fingers closed around it are a self collision unless the links
    allowed to touch it are named. `link` itself is always allowed, so only the
    rest of the gripper needs listing.

    A REMOVE operation on an attached object means detach, and MoveIt puts the
    object back into the world where the robot is holding it.
    """
    attached = AttachedCollisionObject()
    attached.link_name = link
    attached.object.id = name
    attached.object.operation = (
        CollisionObject.REMOVE if detach else CollisionObject.ADD
    )
    attached.touch_links = list(touch_links)
    attached.weight = float(weight)
    return attached


def apply_scene(node: Node, scene: PlanningScene, timeout: float = 10.0) -> bool:
    """Send a planning scene diff and say whether MoveIt took it.

    Used by scene_builder to put the world in place and by the motion nodes to
    attach and detach, so there is one description of what going wrong looks
    like rather than three.
    """
    client = node.create_client(ApplyPlanningScene, SERVICE)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            node.get_logger().error(
                f"{SERVICE} did not appear in {timeout:.0f} s. Is move_group running?"
            )
            return False

        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)

        response = future.result()
        if response is None:
            node.get_logger().error(f"{SERVICE} never answered")
            return False
        if not response.success:
            node.get_logger().error("MoveIt refused the planning scene")
            return False
        return True
    finally:
        node.destroy_client(client)


def missing_objects(required, present) -> tuple[str, ...]:
    """Which of the required collision objects the scene does not hold.

    Pure, so the interesting part is testable without a planning scene.
    """
    held = set(present)
    return tuple(name for name in required if name not in held)


def world_object_names(node: Node, timeout: float = 10.0):
    """Ask `move_group` which collision objects its world holds.

    Returns the names, or None when the service cannot be reached at all.
    Only the names are requested: the geometry is a far larger message and
    nothing here needs it.
    """
    client = node.create_client(GetPlanningScene, QUERY)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            node.get_logger().error(
                f"{QUERY} did not appear in {timeout:.0f} s. "
                "Is move_group running?"
            )
            return None

        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)

        response = future.result()
        if response is None:
            node.get_logger().error(f"{QUERY} never answered")
            return None
        return frozenset(o.id for o in response.scene.world.collision_objects)
    finally:
        node.destroy_client(client)


class SceneBuilder(Node):
    def __init__(self) -> None:
        super().__init__("scene_builder")

        self.declare_parameter("object_name", "workpiece")
        self.declare_parameter("object_size", [0.05, 0.05, 0.05])
        self.declare_parameter("object_centre", [0.60, 0.0, 0.025])

        self.declare_parameter("obstacle_name", DEFAULT_OBSTACLE.name)
        self.declare_parameter("obstacle_size", list(DEFAULT_OBSTACLE.size))
        self.declare_parameter("obstacle_centre", list(DEFAULT_OBSTACLE.centre))

        self.declare_parameter("frame", DEFAULT_OBSTACLE.frame)
        self.declare_parameter("with_obstacle", False)
        self.declare_parameter("remove", False)


    def scene_from_parameters(self) -> Scene:
        """The cell's world, as the planner should see it.

        Box and Scene validate themselves, so a bad parameter or a repeated
        name fails here with a readable message rather than inside MoveIt with
        an unreadable one.
        """
        def value(name):
            return self.get_parameter(name).value

        frame = value("frame")
        boxes = [
            Box(
                name=value("object_name"),
                size=tuple(float(v) for v in value("object_size")),
                centre=tuple(float(v) for v in value("object_centre")),
                frame=frame,
            )
        ]
        if value("with_obstacle"):
            boxes.append(
                Box(
                    name=value("obstacle_name"),
                    size=tuple(float(v) for v in value("obstacle_size")),
                    centre=tuple(float(v) for v in value("obstacle_centre")),
                    frame=frame,
                )
            )
        return Scene(boxes=tuple(boxes))

    def apply(self, scene_to_apply: Scene, remove: bool, timeout: float = 10.0) -> bool:
        scene = PlanningScene()
        # Without this the message is read as the whole scene, and everything
        # not mentioned in it — the robot's state included — is wiped.
        scene.is_diff = True
        scene.world.collision_objects = [
            to_collision_object(box, remove) for box in scene_to_apply.boxes
        ]
        if not apply_scene(self, scene, timeout):
            return False

        verb = "removed" if remove else "added"
        for box in scene_to_apply.boxes:
            self.get_logger().info(
                f"{verb} '{box.name}' {box.size} m at {box.centre} in '{box.frame}'"
            )
        return True


def main(argv=None) -> int:
    rclpy.init(args=argv)
    node = SceneBuilder()
    try:
        remove = node.get_parameter("remove").value
        ok = node.apply(node.scene_from_parameters(), remove=remove)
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
