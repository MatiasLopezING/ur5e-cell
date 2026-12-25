"""Where the object is, and the two points the arm visits to pick it up.

No ROS import here on purpose. Deciding that the approach point sits a given
height above the top face of a box is arithmetic, and arithmetic does not need
a robot, a simulator or a running graph to be checked.

Frame and orientation convention
--------------------------------
Everything is in the world frame the planning scene uses: x forward from the
base, z up, metres. A top-down grasp points tool0's z axis straight down, which
is a half turn about x. Turning the tool about the vertical afterwards is the
`yaw` parameter, and it is free on a bare flange.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

Point = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]  # x, y, z, w

#: UR5e reach, from the base axis to the tool flange. A grasp further out than
#: this cannot be planned, and one very close in folds the arm onto itself.
MAX_REACH = 0.85
MIN_REACH = 0.20


class InvalidGrasp(ValueError):
    """The configured object or approach cannot be picked up."""


def top_down_orientation(yaw: float = 0.0) -> Quaternion:
    """Tool z axis pointing down, turned by `yaw` about the vertical.

    A half turn about x sends z to -z. Composing a turn about z before it
    leaves the tool pointing down and spins it in place, which works out to
    (cos(yaw/2), sin(yaw/2), 0, 0) with a zero scalar part.
    """
    half = yaw / 2.0
    return (math.cos(half), math.sin(half), 0.0, 0.0)


@dataclass(frozen=True)
class Grasp:
    """A box on a surface, and how the arm comes at it from above."""

    object_centre: Point
    object_size: Point
    approach_height: float
    yaw: float = 0.0
    frame: str = "world"

    def __post_init__(self) -> None:
        for name, triple in (
            ("object_centre", self.object_centre),
            ("object_size", self.object_size),
        ):
            if len(triple) != 3:
                raise InvalidGrasp(f"{name} needs three numbers, got {len(triple)}")
            for value in triple:
                if not math.isfinite(value):
                    raise InvalidGrasp(f"{name} holds a value that is not finite")
        if any(side <= 0.0 for side in self.object_size):
            raise InvalidGrasp("every side of the object must be positive")
        if not math.isfinite(self.approach_height) or self.approach_height <= 0.0:
            raise InvalidGrasp("approach_height must be a positive distance")
        if not self.frame:
            raise InvalidGrasp("a grasp needs a frame to be expressed in")

        reach = math.hypot(self.grasp_point[0], self.grasp_point[1])
        if not MIN_REACH <= reach <= MAX_REACH:
            raise InvalidGrasp(
                f"the grasp point sits {reach:.3f} m from the base axis, outside "
                f"the usable band [{MIN_REACH}, {MAX_REACH}] m"
            )

    @property
    def top_of_object(self) -> float:
        """Height of the object's upper face."""
        return self.object_centre[2] + self.object_size[2] / 2.0

    @property
    def grasp_point(self) -> Point:
        """Where the tool sits when it takes the object: on its top face."""
        x, y, _ = self.object_centre
        return (x, y, self.top_of_object)

    @property
    def approach_point(self) -> Point:
        """Where the tool waits before descending, straight above the grasp."""
        x, y, z = self.grasp_point
        return (x, y, z + self.approach_height)

    @property
    def orientation(self) -> Quaternion:
        return top_down_orientation(self.yaw)

    @property
    def descent(self) -> float:
        """How far the tool travels straight down, in metres."""
        return self.approach_height

    def reach_at_grasp(self) -> float:
        """Horizontal distance from the base axis to the grasp point."""
        return math.hypot(self.grasp_point[0], self.grasp_point[1])
