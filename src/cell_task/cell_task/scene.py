"""The obstacles in the cell, as plain geometry.

No ROS here, for the same reason as `task.py`: the arithmetic is the part
worth testing, and testing it should not need a planning scene, a simulator
or a ROS graph. `scene_node.py` turns these into MoveIt messages.

All distances are metres. All boxes are axis-aligned, which is enough for a
table, a wall or a crate, and keeps the overlap maths honest. A rotated
obstacle would need an oriented bounding box, and the day that is needed is
the day to write it — not before.
"""

from __future__ import annotations

from dataclasses import dataclass, field


Point = tuple[float, float, float]


@dataclass(frozen=True)
class Box:
    """An axis-aligned box obstacle, positioned by its centre."""

    name: str
    size: Point
    centre: Point
    frame: str = "world"

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("a box needs a name: MoveIt keys the scene by it")
        if len(self.size) != 3 or len(self.centre) != 3:
            raise ValueError("size and centre are three numbers each")
        if any(d <= 0.0 for d in self.size):
            raise ValueError(f"box '{self.name}' has a non-positive side: {self.size}")
        if not self.frame.strip():
            raise ValueError("a box needs a reference frame")

    @property
    def half_extents(self) -> Point:
        x, y, z = self.size
        return (x / 2.0, y / 2.0, z / 2.0)

    @property
    def min_corner(self) -> Point:
        return tuple(c - h for c, h in zip(self.centre, self.half_extents))

    @property
    def max_corner(self) -> Point:
        return tuple(c + h for c, h in zip(self.centre, self.half_extents))

    def contains(self, point: Point) -> bool:
        """True when the point is inside the box, boundary included."""
        return all(
            lo <= p <= hi
            for p, lo, hi in zip(point, self.min_corner, self.max_corner)
        )

    def clearance_to(self, point: Point) -> float:
        """Distance from the point to the nearest face. Zero when inside.

        Useful before asking MoveIt for anything: a grasp pose that sits
        inside an obstacle is not a planning failure, it is a bad request,
        and catching it here costs microseconds instead of five seconds of
        OMPL searching for a path that cannot exist.
        """
        gaps = [
            max(lo - p, 0.0, p - hi)
            for p, lo, hi in zip(point, self.min_corner, self.max_corner)
        ]
        return sum(g * g for g in gaps) ** 0.5

    def overlaps(self, other: "Box") -> bool:
        """True when two boxes intersect. Boxes that only touch do not."""
        if self.frame != other.frame:
            raise ValueError(
                f"cannot compare '{self.name}' in '{self.frame}' with "
                f"'{other.name}' in '{other.frame}': different frames"
            )
        return all(
            a_lo < b_hi and b_lo < a_hi
            for a_lo, a_hi, b_lo, b_hi in zip(
                self.min_corner, self.max_corner,
                other.min_corner, other.max_corner,
            )
        )


@dataclass(frozen=True)
class Scene:
    """The obstacles the planner should know about."""

    boxes: tuple[Box, ...] = field(default_factory=tuple)

    def __post_init__(self) -> None:
        names = [b.name for b in self.boxes]
        duplicates = {n for n in names if names.count(n) > 1}
        if duplicates:
            raise ValueError(
                f"duplicate obstacle names: {sorted(duplicates)}. "
                "MoveIt keys collision objects by name, so a repeat would "
                "silently replace the first one."
            )

    def clearance_to(self, point: Point) -> float:
        """Distance to the nearest obstacle. Zero when inside one."""
        if not self.boxes:
            return float("inf")
        return min(b.clearance_to(point) for b in self.boxes)

    def blocking(self, point: Point) -> tuple[Box, ...]:
        """Every obstacle that contains the point."""
        return tuple(b for b in self.boxes if b.contains(point))


#: The obstacle milestone 3 plans around: a low wall on the robot's right,
#: inside its reach, placed so a straight path between the two sides of it
#: is impossible and the planner has to go over the top.
DEFAULT_OBSTACLE = Box(
    name="wall",
    size=(0.08, 0.60, 0.40),
    centre=(0.45, 0.00, 0.20),
    frame="world",
)
