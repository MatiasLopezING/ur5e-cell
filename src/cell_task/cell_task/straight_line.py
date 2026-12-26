"""A straight line between two points, and what counts as having made it.

No ROS import. A line is two points, a resolution, and a rule about how much of
it has to succeed before the motion is worth executing.

The same thing serves the descent onto a workpiece and the lift away with it,
because the geometry does not care which way the tool is travelling. Only the
reasons differ: a descent that solves part way stops short of the part, and a
lift that solves part way leaves it hanging.

Why this motion is different from every one before it
-----------------------------------------------------
Homing and the approach gave MoveIt a goal and let it choose the path. This one
fixes the path: the tool must travel in a straight line, which is resolved
through the inverse Jacobian at every step. The joint speeds that asks for
depend entirely on the configuration the arm is in, and near a singularity they
run away. From the configuration Gazebo boots into the same descent has no
exact solution at all. That is why the node refuses to start below a
manipulability floor instead of finding out halfway down.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

Point = tuple[float, float, float]


class InvalidLine(ValueError):
    """The motion cannot be attempted."""


@dataclass(frozen=True)
class StraightLine:
    """A straight move from `start` to `end`, in metres, in the scene frame."""

    start: Point
    end: Point

    #: Spacing between the points MoveIt interpolates along the line. Smaller
    #: follows the line more faithfully and costs more to compute. Five
    #: millimetres over a ten centimetre descent is about twenty steps.
    max_step: float = 0.005

    #: How much of the line has to be solvable for the motion to be worth
    #: executing. The service reports the fraction it managed; anything short
    #: of the whole line means it ran into a joint limit, a collision or a
    #: configuration it could not resolve, and stopping partway down onto a
    #: workpiece is worse than not starting.
    min_fraction: float = 0.99

    def __post_init__(self) -> None:
        for name, triple in (("start", self.start), ("end", self.end)):
            if len(triple) != 3:
                raise InvalidLine(f"{name} needs three numbers")
            if not all(math.isfinite(v) for v in triple):
                raise InvalidLine(f"{name} holds a value that is not finite")
        if self.max_step <= 0.0:
            raise InvalidLine("max_step must be a positive distance")
        if not 0.0 < self.min_fraction <= 1.0:
            raise InvalidLine("min_fraction must be in (0, 1]")
        if self.distance <= 0.0:
            raise InvalidLine("a straight line has to cover some distance")

    @property
    def distance(self) -> float:
        return math.dist(self.start, self.end)

    @property
    def drop(self) -> float:
        """How far the tool falls. Negative when the move goes upward."""
        return self.start[2] - self.end[2]

    @property
    def rise(self) -> float:
        """How far the tool climbs. Negative when the move goes downward."""
        return -self.drop

    @property
    def is_vertical(self) -> bool:
        """True when the line only changes height, within a tenth of a millimetre.

        Deliberately blind to direction. A lift is as vertical as a descent, and
        a caller that needs to know which way it goes has `drop` and `rise`.
        """
        return (
            math.isclose(self.start[0], self.end[0], abs_tol=1e-4)
            and math.isclose(self.start[1], self.end[1], abs_tol=1e-4)
            and abs(self.drop) > 1e-4
        )

    @property
    def steps(self) -> int:
        """Roughly how many points MoveIt will interpolate along the line.

        The tolerance in the ceiling is not cosmetic. A 0.11 m descent in 5 mm
        steps is exactly twenty-two, but 0.11 is not representable in binary:
        the distance comes out as 0.11000000000000001, the division as
        22.000000000000004, and a bare ceiling reports twenty-three.
        """
        return max(1, math.ceil(self.distance / self.max_step - 1e-9))

    def accepts(self, fraction: float) -> bool:
        """Whether a reported fraction is enough to go ahead."""
        if not 0.0 <= fraction <= 1.0:
            raise InvalidLine(f"a fraction of {fraction} is not between 0 and 1")
        return fraction >= self.min_fraction

    def shortfall(self, fraction: float) -> float:
        """How far short of the end the solved path stops, in metres.

        The number that is actually worth printing when a motion is refused.
        'It solved to within 3 cm of the workpiece' says more than '0.73'.
        """
        if not 0.0 <= fraction <= 1.0:
            raise InvalidLine(f"a fraction of {fraction} is not between 0 and 1")
        return self.distance * (1.0 - fraction)
