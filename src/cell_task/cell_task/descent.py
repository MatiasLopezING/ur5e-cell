"""The straight line down onto the workpiece, and what counts as having made it.

No ROS import. A descent is two points, a resolution, and a rule about how much
of it has to succeed before the motion is worth executing.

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


class InvalidDescent(ValueError):
    """The descent cannot be attempted."""


@dataclass(frozen=True)
class Descent:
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
                raise InvalidDescent(f"{name} needs three numbers")
            if not all(math.isfinite(v) for v in triple):
                raise InvalidDescent(f"{name} holds a value that is not finite")
        if self.max_step <= 0.0:
            raise InvalidDescent("max_step must be a positive distance")
        if not 0.0 < self.min_fraction <= 1.0:
            raise InvalidDescent("min_fraction must be in (0, 1]")
        if self.distance <= 0.0:
            raise InvalidDescent("a descent has to cover some distance")

    @property
    def distance(self) -> float:
        return math.dist(self.start, self.end)

    @property
    def drop(self) -> float:
        """How far the tool falls. Positive when the move goes downward."""
        return self.start[2] - self.end[2]

    @property
    def is_vertical(self) -> bool:
        """True when the line is straight down, within a tenth of a millimetre."""
        return (
            math.isclose(self.start[0], self.end[0], abs_tol=1e-4)
            and math.isclose(self.start[1], self.end[1], abs_tol=1e-4)
            and self.drop > 0.0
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
            raise InvalidDescent(f"a fraction of {fraction} is not between 0 and 1")
        return fraction >= self.min_fraction

    def shortfall(self, fraction: float) -> float:
        """How far short of the end the solved path stops, in metres.

        The number that is actually worth printing when a descent is refused:
        'it solved to within 3 cm of the workpiece' says more than '0.73'.
        """
        if not 0.0 <= fraction <= 1.0:
            raise InvalidDescent(f"a fraction of {fraction} is not between 0 and 1")
        return self.distance * (1.0 - fraction)
