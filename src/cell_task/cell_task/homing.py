"""Deciding where home is, and whether the arm is already there.

No ROS import anywhere in this file, on purpose: a home pose is a list of six
numbers and a few rules about them, and none of that needs a robot, a simulator
or a running graph to be checked. home_node.py is the thin layer that takes what
this module decides and asks MoveIt to carry it out.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence

#: The arm's joints in kinematic order, base to tool. This is the order a
#: trajectory and a set of joint constraints are written in. It is NOT the
#: order joint_state_broadcaster publishes them in.
JOINT_NAMES: tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

#: Position limits in radians, taken from ur_description's joint_limits.yaml
#: for the UR5e. Note the elbow: UR limit it to half its mechanical range on
#: purpose, because the shoulder physically blocks it past about one pi and the
#: configuration space would otherwise split into two components with no path
#: between them. See the Theory map page in the wiki.
JOINT_LIMITS: dict[str, tuple[float, float]] = {
    "shoulder_pan_joint": (-2.0 * math.pi, 2.0 * math.pi),
    "shoulder_lift_joint": (-2.0 * math.pi, 2.0 * math.pi),
    "elbow_joint": (-math.pi, math.pi),
    "wrist_1_joint": (-2.0 * math.pi, 2.0 * math.pi),
    "wrist_2_joint": (-2.0 * math.pi, 2.0 * math.pi),
    "wrist_3_joint": (-2.0 * math.pi, 2.0 * math.pi),
}


class InvalidHomePose(ValueError):
    """The configured home pose cannot be used."""


@dataclass(frozen=True)
class HomePose:
    """Six joint positions, in kinematic order, in radians."""

    positions: tuple[float, ...]

    def __post_init__(self) -> None:
        if len(self.positions) != len(JOINT_NAMES):
            raise InvalidHomePose(
                f"a home pose needs {len(JOINT_NAMES)} joint positions, "
                f"got {len(self.positions)}"
            )
        for name, value in zip(JOINT_NAMES, self.positions):
            if not isinstance(value, (int, float)) or isinstance(value, bool):
                raise InvalidHomePose(f"{name}: {value!r} is not a number")
            if not math.isfinite(value):
                raise InvalidHomePose(f"{name}: {value} is not finite")
            low, high = JOINT_LIMITS[name]
            if not low <= value <= high:
                raise InvalidHomePose(
                    f"{name} = {value:.4f} rad is outside its limits "
                    f"[{low:.4f}, {high:.4f}]"
                )

    @classmethod
    def from_sequence(cls, values: Iterable[float]) -> "HomePose":
        return cls(tuple(float(v) for v in values))

    def named(self, prefix: str = "") -> tuple[tuple[str, float], ...]:
        """Joint name and position pairs, ready to become constraints."""
        return tuple((prefix + n, p) for n, p in zip(JOINT_NAMES, self.positions))

    def deviation_from(self, current: Sequence[float]) -> float:
        """Largest absolute joint error between `current` and this pose, in radians."""
        if len(current) != len(self.positions):
            raise ValueError(
                f"expected {len(self.positions)} joint positions, got {len(current)}"
            )
        return max(abs(c - p) for c, p in zip(current, self.positions))

    def reached_by(self, current: Sequence[float], tolerance: float) -> bool:
        """Whether every joint of `current` is within `tolerance` of this pose."""
        if tolerance < 0.0:
            raise ValueError("tolerance cannot be negative")
        return self.deviation_from(current) <= tolerance

    def degrees(self) -> tuple[float, ...]:
        return tuple(round(math.degrees(p), 2) for p in self.positions)


def reorder(
    names: Sequence[str],
    positions: Sequence[float],
    prefix: str = "",
) -> tuple[float, ...] | None:
    """Pull the six arm joints out of a JointState and put them in kinematic order.

    Returns None if any joint is missing or the two arrays disagree in length,
    which is the normal case while other publishers share the topic.

    cell_kinematics states the same rule in C++ for its own node. Each node
    needs it in its own language; the two test suites mirror each other.
    """
    if len(names) != len(positions):
        return None
    index = {n: i for i, n in enumerate(names)}
    out = []
    for joint in JOINT_NAMES:
        i = index.get(prefix + joint)
        if i is None:
            return None
        out.append(float(positions[i]))
    return tuple(out)
