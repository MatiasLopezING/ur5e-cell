"""Rigid transforms, so one pose can be expressed in another's frame.

Why this exists. The part's pose in the world, after the arm has lifted it, is
the sum of two independent things: where the arm took it, and how it sat in the
fingers when they closed. Six runs of the same sequence showed those two
separate cleanly into groups 520 micrometres apart, and no single world
coordinate can tell them apart. The benchmark needs them apart, so the part has
to be measured relative to `grasp_link` rather than relative to the world.

Composing two poses to get a third is arithmetic, and arithmetic does not need a
robot, a simulator or a running graph to be checked. No ROS import here, as in
the rest of this package's logic.

Conventions
-----------
A quaternion is (x, y, z, w), the order `geometry_msgs/Quaternion` and
`gz.msgs.Quaternion` both use, with w the scalar part. The written form usually
puts the scalar first, q = s<v1, v2, v3>, so the two orders are one
transposition apart and confusing them is silent rather than loud.

Roll, pitch and yaw here are turns about x, y and z of the *fixed* frame,
composed as R = Rz(yaw) Ry(pitch) Rx(roll). In the standard taxonomy that makes
them a Cardan set, ZYX, and not an Euler set: Euler sets repeat an axis, ZYZ or
XYX and so on, and turn about the current frame, while Cardan sets use all three
axes and turn about the fixed one. The distinction matters because the two read
the same on paper and differ in the answer.

This is what `gz model -p` prints and what tf2 means by RPY. Both the product
and the composition below follow tf2's own definitions, in
tf2/include/tf2/LinearMath/Quaternion.hpp, `setRPY` and `operator*`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

Point = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]  # x, y, z, w

#: Below this, a quaternion is too close to all zeros to be a rotation.
SMALLEST_NORM = 1e-9

IDENTITY: Quaternion = (0.0, 0.0, 0.0, 1.0)


class InvalidPose(ValueError):
    """The numbers given do not describe a position and a rotation."""


def _triple(what: str, values) -> Point:
    numbers = tuple(float(v) for v in values)
    if len(numbers) != 3:
        raise InvalidPose(f"{what} needs three numbers, got {len(numbers)}")
    return numbers


def multiply(left: Quaternion, right: Quaternion) -> Quaternion:
    """The Hamilton product, as tf2's `operator*` defines it.

    The same thing as the form it is usually written in, a scalar
    s1 s2 - v1 . v2 over a vector s1 v2 + s2 v1 + v1 x v2. A test computes that
    form separately and requires the two to agree, rather than taking the
    equivalence on trust.
    """
    x1, y1, z1, w1 = left
    x2, y2, z2, w2 = right
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 + y1 * w2 + z1 * x2 - x1 * z2,
        w1 * z2 + z1 * w2 + x1 * y2 - y1 * x2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def conjugate(quaternion: Quaternion) -> Quaternion:
    """The rotation undone. For a unit quaternion this is the inverse."""
    x, y, z, w = quaternion
    return (-x, -y, -z, w)


def residual(nominal: Quaternion, measured: Quaternion) -> Quaternion:
    """How far `measured` is from `nominal`: the turn from one to the other.

    Needed because an absolute angle is the wrong thing to report when the
    expected value is not zero. A part sitting square in a downward-pointing
    tool differs from that tool by a half turn, so its roll reads near pi, and
    a part that rolls two milliradians the other way reads near minus pi: a
    physical change of two milliradians printed as a change of six thousand.
    Dividing the expected turn out puts a square seat at zero, where a small
    change stays a small number.
    """
    return multiply(conjugate(nominal), measured)


def rotate(quaternion: Quaternion, point: Point) -> Point:
    """Turn a point by a rotation: q (p, 0) q*.

    The point goes in as a pure quaternion, scalar part zero, and comes back out
    of the vector part. Written as this sandwich rather than the shorter
    cross-product form, so that it can only ever be as wrong as `multiply` is.
    """
    x, y, z, _ = multiply(
        multiply(quaternion, (point[0], point[1], point[2], 0.0)),
        conjugate(quaternion),
    )
    return (x, y, z)


@dataclass(frozen=True)
class Pose:
    """A position and a rotation, together: where something is and how it lies.

    The orientation is normalised on construction. A transform read from TF
    arrives with a quaternion a few floating-point bits off unit, and leaving
    that to accumulate through a composition is how a measurement grows an
    error nobody is looking for. An all-zero quaternion is not a rotation and
    is refused rather than normalised.
    """

    position: Point
    orientation: Quaternion = IDENTITY

    def __post_init__(self) -> None:
        object.__setattr__(self, "position", _triple("a position", self.position))

        values = tuple(float(v) for v in self.orientation)
        if len(values) != 4:
            raise InvalidPose(
                f"a quaternion needs four numbers, got {len(values)}"
            )
        norm = math.sqrt(sum(value * value for value in values))
        if norm < SMALLEST_NORM:
            raise InvalidPose("an all-zero quaternion is not a rotation")
        object.__setattr__(
            self, "orientation", tuple(value / norm for value in values)
        )

    @classmethod
    def from_rpy(cls, position, rpy) -> "Pose":
        """A pose from a position and fixed-axis roll, pitch and yaw.

        This is what `gz model -p` prints, so it is how a reading from the
        simulator becomes a pose. Fixed-frame ZYX, pre-multiplied:
        R = Rz(yaw) Ry(pitch) Rx(roll).
        """
        roll, pitch, yaw = _triple("an orientation in roll, pitch and yaw", rpy)
        sr, cr = math.sin(roll / 2.0), math.cos(roll / 2.0)
        sp, cp = math.sin(pitch / 2.0), math.cos(pitch / 2.0)
        sy, cy = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        return cls(
            position,
            (
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy,
            ),
        )

    def rpy(self) -> Point:
        """The roll, pitch and yaw this rotation amounts to.

        The inverse of `from_rpy`, for reporting a measurement in the same
        terms the simulator prints it in. Pitch is clamped before the arcsine
        because a quaternion a hair off unit can otherwise ask for the sine of
        something just past one.

        Three angles are a minimal representation of a rotation and they pay for
        it with a singularity. At a pitch of exactly plus or minus a quarter
        turn the first and third axes line up, a degree of freedom is lost and
        roll and yaw stop being separately defined: gimbal lock. A round trip
        through this function is not meaningful there, which is why the test
        that checks the round trip keeps pitch away from it. Nothing is wrong
        with the quaternion at that attitude; it is the reading in three angles
        that cannot be inverted.
        """
        x, y, z, w = self.orientation
        sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        return (
            math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
            math.asin(sin_pitch),
            math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
        )

    def inverse(self) -> "Pose":
        """The transform that undoes this one.

        As a matrix, [R t] inverts to [R transposed, minus R transposed times
        t]. For a unit quaternion the conjugate is that transpose, so the
        position is the old one turned by the conjugate and negated.
        """
        undone = conjugate(self.orientation)
        back = rotate(undone, self.position)
        return Pose((-back[0], -back[1], -back[2]), undone)

    def compose(self, other: "Pose") -> "Pose":
        """This transform followed by `other`: self * other.

        As matrices, [R1 t1][R2 t2] = [R1 R2, t1 + R1 t2], which is the two
        lines below: the rotations multiply, and the second position is turned
        by the first rotation before being added. Not commutative, as composing
        poses never is.
        """
        turned = rotate(self.orientation, other.position)
        return Pose(
            (
                self.position[0] + turned[0],
                self.position[1] + turned[1],
                self.position[2] + turned[2],
            ),
            multiply(self.orientation, other.orientation),
        )


def relative(reference: Pose, measured: Pose) -> Pose:
    """`measured` seen from `reference`, both given in the same frame.

    The one call the benchmark makes: with `grasp_link` as the reference and
    the part as the measurement, both in the world, this is where the part sits
    between the jaws, with the arm's own motion divided out.

    In the algebra of poses, with W the world, G the tool and P the part, it is
    the identity that falls out of the group's own rules: the pose of P in G is
    the inverse of the pose of G in W, composed with the pose of P in W.
    """
    return reference.inverse().compose(measured)


def reading(pose: Pose) -> str:
    """A pose in the units the benchmark records: millimetres and milliradians.

    Not a convenience. The quantities that decide this comparison differ in the
    third decimal of a millimetre — six runs agreed on 600.017 mm and the groups
    they fall into are 0.5 mm apart — and a pose printed in metres hides that
    behind leading zeros. Pure, and tested, because a factor of a thousand in
    the wrong place would corrupt every entry in the record and look fine.
    """
    x, y, z = pose.position
    roll, pitch, yaw = pose.rpy()
    return (
        f"xyz [{x * 1000.0:+.3f} {y * 1000.0:+.3f} {z * 1000.0:+.3f}] mm, "
        f"rpy [{roll * 1000.0:+.3f} {pitch * 1000.0:+.3f} {yaw * 1000.0:+.3f}] mrad"
    )
