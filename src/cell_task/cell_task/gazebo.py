"""Asking Gazebo to move a body, from outside ROS.

Everything else in this package reaches the simulator through ROS: the
workpiece is spawned by `ros_gz_sim create`, the arm is driven by controllers.
Putting a body back where it started is the one thing in this stack with no
ROS interface. Gazebo exposes it as a transport service,
`/world/<world>/set_pose`, and `gz service` is the client that ships with the
simulator, so the reset shells out exactly once.

What lives here is the part of that call which is easy to get wrong and worth
testing: the request itself. A quaternion of all zeros is not a rotation, and
the service accepts it without complaint and leaves the body with an invalid
orientation. The identity is w = 1.

No ROS import, so the request can be checked without a simulator and without a
running Gazebo.
"""

from __future__ import annotations

#: How long `gz service` waits for a reply, in milliseconds.
DEFAULT_TIMEOUT_MS = 3000


class InvalidPlacement(ValueError):
    """The body cannot be put where it was asked to go."""


def set_pose_request(name: str, centre) -> str:
    """The text of a `gz.msgs.Pose` naming a model and where to put it.

    Only a position and an orientation: the message has no velocity field, and
    that absence is the reason the reset waits before calling this. `set_pose`
    moves a body without stopping it, so a cube teleported while it is still
    falling arrives at the right place carrying the wrong speed.
    """
    if not name:
        raise InvalidPlacement("a body has to be named to be moved")

    coordinates = tuple(float(c) for c in centre)
    if len(coordinates) != 3:
        raise InvalidPlacement(
            f"a position needs three coordinates, got {len(coordinates)}"
        )

    x, y, z = coordinates
    return (
        f'name: "{name}", '
        f"position: {{x: {x:.6f}, y: {y:.6f}, z: {z:.6f}}}, "
        "orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}"
    )


def set_pose_argv(
    world: str,
    name: str,
    centre,
    timeout_ms: int = DEFAULT_TIMEOUT_MS,
) -> list:
    """The whole `gz service` command line, as a list for subprocess.

    A list and never a string, so that a name with a space in it stays one
    argument and nothing is ever handed to a shell to re-split.
    """
    if not world:
        raise InvalidPlacement("a world has to be named for a body to move in it")
    if int(timeout_ms) <= 0:
        raise InvalidPlacement("the timeout has to be positive")

    return [
        "gz",
        "service",
        "-s",
        f"/world/{world}/set_pose",
        "--reqtype",
        "gz.msgs.Pose",
        "--reptype",
        "gz.msgs.Boolean",
        "--timeout",
        str(int(timeout_ms)),
        "--req",
        set_pose_request(name, centre),
    ]


def moved(output: str) -> bool:
    """Whether `gz service` reported that the body actually moved.

    The reply is a `gz.msgs.Boolean` printed as `data: true`. Two failures
    look different and both have to be caught: a body Gazebo does not know
    answers `data: false`, and a service nobody is serving answers with
    nothing at all, since `gz service` prints an empty reply rather than
    failing.
    """
    return "data: true" in (output or "").replace("\n", " ")
