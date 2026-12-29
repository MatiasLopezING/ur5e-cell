"""Describing the workpiece to Gazebo.

The same box has to exist twice: once for MoveIt, as a collision object in the
planning scene, and once for Gazebo, as a body with mass and friction that the
physics engine integrates. They are different descriptions of the same thing
and they must not drift, so both are built from the one entry in cell.yaml.

No ROS import here. Turning a box and a density into SDF is string formatting
over arithmetic, and it is checked without a simulator.

Why the friction is written twice
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
Each physics engine reads friction from its own dialect of the surface
element and ignores the others, so a body described in one dialect runs with
whatever the other engine defaults to. In gz-physics 7, dartsim takes the
coefficient from the ode element, and says so in a comment of its own at
SDFFeatures.cc line 927. bullet-featherstone takes it from the bullet
element, at SDFFeatures.cc line 1278, and never looks at the ode one; its
default when the element is missing is 1.0.

So the same coefficient is written in both dialects. Without that, swapping
the engine silently changes the physics the measurement is about, and the
comparison stops being a comparison of engines.
"""

from __future__ import annotations

from dataclasses import dataclass

from cell_task.scene import Box

#: Roughly the density of the nylon and ABS that machined test parts are made
#: of, and close enough to water that the numbers are easy to sanity check.
DEFAULT_DENSITY = 1000.0

#: Coefficient of friction between the workpiece and whatever touches it.
#: Gazebo's own default is 1.0. Grasping with a parallel jaw depends on this
#: directly: the jaws hold the part by friction alone, so this is the first
#: number to reach for when a grasp slips.
#:
#: Read `cell.yaml` rather than this when you want to know what the cell
#: actually uses. This is the fallback, and a fallback that silently differs
#: from the configuration is how a measurement comes to mean something other
#: than what it says.
DEFAULT_FRICTION = 1.0


class InvalidBody(ValueError):
    """The box cannot be turned into a physical body."""


@dataclass(frozen=True)
class BoxInertia:
    """Mass and the diagonal of the inertia tensor of a uniform box."""

    mass: float
    ixx: float
    iyy: float
    izz: float


def box_inertia(size: tuple[float, float, float], density: float) -> BoxInertia:
    """Mass and principal moments of a uniform rectangular block.

    For a box of mass m and sides a, b, c the moment about the axis along a is
    m (b^2 + c^2) / 12, and likewise for the other two.
    """
    a, b, c = size
    if min(size) <= 0.0:
        raise InvalidBody("every side of the body must be positive")
    if density <= 0.0:
        raise InvalidBody("density must be positive")
    mass = density * a * b * c
    k = mass / 12.0
    return BoxInertia(
        mass=mass,
        ixx=k * (b * b + c * c),
        iyy=k * (a * a + c * c),
        izz=k * (a * a + b * b),
    )


def box_sdf(
    box: Box,
    density: float = DEFAULT_DENSITY,
    friction: float = DEFAULT_FRICTION,
) -> str:
    """An SDF model of `box`, ready for `ros_gz_sim create -string`.

    The pose is left at the origin: `create` is given -x -y -z separately, so
    where the body goes stays in one place rather than being baked in here.
    """
    # Box refuses an empty name on construction, so there is nothing to check
    # here: the invariant lives where the type is defined.
    if friction < 0.0:
        raise InvalidBody("friction cannot be negative")
    a, b, c = box.size
    inertia = box_inertia(box.size, density)
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{box.name}">
    <link name="link">
      <inertial>
        <mass>{inertia.mass:.6f}</mass>
        <inertia>
          <ixx>{inertia.ixx:.9f}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{inertia.iyy:.9f}</iyy><iyz>0</iyz>
          <izz>{inertia.izz:.9f}</izz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>{a:.6f} {b:.6f} {c:.6f}</size></box></geometry>
        <surface>
          <friction>
            <!-- The same number twice, once per engine dialect. -->
            <ode><mu>{friction:.3f}</mu><mu2>{friction:.3f}</mu2></ode>
            <bullet>
              <friction>{friction:.3f}</friction>
              <friction2>{friction:.3f}</friction2>
            </bullet>
          </friction>
        </surface>
      </collision>
      <visual name="visual">
        <geometry><box><size>{a:.6f} {b:.6f} {c:.6f}</size></box></geometry>
        <material>
          <ambient>0.85 0.45 0.1 1</ambient>
          <diffuse>0.9 0.5 0.12 1</diffuse>
          <specular>0.2 0.2 0.2 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""
