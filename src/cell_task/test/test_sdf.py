import xml.etree.ElementTree as ET

import pytest

from cell_task.scene import Box
from cell_task.sdf import (
    DEFAULT_DENSITY,
    InvalidBody,
    box_inertia,
    box_sdf,
)

CUBE = Box(name="workpiece", size=(0.05, 0.05, 0.05), centre=(0.60, 0.0, 0.025))


def test_a_five_centimetre_cube_weighs_what_it_should():
    # 0.05^3 m^3 at 1000 kg/m^3 is 125 grams.
    assert box_inertia(CUBE.size, DEFAULT_DENSITY).mass == pytest.approx(0.125)


def test_a_cube_has_the_same_moment_about_every_axis():
    i = box_inertia((0.05, 0.05, 0.05), DEFAULT_DENSITY)
    assert i.ixx == pytest.approx(i.iyy) == pytest.approx(i.izz)
    # m (b^2 + c^2) / 12 = 0.125 * 0.005 / 12
    assert i.ixx == pytest.approx(0.125 * (0.05**2 + 0.05**2) / 12)


def test_an_oblong_block_is_hardest_to_turn_about_its_short_axis():
    i = box_inertia((0.20, 0.05, 0.05), DEFAULT_DENSITY)
    assert i.iyy == pytest.approx(i.izz)
    assert i.ixx < i.iyy


def test_a_body_with_no_volume_or_no_density_is_refused():
    with pytest.raises(InvalidBody, match="positive"):
        box_inertia((0.0, 0.05, 0.05), DEFAULT_DENSITY)
    with pytest.raises(InvalidBody, match="density"):
        box_inertia((0.05, 0.05, 0.05), 0.0)


def test_the_sdf_parses_and_names_the_model():
    root = ET.fromstring(box_sdf(CUBE))
    assert root.tag == "sdf"
    model = root.find("model")
    assert model.get("name") == "workpiece"


def test_the_sdf_carries_mass_inertia_collision_and_visual():
    link = ET.fromstring(box_sdf(CUBE)).find("model/link")
    assert float(link.findtext("inertial/mass")) == pytest.approx(0.125)
    assert float(link.findtext("inertial/inertia/ixx")) > 0.0
    assert link.find("collision/geometry/box") is not None
    assert link.find("visual/geometry/box") is not None


def test_collision_and_visual_describe_the_same_block():
    link = ET.fromstring(box_sdf(CUBE)).find("model/link")
    collision = link.findtext("collision/geometry/box/size").split()
    visual = link.findtext("visual/geometry/box/size").split()
    assert collision == visual
    assert [float(v) for v in collision] == pytest.approx([0.05, 0.05, 0.05])


# The jaws will hold the part by friction alone, so this number is the first
# one to reach for when a grasp slips.
def test_friction_reaches_both_directions_of_the_contact():
    link = ET.fromstring(box_sdf(CUBE, friction=1.4)).find("model/link")
    ode = link.find("collision/surface/friction/ode")
    assert float(ode.findtext("mu")) == pytest.approx(1.4)
    assert float(ode.findtext("mu2")) == pytest.approx(1.4)


def test_the_same_friction_reaches_both_engines():
    """Each engine reads its own dialect and ignores the other.

    dartsim takes the coefficient from the ode element and
    bullet-featherstone from the bullet element; whichever is missing is not
    an error, it is a silent fall back to 1.0. A body carrying only one
    dialect therefore has one friction under one engine and another under the
    other, and a comparison between the engines would be measuring that
    instead of measuring the engines.
    """
    friction = ET.fromstring(box_sdf(CUBE, friction=1.4)).find(
        "model/link/collision/surface/friction"
    )
    for dialect, mu, mu2 in (
        ("ode", "mu", "mu2"),
        ("bullet", "friction", "friction2"),
    ):
        element = friction.find(dialect)
        assert element is not None, f"the {dialect} dialect is missing"
        assert float(element.findtext(mu)) == pytest.approx(1.4)
        assert float(element.findtext(mu2)) == pytest.approx(1.4)


def test_the_body_is_described_at_the_origin():
    # Where it goes is given to `create` as -x -y -z, so it is not baked in
    # here and cannot disagree with the planning scene copy.
    assert ET.fromstring(box_sdf(CUBE)).find("model/pose") is None


def test_negative_friction_is_refused():
    with pytest.raises(InvalidBody, match="friction"):
        box_sdf(CUBE, friction=-0.1)


# The name invariant lives in Box, not here: MoveIt keys the planning scene by
# it, so a nameless box never reaches the SDF generator in the first place.
def test_the_name_is_guaranteed_before_it_gets_here():
    with pytest.raises(ValueError, match="name"):
        Box(name="", size=(0.05, 0.05, 0.05), centre=(0.60, 0.0, 0.025))
