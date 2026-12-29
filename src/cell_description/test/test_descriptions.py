"""Guards on the robot descriptions that are cheaper to test than to debug.

Both of these cost an evening once.

An XML comment cannot contain a double hyphen. Writing a heading and
underlining it with hyphens, which is a natural thing to do, produces a file
that no XML parser will read.

A colon followed by a space, or a colon ending a line, cannot appear in the
description either, comments included. Nothing in XML objects to it, and xacro
expands the file happily. It breaks much later and somewhere else. The launch
files that bring a robot up pass the expanded URDF straight into a node
parameter, and launch_ros infers that parameter's type by trying to read the
value as YAML first. A line such as "The cell: a UR5e with a gripper" then
looks like the start of a YAML mapping, the parse fails, and the launch dies
with a message about robot_description that says nothing about comments. The
stock descriptions never hit it because their comments happen not to contain
the pattern.
"""

from __future__ import annotations

import re
import xml.dom.minidom
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

URDF_DIR = Path(__file__).resolve().parent.parent / "urdf"
DESCRIPTIONS = sorted(URDF_DIR.glob("*.xacro"))


def test_there_are_descriptions_to_check():
    assert DESCRIPTIONS, f"no .xacro files under {URDF_DIR}"


@pytest.mark.parametrize("path", DESCRIPTIONS, ids=lambda p: p.name)
def test_the_description_is_well_formed_xml(path: Path):
    xml.dom.minidom.parse(str(path))


@pytest.mark.parametrize("path", DESCRIPTIONS, ids=lambda p: p.name)
def test_no_comment_holds_a_double_hyphen(path: Path):
    offenders = [
        (n, line.strip())
        for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1)
        if "--" in line.replace("<!--", "").replace("-->", "")
    ]
    assert not offenders, (
        f"{path.name} has a double hyphen, which is illegal inside an XML "
        f"comment: {offenders}"
    )


@pytest.mark.parametrize("path", DESCRIPTIONS, ids=lambda p: p.name)
def test_no_line_looks_like_the_start_of_a_yaml_mapping(path: Path):
    text = path.read_text(encoding="utf-8")
    offenders = [
        (n, line.strip())
        for n, line in enumerate(text.splitlines(), 1)
        if re.search(r":(\s|$)", line) and not re.search(r'="[^"]*:[^"]*"', line)
    ]
    assert not offenders, (
        f"{path.name} has a colon followed by a space or ending a line, which "
        f"makes launch_ros fail to read the expanded URDF as a node parameter. "
        f"Rewrite the sentence without it: {offenders}"
    )


@pytest.mark.parametrize("path", DESCRIPTIONS, ids=lambda p: p.name)
def test_the_description_survives_the_yaml_sniff_that_launch_does(path: Path):
    """The check that actually matters, done the way launch_ros does it."""
    yaml.safe_load(path.read_text(encoding="utf-8"))


@pytest.mark.parametrize("path", DESCRIPTIONS, ids=lambda p: p.name)
def test_surface_friction_is_written_in_both_engine_dialects(path: Path):
    """A surface described for one engine runs on default friction under the other.

    Every physics engine reads friction from its own dialect of the surface
    element and ignores the rest. In gz-physics 7 dartsim takes it from the
    ode element and bullet-featherstone from the bullet element, and a
    missing dialect is not an error: the engine quietly uses 1.0. That makes
    this the kind of mistake that produces plausible numbers rather than a
    failure, which is why it is worth a test rather than a comment.

    Descriptions with no surface friction at all pass, having nothing to
    disagree about.
    """
    for friction in ET.parse(path).getroot().iter("friction"):
        ode = friction.find("ode")
        bullet = friction.find("bullet")
        if ode is None and bullet is None:
            continue

        assert ode is not None, f"{path.name} gives bullet a friction and dartsim none"
        assert bullet is not None, f"{path.name} gives dartsim a friction and bullet none"
        assert ode.findtext("mu") == bullet.findtext("friction"), (
            f"{path.name} gives the two engines different friction"
        )
        assert ode.findtext("mu2") == bullet.findtext("friction2"), (
            f"{path.name} gives the two engines different secondary friction"
        )
