"""The same guards cell_description runs, applied to the semantics.

The SRDF reaches move_group as a node parameter exactly as the URDF reaches
robot_state_publisher, so it is open to the same two traps. See
cell_description/test/test_descriptions.py for what each one costs.
"""

from __future__ import annotations

import re
import xml.dom.minidom
from pathlib import Path

import pytest
import yaml

SRDF_DIR = Path(__file__).resolve().parent.parent / "srdf"
SEMANTICS = sorted(SRDF_DIR.glob("*.xacro"))


def test_there_is_a_semantic_description_to_check():
    assert SEMANTICS, f"no .xacro files under {SRDF_DIR}"


@pytest.mark.parametrize("path", SEMANTICS, ids=lambda p: p.name)
def test_it_is_well_formed_xml(path: Path):
    xml.dom.minidom.parse(str(path))


@pytest.mark.parametrize("path", SEMANTICS, ids=lambda p: p.name)
def test_no_comment_holds_a_double_hyphen(path: Path):
    offenders = [
        (n, line.strip())
        for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1)
        if "--" in line.replace("<!--", "").replace("-->", "")
    ]
    assert not offenders, f"{path.name} has a double hyphen in a comment: {offenders}"


@pytest.mark.parametrize("path", SEMANTICS, ids=lambda p: p.name)
def test_no_line_looks_like_the_start_of_a_yaml_mapping(path: Path):
    offenders = [
        (n, line.strip())
        for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1)
        if re.search(r":(\s|$)", line) and not re.search(r'="[^"]*:[^"]*"', line)
    ]
    assert not offenders, (
        f"{path.name} has a colon followed by a space or ending a line, which "
        f"makes launch_ros fail to read it as a node parameter: {offenders}"
    )


@pytest.mark.parametrize("path", SEMANTICS, ids=lambda p: p.name)
def test_it_survives_the_yaml_sniff_that_launch_does(path: Path):
    yaml.safe_load(path.read_text(encoding="utf-8"))
