"""Guards on the cell's world, which decides which physics engine runs.

The world is the only way into the engine choice, because the bring-up this
cell includes builds its own gz_args and offers only world_file. That makes
this file load-bearing in a way a world usually is not, and the two things it
has to get right both fail quietly rather than loudly.

A world that declares any plugin of its own stops getting the default set
(gz-sim 8, src/SimulationRunner.cc, "If we have reached this point and no
world systems have been loaded"). Declaring Physics and forgetting
SceneBroadcaster gives a simulation that runs and cannot be seen, with nothing
in the log to say why.

And an engine that is named wrongly is not refused. It falls back, and the
run produces numbers under an engine nobody chose, which in a benchmark is
worse than a crash.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

xacro = pytest.importorskip("xacro")

WORLD = Path(__file__).resolve().parent.parent / "worlds" / "cell.sdf.xacro"

DART = "gz-physics-dartsim-plugin"
BULLET = "gz-physics-bullet-featherstone-plugin"

#: The systems the stock empty.sdf declares, which this world has to keep.
SYSTEMS = {
    "gz::sim::systems::Physics",
    "gz::sim::systems::UserCommands",
    "gz::sim::systems::SceneBroadcaster",
    "gz::sim::systems::Contact",
}


def expand(engine: str = DART, ground_friction: str = "1.0") -> ET.Element:
    document = xacro.process_file(
        str(WORLD), mappings={"engine": engine, "ground_friction": ground_friction}
    ).toxml()
    return ET.fromstring(document)


def test_the_world_exists_and_expands():
    assert WORLD.is_file(), f"no world at {WORLD}"
    assert expand().find("world") is not None


def test_the_world_is_still_called_empty():
    """Every measurement so far addressed /world/empty, and so does the reset.

    Renaming it would not break anything visibly. It would make every gz
    command in the worklog address a world that no longer exists, and the new
    numbers incomparable with the old ones.
    """
    assert expand().find("world").get("name") == "empty"


@pytest.mark.parametrize("engine", [DART, BULLET])
def test_the_engine_asked_for_is_the_engine_named(engine: str):
    physics = [
        p
        for p in expand(engine).iter("plugin")
        if p.get("name") == "gz::sim::systems::Physics"
    ]
    assert len(physics) == 1
    assert physics[0].findtext("engine/filename") == engine


def test_every_system_the_stock_world_declares_is_still_declared():
    declared = {p.get("name") for p in expand().iter("plugin")}
    assert SYSTEMS <= declared, f"missing: {sorted(SYSTEMS - declared)}"


def test_the_ground_gives_both_engines_the_same_friction():
    """The third surface of the experiment, after the fingers and the part.

    ADR-010 is about the first two. This is the same decision applied to the
    one the part rests on, which was running on a library default.
    """
    friction = expand(ground_friction="0.7").find(
        "world/model/link/collision/surface/friction"
    )
    assert friction is not None, "the ground plane declares no friction"
    assert float(friction.findtext("ode/mu")) == pytest.approx(0.7)
    assert float(friction.findtext("ode/mu2")) == pytest.approx(0.7)
    assert float(friction.findtext("bullet/friction")) == pytest.approx(0.7)
    assert float(friction.findtext("bullet/friction2")) == pytest.approx(0.7)


def test_the_physics_step_matches_the_world_the_baseline_was_measured_in():
    """One millisecond, as the stock empty.sdf uses.

    A different step would change the contact behaviour this cell is about to
    compare between engines, and the comparison would be measuring the step.
    """
    physics = expand().find("world/physics")
    assert float(physics.findtext("max_step_size")) == pytest.approx(0.001)
