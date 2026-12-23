"""Every launch file in this package must at least build its description.

This catches typos, bad imports and misspelled substitutions in a second,
instead of after Gazebo has finished starting. It does not check that the
launch actually works: that is what the integration tests are for, later.
"""
import importlib.util
from pathlib import Path

import pytest

LAUNCH_DIR = Path(__file__).resolve().parent.parent / "launch"
LAUNCH_FILES = sorted(LAUNCH_DIR.glob("*.launch.py"))


def _load(path: Path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_there_is_at_least_one_launch_file() -> None:
    assert LAUNCH_FILES, f"no *.launch.py found under {LAUNCH_DIR}"


@pytest.mark.parametrize("path", LAUNCH_FILES, ids=lambda p: p.name)
def test_launch_description_builds(path: Path) -> None:
    module = _load(path)
    assert hasattr(module, "generate_launch_description"), (
        f"{path.name} has no generate_launch_description()"
    )
    description = module.generate_launch_description()
    assert description.entities, f"{path.name} produced an empty LaunchDescription"
