"""Every launch file in this package must at least build its description.

This catches typos, bad imports and misspelled substitutions in a second,
instead of after Gazebo has finished starting. It does not check that the
launch actually works: that is what the integration tests are for, later.
"""
import ast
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


def _loose_substitutions(path: Path) -> list:
    """Names passed to a node as a bare substitution, with no type to coerce to.

    A launch substitution resolves to text, and a parameter declared with a
    float default refuses an integer: `tf_seconds:=30` dies with
    InvalidParameterTypeException while `tf_seconds:=30.0` is fine. Nothing
    warns, the launch builds, and the node crashes on the one value a person is
    most likely to type. Wrapping in `ParameterValue` with a `value_type` is the
    fix, and this finds the places that have not been wrapped.

    Scoped to `parameters=` on purpose. The substitutions in `launch_arguments=`
    go to another launch file rather than to a node, and coercing those would be
    wrong.
    """
    found = []
    for node in ast.walk(ast.parse(path.read_text())):
        if not isinstance(node, ast.keyword) or node.arg != "parameters":
            continue

        coerced = set()
        for inner in ast.walk(node.value):
            if (
                isinstance(inner, ast.Call)
                and isinstance(inner.func, ast.Name)
                and inner.func.id == "ParameterValue"
            ):
                coerced.update(id(child) for child in ast.walk(inner))

        for inner in ast.walk(node.value):
            if (
                isinstance(inner, ast.Call)
                and isinstance(inner.func, ast.Name)
                and inner.func.id == "LaunchConfiguration"
                and id(inner) not in coerced
            ):
                name = inner.args[0].value if inner.args else "<unnamed>"
                found.append(f"{name} (line {inner.lineno})")
    return found


@pytest.mark.parametrize("path", LAUNCH_FILES, ids=lambda p: p.name)
def test_every_parameter_substitution_says_what_type_it_is(path: Path) -> None:
    loose = _loose_substitutions(path)
    assert not loose, (
        f"{path.name} hands a node a bare substitution: {', '.join(loose)}. "
        "Wrap it in ParameterValue(..., value_type=...) so a round number is "
        "not read as an integer against a parameter declared double."
    )
