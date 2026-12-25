"""Tests for the pick-and-place sequence. No ROS, no simulator, milliseconds."""
import pytest

from cell_task.task import Outcome, PickPlaceTask, Step

OK = Outcome(ok=True)


def run_to_completion(task: PickPlaceTask) -> list[Step]:
    seen = [task.step]
    while not task.finished:
        seen.append(task.advance(OK))
    return seen


def test_happy_path_reaches_done() -> None:
    task = PickPlaceTask()
    seen = run_to_completion(task)
    assert seen[-1] is Step.DONE
    assert task.failure == ""


def test_every_step_is_visited_once() -> None:
    task = PickPlaceTask()
    seen = run_to_completion(task)
    assert len(seen) == len(set(seen)), "a step repeated; the sequence loops"
    assert Step.FAILED not in seen


def test_failure_stops_the_task_and_keeps_the_reason() -> None:
    task = PickPlaceTask()
    task.advance(OK)  # IDLE -> LOCATE
    assert task.advance(Outcome(ok=False, reason="object out of reach")) is Step.FAILED
    assert task.finished
    assert task.failure == "object out of reach"


def test_failure_without_a_reason_still_explains_itself() -> None:
    task = PickPlaceTask()
    task.advance(Outcome(ok=False))
    assert "IDLE" in task.failure


def test_holding_the_object_only_between_grasp_and_release() -> None:
    task = PickPlaceTask()
    holding = {}
    while not task.finished:
        holding[task.step] = task.holding_object
        task.advance(OK)
    assert holding[Step.GRASP] and holding[Step.LIFT] and holding[Step.TRANSFER]
    assert not holding[Step.APPROACH]
    assert not holding[Step.RELEASE]


def test_advancing_a_finished_task_is_an_error() -> None:
    task = PickPlaceTask()
    run_to_completion(task)
    with pytest.raises(RuntimeError):
        task.advance(OK)


def test_reset_starts_over() -> None:
    task = PickPlaceTask()
    task.advance(Outcome(ok=False, reason="boom"))
    task.reset()
    assert task.step is Step.IDLE and task.failure == ""


# HOME is first because everything after it is planned, and planning from a
# rank-deficient configuration produces paths that cannot be executed. The
# cell's own boot pose measured zero, so this ordering is a precondition
# rather than a nicety.
def test_homing_happens_before_anything_is_planned() -> None:
    seen = run_to_completion(PickPlaceTask())
    assert Step.HOME in seen
    assert seen.index(Step.HOME) < seen.index(Step.LOCATE)
    assert seen.index(Step.HOME) < seen.index(Step.APPROACH)


def test_the_first_move_out_of_idle_is_homing() -> None:
    task = PickPlaceTask()
    assert task.step is Step.IDLE
    assert task.advance(OK) is Step.HOME


def test_the_arm_is_not_holding_anything_while_homing_or_locating() -> None:
    task = PickPlaceTask()
    for expected in (Step.HOME, Step.LOCATE, Step.APPROACH, Step.DESCEND):
        task.advance(OK)
        assert task.step is expected
        assert not task.holding_object


def test_a_failure_while_homing_never_reaches_the_workpiece() -> None:
    task = PickPlaceTask()
    task.advance(OK)
    assert task.step is Step.HOME
    assert task.advance(Outcome(ok=False, reason="boot pose is singular")) is Step.FAILED
    assert "singular" in task.failure
    assert not task.holding_object
