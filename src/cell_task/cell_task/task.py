"""The pick-and-place sequence, as pure Python.

Deliberately free of ROS: no rclpy import anywhere in this file. The sequence
is the part worth testing, and testing it should not need a running robot, a
simulator or a ROS graph. The motion nodes in this package are the thin layer
that connects it to MoveIt. Nothing drives this sequence yet; milestone 4 is
where it starts driving them.

This is the same separation the arm project used for its kinematics, and the
reason is the same: logic that only depends on its inputs can be checked in
milliseconds, so you check it constantly.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto


class Step(Enum):
    """Where the task is. FAILED and DONE are terminal."""

    IDLE = auto()
    LOCATE = auto()        # ask perception where the object is
    APPROACH = auto()      # move above the object, gripper open
    DESCEND = auto()       # straight down to the grasp pose
    GRASP = auto()         # close the gripper
    LIFT = auto()          # straight up, carrying the object
    TRANSFER = auto()      # move above the place pose
    RELEASE = auto()       # open the gripper
    RETREAT = auto()       # back to a safe pose
    DONE = auto()
    FAILED = auto()


#: What runs after what, when a step reports success.
_NEXT: dict[Step, Step] = {
    Step.IDLE: Step.LOCATE,
    Step.LOCATE: Step.APPROACH,
    Step.APPROACH: Step.DESCEND,
    Step.DESCEND: Step.GRASP,
    Step.GRASP: Step.LIFT,
    Step.LIFT: Step.TRANSFER,
    Step.TRANSFER: Step.RELEASE,
    Step.RELEASE: Step.RETREAT,
    Step.RETREAT: Step.DONE,
}

#: Steps after which the gripper is holding the object.
_CARRYING = {Step.GRASP, Step.LIFT, Step.TRANSFER}


@dataclass(frozen=True)
class Outcome:
    """What one step reported back."""

    ok: bool
    reason: str = ""


class PickPlaceTask:
    """Drives the sequence one step at a time.

    The caller executes each step however it likes - through MoveIt, against a
    mock, or in a test - and reports the Outcome. This class only decides what
    comes next and what the failure means.
    """

    def __init__(self) -> None:
        self._step = Step.IDLE
        self._failure = ""

    @property
    def step(self) -> Step:
        return self._step

    @property
    def finished(self) -> bool:
        return self._step in (Step.DONE, Step.FAILED)

    @property
    def failure(self) -> str:
        """Why it failed, or an empty string if it did not."""
        return self._failure

    @property
    def holding_object(self) -> bool:
        """True when the gripper should be holding the object right now.

        Needed on failure: dropping the object in mid-air and retreating with
        a closed empty gripper are different recoveries.
        """
        return self._step in _CARRYING

    def advance(self, outcome: Outcome) -> Step:
        """Report the result of the current step and get the next one."""
        if self.finished:
            raise RuntimeError(f"task already finished in {self._step.name}")

        if not outcome.ok:
            self._failure = outcome.reason or f"{self._step.name} failed without a reason"
            self._step = Step.FAILED
            return self._step

        self._step = _NEXT[self._step]
        return self._step

    def reset(self) -> None:
        self._step = Step.IDLE
        self._failure = ""
