"""`grasp` and `release`: the two provided gripper skills.

These are the reference implementations for P1.2's done-condition — a skill
that runs the whole D2 contract, including a real failure termination, on
`isfr.robot` alone. Neither is learned: closing a parallel gripper is a
fixed policy, and a learned one would be strictly worse (see `PLAN.md`).

Both drive the finger one way until it stops moving, then read *where* it
stopped. `grasp` closing: a finger that halts short of its stop has
something between the jaws (success); one that reaches the stop closed on
nothing (failure). `release` opening: a finger that reaches the open limit
has let go (success). `on_terminate()` stops the motor on every exit from
`run_to_completion` — success, failure, or the tick budget — which is why
`Robot.gripper_stop()` exists; `is_done` itself only reads state, it never
actuates. `on_terminate()` does not guard its own `gripper_stop()` call: a
failure there on a normal return is a real fault (the motor did not get
stopped) and must be visible, not swallowed on the guess that the bridge
is already gone. When an exception *is* already propagating out of
`sense`/`step`/`wait`, `run_to_completion` itself makes `on_terminate`
best-effort, so a genuinely dead bridge cannot mask the original error.

The skill never hardcodes a device name or a joint position: the finger is
reached through `Robot.gripper_*()` and its travel through
`Robot.gripper_limits()`, and the thresholds below are fractions of that
travel, so a world with a different gripper still works.
"""

from __future__ import annotations

import collections
from typing import TYPE_CHECKING

from isfr.robot import BridgeError
from isfr.skills.base import Skill, Termination

if TYPE_CHECKING:
    from isfr.robot import Robot


class _GripperSkill(Skill):
    """Shared machinery: drive the finger until it stalls, then judge.

    `_drive` and `_settled` are the two halves a subclass fills in — which
    way to move the finger, and what a stall at a given position means.
    """

    _WINDOW = 5  # samples compared to decide the finger has stopped
    # Both fractions of the finger's total travel, so no gripper-specific
    # constant leaks in.
    _STALL_BAND = 0.01  # spread across the window below this -> stopped
    _LIMIT_BAND = 0.05  # this close to a limit -> the finger reached it
    _START_MARGIN = 0.25  # Grasp.can_start: within this of open => ready to close
    _HELD_MARGIN = 0.1  # Release.can_start: past this from open => something is held

    def __init__(self, robot: "Robot", *, max_ticks: int = 200) -> None:
        self.robot = robot
        self._open, self._closed = robot.gripper_limits()
        self._travel = abs(self._closed - self._open)
        if self._travel == 0.0:
            # Webots reports min_position == max_position == 0 for an
            # unbounded joint (isfr/robot.py's set_joints already special-
            # cases this). Every threshold below is a fraction of _travel,
            # so a silent 0 would collapse can_start to "never" and read as
            # a wrong-but-plausible "initiation set not satisfied" instead
            # of the real cause.
            raise BridgeError(
                f"gripper finger motor reports no position range "
                f"({self._open}..{self._closed}) — {self.name} needs one"
            )
        self._recent: collections.deque[float] = collections.deque(maxlen=self._WINDOW)
        # Normally fires before run_to_completion's own max_ticks (default
        # 500) and gives the more useful reason string; run_to_completion's
        # budget is a generic backstop behind this one.
        self._budget = max_ticks
        self.reset()

    def reset(self) -> None:
        self._recent.clear()
        self._driving = False
        self._ticks = 0

    def sense(self) -> dict:
        return {"finger": self.robot.gripper_position()}

    def wait(self) -> None:
        self.robot.wait_for_sample()

    def step(self, obs: dict) -> None:
        if not self._driving:
            self._drive()
            self._driving = True
        self._recent.append(obs["finger"])
        self._ticks += 1

    def is_done(self, state: dict) -> Termination:
        if not self._driving:
            return Termination.RUNNING  # step() has not issued the command yet
        if self._ticks >= self._WINDOW:
            window = [*self._recent, state["finger"]][-self._WINDOW :]
            if max(window) - min(window) <= self._STALL_BAND * self._travel:
                return self._settled(state["finger"])
        if self._ticks >= self._budget:
            return Termination.failed(
                f"{self.name} did not settle within {self._budget} ticks"
            )
        return Termination.RUNNING  # still moving, or the window isn't full yet

    def on_terminate(self, verdict: Termination) -> None:
        # No try/except here: run_to_completion is the one that knows
        # whether an exception is already in flight, and only it is
        # positioned to decide whether this failing should stay quiet.
        self.robot.gripper_stop()

    def _at(self, pos: float, limit: float) -> bool:
        return abs(pos - limit) < self._LIMIT_BAND * self._travel

    def _drive(self) -> None:
        raise NotImplementedError

    def _settled(self, pos: float) -> Termination:
        raise NotImplementedError


class Grasp(_GripperSkill):
    """Close the gripper until it holds something or bottoms out empty."""

    name = "grasp"

    def can_start(self, state: dict) -> bool:
        # The finger must be open enough to close onto an object. Whether an
        # object is actually in front of the gripper is a world fact — the
        # (gripper-at ?obj) precondition — that the planner checks, not
        # something this skill can sense.
        return abs(state["finger"] - self._open) < self._START_MARGIN * self._travel

    def _drive(self) -> None:
        self.robot.gripper_close()

    def _settled(self, pos: float) -> Termination:
        if self._at(pos, self._closed):
            return Termination.failed("gripper closed on nothing")
        if self._at(pos, self._open):
            return Termination.failed("gripper did not close")
        return Termination.succeeded("holding the object")


class Release(_GripperSkill):
    """Open the gripper until the finger reaches its open limit."""

    name = "release"

    def can_start(self, state: dict) -> bool:
        # Something must be held: the finger is somewhere short of open.
        # (holding ?obj) itself is the planner's to check.
        return abs(state["finger"] - self._open) > self._HELD_MARGIN * self._travel

    def _drive(self) -> None:
        self.robot.gripper_open()

    def _settled(self, pos: float) -> Termination:
        if self._at(pos, self._open):
            return Termination.succeeded("gripper open")
        if self._at(pos, self._closed):
            return Termination.failed("gripper did not open")
        return Termination.failed("finger stalled before the open limit")
