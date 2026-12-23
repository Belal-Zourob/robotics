"""The D2 skill contract: an option plus declared preconditions and effects.

A skill is an option — initiation set, policy, termination — with a
termination that distinguishes success from failure, because a failed
termination is what triggers replanning (D2, DECISIONS.md). This module is
the contract and nothing else: no robot, no bridge, no I/O. It must import
on a machine with no simulator and no model weights.

`can_start` / `step` / `is_done` are driven one tick at a time — that is
what P1.6's behaviour tree needs. `run_to_completion` is a thin helper that
resets the skill, loops them to a verdict, and cleans up on every exit
(including an exception) via `reset()`/`on_terminate()`, so a skill is
demonstrable, and rerunnable, on its own.
"""

from __future__ import annotations

import abc
import contextlib
import dataclasses
import enum


class Outcome(enum.Enum):
    RUNNING = "running"
    SUCCESS = "success"
    FAILURE = "failure"


@dataclasses.dataclass(frozen=True)
class Termination:
    """The verdict from `is_done`: still running, or terminal with a reason.

    `__bool__` is true once the skill has terminated either way, so
    `if skill.is_done(state):` reads naturally and P1.6 gets `reason` to log
    and to replan on. Build these with `Termination.succeeded()` /
    `Termination.failed(reason)` / `Termination.RUNNING`, never by hand.
    """

    outcome: Outcome
    reason: str = ""

    def __bool__(self) -> bool:
        return self.outcome is not Outcome.RUNNING

    @classmethod
    def succeeded(cls, reason: str = "") -> "Termination":
        return cls(Outcome.SUCCESS, reason)

    @classmethod
    def failed(cls, reason: str) -> "Termination":
        return cls(Outcome.FAILURE, reason)


Termination.RUNNING = Termination(Outcome.RUNNING)


@dataclasses.dataclass(frozen=True)
class Atom:
    """A predicate applied to arguments, in PDDL shape: `(holding ?obj)`.

    Deliberately D3-agnostic: predicate and argument strings, not IRIs. P1.4
    owns the ontology namespace, and minting one here would mean reconciling
    two IRI choices later — the same argument DECISIONS.md records for the
    bus's JSON-LD `@context`. The planner (P1.5) reads these; the KG mapping
    is applied on top, later.
    """

    predicate: str
    args: tuple[str, ...] = ()
    negated: bool = False

    def __str__(self) -> str:
        inner = " ".join((self.predicate, *self.args))
        atom = f"({inner})"
        return f"(not {atom})" if self.negated else atom


class Skill(abc.ABC):
    """An option with declared preconditions and effects.

    Subclasses set `name` and implement `can_start` (the initiation set),
    `step` (the policy, one tick), and `is_done` (the termination). `sense`
    gathers whatever `can_start` / `step` / `is_done` read; the default is
    empty for skills that take their state straight from the argument.

    `Skill.step(obs)` is the policy. `Robot.step()` advances the simulator.
    Both names are fixed by their own specs — do not "fix" the collision.
    """

    name: str

    @abc.abstractmethod
    def can_start(self, state: dict) -> bool:
        """Whether `state` is in the initiation set."""

    @abc.abstractmethod
    def step(self, obs: dict) -> None:
        """Advance the policy by one tick. Issues commands; returns nothing."""

    @abc.abstractmethod
    def is_done(self, state: dict) -> Termination:
        """The termination verdict for `state`."""

    def sense(self) -> dict:
        """Gather the inputs `can_start` / `step` / `is_done` need."""
        return {}

    def wait(self) -> None:
        """Yield until this skill's next control tick.

        The default does nothing, which is right only for a skill with no
        world to wait on — a pure computation, or the hand-rolled skills in
        the tests. A robot-backed skill overrides this to block on the
        simulator's heartbeat (`Robot.wait_for_sample`); the skill never
        advances the world itself, it only waits for it. One that forgets to
        override will spin `run_to_completion` against a re-read sample and,
        in sync mode, a frozen clock.
        """

    def reset(self) -> None:
        """Restore the skill to its pre-run state so the instance can be run
        again. The default does nothing; a skill that accumulates state
        across ticks (a policy with a filter, a stall detector) clears it
        here. `run_to_completion` calls this before every run."""

    def on_terminate(self, verdict: "Termination") -> None:
        """Release anything the policy left commanded — a driving motor, a
        held setpoint. Called once on every exit from `run_to_completion`,
        including an exception, with the verdict that ended the run
        (RUNNING-valued if an exception is propagating). The default does
        nothing.

        Called on a normal return, a failure this raises is a real problem
        (the cleanup itself did not happen) and propagates — do not swallow
        it here on the strength of "the bridge might be gone"; that call is
        `run_to_completion`'s to make, since only it knows whether an
        exception is already in flight."""

    def run_to_completion(self, *, max_ticks: int = 500) -> Termination:
        """Reset, check the initiation set once, then loop to termination.

        Each pass senses, checks `is_done`, steps the policy, and `wait`s
        for the next tick — so `is_done` always judges a sample no older
        than the last `step`. One pass is one tick, which makes `max_ticks`
        a meaningful budget; a skill with a tighter budget of its own
        enforces it in `is_done`.

        `on_terminate` runs on every exit, so a skill that leaves a motor
        driving gets it stopped whether the run ended in success, failure,
        the tick budget, or a BridgeError out of the bus. Its own failure is
        handled differently depending on which: if an exception is already
        propagating (the bridge may well be gone, which is *why* cleanup
        failed), on_terminate is best-effort and never masks that original
        exception; on a normal return there is nothing to mask, so a
        cleanup failure is a real fault and propagates — silently eating it
        there would report a verdict while the motor stayed commanded,
        exactly what these hooks exist to prevent.

        The same sensed dict is passed as both `state` and `obs`. D2 names
        them separately and the signatures keep that, but nothing yet
        distinguishes them; P1.3 splits them when it designs the observation
        space.
        """
        self.reset()
        verdict = Termination.RUNNING
        try:
            if not self.can_start(self.sense()):
                verdict = Termination.failed("initiation set not satisfied")
            else:
                for _ in range(max_ticks):
                    sensed = self.sense()
                    verdict = self.is_done(sensed)
                    if verdict:
                        break
                    self.step(sensed)
                    self.wait()
                else:
                    verdict = Termination.failed(f"exceeded {max_ticks} ticks")
        except BaseException:
            with contextlib.suppress(Exception):
                self.on_terminate(Termination.RUNNING)
            raise
        self.on_terminate(verdict)
        return verdict
