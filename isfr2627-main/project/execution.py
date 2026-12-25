"""Carry out the plan, check every step, and repair what goes wrong.

Per step: check the preconditions, run the skill, then store the effects only
if it succeeded. After a failure, change what the robot believes and make a
new plan from there. The old plan is never patched.
"""

from __future__ import annotations

import collections
import logging
from collections.abc import Callable
from dataclasses import dataclass

from isfr.knowledge.ontology import ISFR
from isfr.planning.plans import Step
from isfr.skills.base import Outcome, Skill, Termination
from isfr.skills.catalogue import default_registry
from project.planning import make_plan
from project.state import State

log = logging.getLogger("project")

# The reason a skill gives when the drink is not where it was believed to be.
NOT_SEEN = "object not seen"
# The reason a skill gives when the hand turns out to be empty, or the drink fell.
LOST = "lost the drink"
MAX_TRIES = 2  # failures with one drink before the next one is tried
MAX_PLANS = 8  # a hard stop, so the robot cannot keep trying forever


@dataclass(frozen=True)
class Result:
    delivered: bool
    reason: str
    plans: int


def execute(state: State, make_skill: Callable[[Step], Skill]) -> Result:
    """Deliver the order. `make_skill` turns a step into a skill that can run:
    a simulated one in the tests, the real one in Webots."""
    failures: collections.Counter = collections.Counter()
    for number in range(1, MAX_PLANS + 1):
        if state.place is None:
            return _stop("the robot is lost", number - 1)
        steps = make_plan(state)
        if steps is None:
            return _stop("no plan: no drink can be delivered", number - 1)
        log.info("plan %d: %s", number, " ".join(s.skill for s in steps))
        if _run(steps, state, make_skill, failures):
            log.info("delivered")
            return Result(True, "delivered", number)
    return _stop(f"gave up after {MAX_PLANS} plans", MAX_PLANS)


def _stop(reason: str, plans: int) -> Result:
    log.info("stopped: %s", reason)
    return Result(False, reason, plans)


def _run(steps, state: State, make_skill, failures) -> bool:
    """Run the steps in order. False as soon as a new plan is needed."""
    registry = default_registry()
    for step in steps:
        spec = registry.spec(step.skill)
        missing = state.missing(spec, step)
        if missing:
            log.info("  %s: not started, no longer true: %s", step, _names(missing))
            return False
        skill = make_skill(step)
        verdict = skill.run_to_completion(max_ticks=getattr(skill, "max_ticks", 500))
        if verdict.outcome is not Outcome.SUCCESS:
            log.info("  %s: FAILED, %s", step, verdict.reason)
            _learn(step, skill, verdict, state, failures)
            return False
        state.apply(spec, step)
        log.info("  %s: ok", step)
    return state.delivered


def _learn(step: Step, skill, verdict: Termination, state: State, failures) -> None:
    """The one place where a failure changes what the robot believes."""
    state.forget_positioning()
    if step.skill == "navigate-to":
        # It has already marked the blocked edges in the graph itself.
        state.stand_at(skill.place)
        return
    drink = step.arguments[0]
    if verdict.reason == NOT_SEEN:
        state.kg.belief.remove((drink, ISFR.objectAt, None))
        log.info("  learned: %s is not there", _short(drink))
        return
    if verdict.reason == LOST:
        state.let_go(drink)
        log.info("  learned: %s is lost", _short(drink))
        return
    failures[drink] += 1
    if failures[drink] >= MAX_TRIES:
        state.given_up.add(drink)
        log.info("  learned: giving up on %s", _short(drink))


def _short(iri) -> str:
    return str(iri).rsplit("#", 1)[-1]


def _names(atoms) -> str:
    return ", ".join(
        f"({' '.join((a.predicate, *map(_short, a.args)))})" for a in atoms
    )
