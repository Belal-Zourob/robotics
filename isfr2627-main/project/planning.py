"""The one place where knowledge becomes a plan.

In: the state, which is what the robot believes now.
Out: a list of steps, each a skill name with its arguments. The planner may
choose `fetch` as one action; it is always handed on as its separate steps.
"""

from __future__ import annotations

import logging

from isfr.knowledge.ontology import ISFR
from isfr.planning.pddl import Delivery, Task, problem
from isfr.planning.plans import Step, expand
from isfr.planning.solve import solve
from isfr.skills.catalogue import default_registry
from project.meta_actions import meta_actions
from project.state import State

log = logging.getLogger("project")

# The optimal engine: exercise 07 measured 7 steps from plain fast-downward
# where 6 are enough.
ENGINE = "fast-downward-opt"


def make_plan(state: State) -> list[Step] | None:
    """The shortest plan for the most preferred drink that can be delivered
    from here, or None when no drink can be."""
    kg, order, registry = state.kg, state.order, default_registry()
    # With a drink in the gripper only that one counts: a plan for another
    # would start by releasing it, which drops it on the floor.
    drinks = [state.held] if state.held else order.drinks
    for drink in drinks:
        if drink in state.given_up or kg.belief.value(drink, ISFR.objectAt) is None:
            continue
        task = Task(state.place, (Delivery(order.person, order.place, drink=drink),))
        steps = solve(problem(kg, task, registry, meta_actions(), state=state), ENGINE)
        if steps is not None:
            log.info("planner chose: %s", " ".join(map(str, steps)))
            return expand(steps, meta_actions(), registry)
    return None
