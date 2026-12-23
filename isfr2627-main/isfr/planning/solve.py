"""Solve a generated problem and map each plan step back to a skill (P1.5).

The planner is any engine name `unified-planning` accepts, such as
"fast-downward", "fast-downward-opt" or "pyperplan" (week 6 spec, 5.1).
"""

from __future__ import annotations

from unified_planning.engines import PlanGenerationResultStatus as Status
from unified_planning.shortcuts import OneshotPlanner, get_environment

from isfr.planning.pddl import Encoded
from isfr.planning.plans import Step

SOLVED = {Status.SOLVED_SATISFICING, Status.SOLVED_OPTIMALLY}
UNSOLVABLE = {Status.UNSOLVABLE_PROVEN, Status.UNSOLVABLE_INCOMPLETELY}


def solve(encoded: Encoded, planner: str = "fast-downward") -> list[Step] | None:
    """The plan as skills with IRIs bound, or None when no plan exists."""
    get_environment().credits_stream = None
    if (
        planner.startswith("pyperplan")
        and encoded.problem.kind.has_existential_conditions()
    ):
        raise ValueError(
            f"{planner} cannot solve a goal over a drink class "
            "(task field 'drink_class'); use fast-downward"
        )
    with OneshotPlanner(name=planner) as engine:
        result = engine.solve(encoded.problem, output_stream=None)
    if result.status in UNSOLVABLE:
        return None
    if result.status not in SOLVED:
        raise RuntimeError(f"{planner}: {result.status.name}")
    return [
        Step(
            a.action.name,
            tuple(encoded.objects[p.object().name] for p in a.actual_parameters),
        )
        for a in result.plan.actions
    ]
