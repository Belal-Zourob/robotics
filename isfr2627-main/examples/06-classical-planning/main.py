"""Week 6 example: Gripper planned, then searched blind and with heuristics, then without a robot.

    PYTHONPATH=. python3 examples/06-classical-planning/main.py [--limit SECONDS]

Gripper is a classic planning domain. A robot with two grippers carries balls
from one room to another. The script prints a plan for two balls from Fast
Downward, then runs three pyperplan searches on the same problem with 2, 4, 6
and more balls and prints the plan length, the nodes expanded and the seconds
taken. It stops after the first row in which any search takes longer than the
limit (default 10 s). The admissible search is the slowest in total, so it sets
the end of the table. Bonet and Geffner report that with h_max in place of
h_add, the HSP planners show the same exponential growth on Gripper as the
Graphplan-based ones, since h_max is almost useless where the subgoals are
mostly independent.
Last, it removes the one fact that puts the robot in a room and asks for a
plan again.

The domain is gripper.pddl. The problem is built in problem().
"""

from __future__ import annotations

import argparse
import io
import logging
import re
import tempfile
import time
from pathlib import Path

from unified_planning.engines import PlanGenerationResultStatus
from unified_planning.io import PDDLReader
from unified_planning.shortcuts import OneshotPlanner, get_environment

HERE = Path(__file__).resolve().parent
DOMAIN = HERE / "gripper.pddl"
# name: (pyperplan search, pyperplan heuristic)
SEARCHES = {
    "blind": ("bfs", None),
    "admissible": ("astar", "hmax"),
    "greedy": ("gbf", "hff"),
}


def problem(n: int, robot: bool = True) -> str:
    """The problem with ``n`` balls to move from rooma to roomb."""
    balls = " ".join(f"ball{i}" for i in range(1, n + 1))
    facts = [f"(at ball{i} rooma)" for i in range(1, n + 1)]
    facts += ["(free left)", "(free right)"]
    if robot:
        facts.append("(at-robby rooma)")
    goal = " ".join(f"(at ball{i} roomb)" for i in range(1, n + 1))
    return (
        "(define (problem gripper-problem)\n"
        "  (:domain gripper)\n"
        f"  (:objects rooma roomb - room left right - gripper {balls} - ball)\n"
        f"  (:init {' '.join(facts)})\n"
        f"  (:goal (and {goal})))\n"
    )


def solve_fd(domain_path: Path, problem_text: str):
    """The actions of the plan Fast Downward finds, or None if it finds none exists."""
    get_environment().credits_stream = None
    parsed = PDDLReader().parse_problem_string(
        Path(domain_path).read_text(), problem_text
    )
    with OneshotPlanner(name="fast-downward") as planner:
        result = planner.solve(parsed, output_stream=None)
    if result.plan:
        return result.plan.actions
    if result.status in (
        PlanGenerationResultStatus.UNSOLVABLE_PROVEN,
        PlanGenerationResultStatus.UNSOLVABLE_INCOMPLETELY,
    ):
        return None
    raise RuntimeError(f"Fast Downward returned no plan, status {result.status.name}")


def search(name: str, n: int) -> tuple:
    """Run one pyperplan search on ``n`` balls: (length, nodes expanded, seconds)."""
    from pyperplan.planner import HEURISTICS, search_plan
    from pyperplan.planner import SEARCHES as ENGINE

    algorithm, heuristic = SEARCHES[name]
    with tempfile.TemporaryDirectory() as tmp:
        problem_path = Path(tmp) / "problem.pddl"
        problem_path.write_text(problem(n))
        log = io.StringIO()
        logging.basicConfig(level=logging.INFO, stream=log, force=True)
        start = time.perf_counter()
        plan = search_plan(
            str(DOMAIN),
            str(problem_path),
            ENGINE[algorithm],
            HEURISTICS[heuristic] if heuristic else None,
        )
        seconds = time.perf_counter() - start
    found = re.findall(r"(\d+) Nodes expanded", log.getvalue())
    return (
        None if plan is None else len(plan),
        int(found[-1]) if found else None,
        seconds,
    )


def main(limit: float = 10.0) -> None:
    plan = solve_fd(DOMAIN, problem(2))
    print(f"plan for 2 balls, {len(plan)} steps:")
    for step in plan:
        args = " ".join(p.object().name for p in step.actual_parameters)
        print(f"  {step.action.name} {args}")

    print(f"\n{'balls':>5}  {'search':<10}{'length':>6}{'expanded':>10}{'seconds':>9}")
    n = 2
    while True:
        slowest = 0.0
        for name in SEARCHES:
            length, expanded, seconds = search(name, n)
            length = "none" if length is None else length
            expanded = "?" if expanded is None else expanded
            print(f"{n:>5}  {name:<10}{length:>6}{expanded:>10}{seconds:>9.2f}")
            slowest = max(slowest, seconds)
        if slowest > limit:
            break
        n += 2

    plan = solve_fd(DOMAIN, problem(2, robot=False))
    print(
        "\nwithout (at-robby rooma): "
        + ("no plan" if plan is None else f"a plan of {len(plan)} steps")
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--limit", type=float, default=10.0)
    main(parser.parse_args().limit)
