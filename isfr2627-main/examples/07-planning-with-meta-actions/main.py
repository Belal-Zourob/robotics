"""Week 7 example: Gripper with a macro, planned by an optimal and a satisficing engine.

    PYTHONPATH=. python3 examples/07-planning-with-meta-actions/main.py [--limit SECONDS]

Two domains plan the same problems, with n balls to carry from one room to
another:

    flat        gripper.pddl, the three actions of week 6 with a cost of 1 each
    macro       adds carry-two, pick, pick, move, drop, drop as one action

carry-two costs 5, what its five steps cost together. The macro shortens the
plan and adds ground actions, and the table shows which engine gains.

Two engines run on each domain. fast-downward-opt proves its plan cheapest.
fast-downward is satisficing and stops at the first plan its search finds. For
each run the table gives the plan length as returned, the length once every
macro is replaced by its steps, the states expanded and the seconds. It runs n
upwards from 2 and stops after the first n in which any run takes longer than
the limit (default 10 s).
"""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path

from unified_planning.io import PDDLReader
from unified_planning.shortcuts import OneshotPlanner, get_environment

HERE = Path(__file__).resolve().parent
DOMAINS = {
    "flat": HERE / "gripper.pddl",
    "macro": HERE / "gripper-macro.pddl",
}
ENGINES = ("fast-downward-opt", "fast-downward")
EXPANSION = {"carry-two": 5}


def problem(n: int) -> str:
    """The problem with ``n`` balls to move from rooma to roomb, minimising cost."""
    balls = " ".join(f"ball{i}" for i in range(1, n + 1))
    facts = [f"(at ball{i} rooma)" for i in range(1, n + 1)]
    facts += ["(free left)", "(free right)", "(at-robby rooma)", "(= (total-cost) 0)"]
    goal = " ".join(f"(at ball{i} roomb)" for i in range(1, n + 1))
    return (
        "(define (problem gripper-problem)\n"
        "  (:domain gripper)\n"
        f"  (:objects rooma roomb - room {balls} - ball)\n"
        f"  (:init {' '.join(facts)})\n"
        f"  (:goal (and {goal}))\n"
        "  (:metric minimize (total-cost)))\n"
    )


def run_one(domain_path: Path, problem_text: str, engine: str) -> dict:
    """Plan once: the plan length, its length with macros expanded, the states expanded and the seconds."""
    get_environment().credits_stream = None
    parsed = PDDLReader().parse_problem_string(
        Path(domain_path).read_text(), problem_text
    )
    with OneshotPlanner(name=engine) as planner:
        start = time.perf_counter()
        result = planner.solve(parsed)
        seconds = time.perf_counter() - start
    log = "\n".join(m.message for m in result.log_messages or [])
    found = re.findall(r"Expanded (\d+) state", log)
    steps = result.plan.actions if result.plan else []
    return {
        "length": len(steps) if result.plan else None,
        "expanded_length": (
            sum(EXPANSION.get(s.action.name, 1) for s in steps) if result.plan else None
        ),
        "expansions": int(found[-1]) if found else None,
        "seconds": seconds,
    }


def main(limit: float = 10.0) -> list[dict]:
    rows = []
    print(
        f"{'balls':>5}  {'domain':<11}{'engine':<19}"
        f"{'length':>6}{'expanded':>9}{'states':>9}{'seconds':>9}"
    )
    n = 2
    while True:
        text = problem(n)
        slowest = 0.0
        for domain, path in DOMAINS.items():
            for engine in ENGINES:
                row = run_one(path, text, engine)
                rows.append({"n": n, "domain": domain, "engine": engine, **row})
                length = "none" if row["length"] is None else row["length"]
                expanded = row["expanded_length"] or "none"
                states = "?" if row["expansions"] is None else row["expansions"]
                print(
                    f"{n:>5}  {domain:<11}{engine:<19}{length:>6}{expanded:>9}"
                    f"{states:>9}{row['seconds']:>9.2f}"
                )
                slowest = max(slowest, row["seconds"])
        if slowest > limit:
            return rows
        n += 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--limit", type=float, default=10.0)
    main(parser.parse_args().limit)
