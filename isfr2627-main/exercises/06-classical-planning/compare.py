"""Compare blind and heuristic search on the problems check.py wrote.

    PYTHONPATH=. python3 exercises/06-classical-planning/compare.py [--limit SECONDS] [TASK ...]

Runs each configuration on out/<task>/domain.pddl and problem.pddl in its
own process, stops it after the time limit, and prints the plan length, the
number of nodes expanded and the seconds taken, grounding included. Run
check.py first. The default tasks are a and d. The counts are repeatable from
run to run.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import json
import logging
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
# name: (engine, search or Fast Downward alias, heuristic)
CONFIGURATIONS = {
    "blind": ("pyperplan", "bfs", None),
    "admissible": ("pyperplan", "astar", "hmax"),
    "greedy": ("pyperplan", "gbf", "hff"),
    "fast-downward": ("fast-downward", "lama-first", None),
}
LIMIT = 120.0


def run_one(name: str, directory: Path) -> dict:
    engine, search, heuristic = CONFIGURATIONS[name]
    domain, problem = Path(directory) / "domain.pddl", Path(directory) / "problem.pddl"
    if engine == "pyperplan":
        from pyperplan.planner import HEURISTICS, SEARCHES, search_plan

        log = io.StringIO()
        logging.basicConfig(level=logging.INFO, stream=log, force=True)
        start = time.perf_counter()
        plan = search_plan(
            str(domain),
            str(problem),
            SEARCHES[search],
            HEURISTICS[heuristic] if heuristic else None,
        )
        found = re.findall(r"(\d+) Nodes expanded", log.getvalue())
    else:
        from unified_planning.io import PDDLReader
        from unified_planning.shortcuts import OneshotPlanner, get_environment

        get_environment().credits_stream = None
        start = time.perf_counter()
        parsed = PDDLReader().parse_problem(str(domain), str(problem))
        with OneshotPlanner(
            name=engine, params={"fast_downward_alias": search}
        ) as planner:
            result = planner.solve(parsed, output_stream=None)
        plan = result.plan.actions if result.plan else None
        messages = " ".join(m.message for m in result.log_messages or [])
        found = re.findall(r"Expanded (\d+) state", messages)
    return {
        "length": None if plan is None else len(plan),
        "expansions": int(found[-1]) if found else None,
        "seconds": time.perf_counter() - start,
    }


def measure(name: str, directory: Path, limit: float = LIMIT) -> dict | None:
    """``run_one`` in a child process; None if it runs past ``limit`` seconds.

    A child that exits with an error, or prints no result, gives
    ``{"failed": True}``.
    """
    process = subprocess.Popen(
        [sys.executable, __file__, "--one", name, str(directory)],
        stdout=subprocess.PIPE,
        text=True,
        # pyperplan breaks ties through set and dict order, which the hash seed changes
        env={**os.environ, "PYTHONHASHSEED": "0"},
        start_new_session=os.name != "nt",
    )
    try:
        out, _ = process.communicate(timeout=limit)
    except (subprocess.TimeoutExpired, KeyboardInterrupt) as stopped:
        # Fast Downward runs in grandchild processes, so stop the whole group.
        with contextlib.suppress(ProcessLookupError):
            if os.name == "nt":
                process.kill()
            else:
                os.killpg(process.pid, signal.SIGKILL)
        process.communicate()
        if isinstance(stopped, KeyboardInterrupt):
            raise
        return None
    lines = out.strip().splitlines()
    if process.returncode != 0 or not lines:
        return {"failed": True}
    return json.loads(lines[-1])


def main(out: Path = HERE / "out", tasks=("a", "d"), limit: float = LIMIT) -> list:
    return [
        (task, name, measure(name, Path(out) / task, limit))
        for task in tasks
        for name in CONFIGURATIONS
    ]


def show(rows) -> None:
    print(
        f"{'task':<5}{'configuration':<15}{'length':>8}{'expanded':>12}{'seconds':>10}"
    )
    for task, name, r in rows:
        if r is None:
            print(f"{task:<5}{name:<15}{'timeout':>8}")
        elif r.get("failed"):
            print(f"{task:<5}{name:<15}{'failed':>8}")
        else:
            length = "none" if r["length"] is None else r["length"]
            expanded = "?" if r["expansions"] is None else r["expansions"]
            print(f"{task:<5}{name:<15}{length:>8}{expanded:>12}{r['seconds']:>10.2f}")


if __name__ == "__main__":
    if sys.argv[1:2] == ["--one"]:
        print(json.dumps(run_one(sys.argv[2], Path(sys.argv[3]))))
    else:
        parser = argparse.ArgumentParser()
        parser.add_argument("--limit", type=float, default=LIMIT)
        parser.add_argument("tasks", nargs="*", default=["a", "d"])
        args = parser.parse_args()
        show(main(HERE / "out", args.tasks, args.limit))
