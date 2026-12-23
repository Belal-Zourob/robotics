"""Compare planning with and without your fetch, part 2 of the micro-project.

    PYTHONPATH=. python3 exercises/07-planning-with-meta-actions/compare.py [--limit SECONDS] [TASK ...]

Builds each problem twice, once with the skills alone (flat) and once with
your fetch as an action the planner may choose (macro). The macro domain
takes its preconditions and effects from your derive. A wrong derivation
shows up here as a plan that fails the replay, as a longer plan than it
should be, or as no plan at all. Each configuration runs in its own process
and is stopped after the time limit. The default tasks are a and d, from
tasks/.

Each row gives the plan length as returned, the length once every
meta-action is replaced by its steps, the nodes expanded and the seconds
taken. Every plan is replayed in its expanded form against the skills' own
preconditions and effects, and its final state is checked against the goal.
A plan that fails the replay prints the failed step, the precondition and
the state, or the goal it misses, and the run goes on. A row with no plan
prints the planner's status.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ENGINES = ("fast-downward-opt", "fast-downward")
DOMAINS = ("flat", "macro")
CONFIGURATIONS = tuple((engine, domain) for engine in ENGINES for domain in DOMAINS)
LIMIT = 120.0
EXPANDED = re.compile(r"Expanded (\d+) state")


def _atom(encoded, key) -> tuple:
    return (
        key.fluent().name,
        tuple(str(encoded.objects[a.object().name]) for a in key.args),
    )


def _initial_atoms(encoded):
    from isfr.skills.base import Atom

    return [
        Atom(*_atom(encoded, key))
        for key, value in encoded.problem.explicit_initial_values.items()
        if value.bool_constant_value()
    ]


def _missed_goals(encoded, state) -> list[str]:
    """The goals of ``encoded`` that do not hold in the replay's final state."""
    from unified_planning.model import UPState
    from unified_planning.model.walkers import StateEvaluator

    problem = encoded.problem
    true, false = problem.environment.expression_manager.auto_promote(True, False)
    values = {
        key: (true if _atom(encoded, key) in state else false)
        if value.is_bool_constant()
        else value
        for key, value in problem.initial_values.items()
    }
    final = UPState(values, problem)
    evaluate = StateEvaluator(problem).evaluate
    return [
        str(goal)
        for goal in problem.goals
        if not evaluate(goal, final).bool_constant_value()
    ]


def _short(text: str) -> str:
    return re.sub(r"https?://[^\s#()]*#", "", text)


def _replay_message(failed, plan, state) -> str:
    index, atom = failed
    verb = "holds" if atom.negated else "does not hold"
    facts = sorted(
        f"({p} {' '.join(args)})" if args else f"({p})"
        for p, args in state
        if p != "reachable"
    )
    return _short(
        f"step {index} {plan[index]}: {atom} {verb}. State: {' '.join(facts)}"
    )


def run_one(task: str, domain: str, engine: str, directory: Path = HERE) -> dict:
    sys.path.insert(0, str(HERE))
    import check
    from unified_planning.shortcuts import OneshotPlanner, get_environment

    from isfr.planning.pddl import Task, problem
    from isfr.planning.plans import Step, expand, replay
    from isfr.skills.catalogue import default_registry

    get_environment().credits_stream = None
    directory = Path(directory)
    registry = default_registry()
    kg = check.load_graph(directory / "meta_actions.ttl")
    derived = ()
    if domain == "macro":
        derive = check._module(directory, "derive")
        try:
            derived = check.composites(kg, derive, registry, skip_rejected=True)
            if not derived:
                print(
                    "the macro domain holds no meta-action, so its rows will "
                    "match the flat rows. check.py reports why each was rejected.",
                    file=sys.stderr,
                )
        except NotImplementedError as error:
            sys.exit(f"derive.py is not written yet: {error}")
    encoded = problem(kg, Task.load(HERE / "tasks" / f"{task}.json"), registry, derived)

    start = time.perf_counter()
    with OneshotPlanner(name=engine) as planner:
        result = planner.solve(encoded.problem, output_stream=None)
    seconds = time.perf_counter() - start
    log = " ".join(m.message for m in result.log_messages or [])
    found = EXPANDED.findall(log)
    row = {
        "length": None,
        "expanded_length": None,
        "expansions": int(found[-1]) if found else None,
        "seconds": seconds,
        "replay": None,
        "status": result.status.name,
    }
    if result.plan is None:
        return row
    plan = [
        Step(
            a.action.name,
            tuple(encoded.objects[p.object().name] for p in a.actual_parameters),
        )
        for a in result.plan.actions
    ]
    expanded = expand(plan, derived, registry)
    row["length"], row["expanded_length"] = len(plan), len(expanded)
    replayed = replay(_initial_atoms(encoded), expanded, registry)
    if replayed.failed is not None:
        row["replay"] = _replay_message(replayed.failed, expanded, replayed.state)
    elif missed := _missed_goals(encoded, replayed.state):
        row["replay"] = _short(f"the end: goal {', '.join(missed)} does not hold")
    return row


def measure(
    task: str, domain: str, engine: str, limit: float = LIMIT, directory: Path = HERE
) -> dict | None:
    """``run_one`` in a child process; None if it runs past ``limit`` seconds.

    A child that exits with an error, or prints no result, gives
    ``{"failed": True}``. The error itself appears above the table.
    """
    process = subprocess.Popen(
        [sys.executable, __file__, "--one", task, domain, engine, str(directory)],
        stdout=subprocess.PIPE,
        text=True,
        env={
            **os.environ,
            "PYTHONPATH": os.pathsep.join(
                filter(None, [str(HERE.parents[1]), os.environ.get("PYTHONPATH")])
            ),
        },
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


def main(tasks=("a", "d"), limit: float = LIMIT, directory: Path = HERE) -> list:
    return [
        (task, domain, engine, measure(task, domain, engine, limit, directory))
        for task in tasks
        for engine, domain in CONFIGURATIONS
    ]


def show(rows) -> None:
    planned = {
        (task, domain, engine)
        for task, domain, engine, r in rows
        if r and not r.get("failed") and r["length"] is not None
    }
    print(
        f"{'task':<5}{'engine':<19}{'domain':<7}{'length':>7}{'expanded':>10}"
        f"{'expansions':>12}{'seconds':>9}"
    )
    for task, domain, engine, r in rows:
        head = f"{task:<5}{engine:<19}{domain:<7}"
        if r is None:
            print(f"{head}{'timeout':>7}")
        elif r.get("failed"):
            print(f"{head}{'failed':>7}")
        else:
            length = "none" if r["length"] is None else r["length"]
            expanded = "-" if r["expanded_length"] is None else r["expanded_length"]
            expansions = "?" if r["expansions"] is None else r["expansions"]
            print(
                f"{head}{length:>7}{expanded:>10}{expansions:>12}{r['seconds']:>9.2f}"
            )
            if r["replay"]:
                print(f"      replay failed at {r['replay']}")
            if domain == "macro" and r["length"] is None:
                note = f"      no plan with the macro ({r['status']})."
                if (task, "flat", engine) in planned:
                    note += (
                        " The flat row has one, so the macro domain is the "
                        "difference. Check your derive."
                    )
                print(note)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--one"]:
        print(json.dumps(run_one(*sys.argv[2:5], Path(sys.argv[5]))))
    else:
        parser = argparse.ArgumentParser()
        parser.add_argument("--limit", type=float, default=LIMIT)
        parser.add_argument("tasks", nargs="*", default=["a", "d"])
        args = parser.parse_args()
        show(main(args.tasks, args.limit))
