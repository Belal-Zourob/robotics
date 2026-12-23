"""Check the week 6 micro-project: the domain, the problems and their plans.

    PYTHONPATH=. python3 exercises/06-classical-planning/check.py [--planner NAME]

Loads the base ontology, data/apartment/map.ttl and beliefs.ttl, calls the
functions in planner.py for each task in tasks/, writes the domain and each
problem to out/<task>/, and solves each problem. Every plan is replayed
against the skill catalogue's own preconditions and effects, from the
initial state your problem file states, so an action that drops a
precondition shows up here even when the planner accepted the plan.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import sys
import traceback
from dataclasses import dataclass, field
from pathlib import Path

from unified_planning.io import PDDLReader
from unified_planning.shortcuts import get_environment

import isfr
from isfr.knowledge.graph import KnowledgeGraph
from isfr.skills.base import Atom
from isfr.skills.catalogue import default_registry

HERE = Path(__file__).resolve().parent
DATA = Path(isfr.__file__).resolve().parent.parent / "data" / "apartment"
PLANNABLE = (
    "navigate-to",
    "place-base-for",
    "reach-to",
    "grasp",
    "release",
    "hand-over",
)
# Plan lengths under an admissible configuration; None means no plan exists.
EXPECTED = {"a": 6, "b": 5, "c": None, "d": 12}


@dataclass
class Outcome:
    length: int | None = None
    replay: str = ""
    steps: list = field(default_factory=list)
    error: str = ""


@dataclass
class Report:
    actions: list[str] = field(default_factory=list)
    tasks: dict[str, Outcome] = field(default_factory=dict)


def load_graph() -> KnowledgeGraph:
    """The base ontology and the reference map, with the stub's groundings as beliefs."""
    kg = KnowledgeGraph.load(DATA / "map.ttl")
    kg.belief.parse(DATA / "beliefs.ttl", format="turtle")
    return kg


def _module(directory: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, Path(directory) / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _atoms(nodes) -> set[tuple[str, tuple[str, ...]]]:
    out = set()
    for node in nodes:
        if node.is_and():
            out |= _atoms(node.args)
        else:
            out.add((node.fluent().name, tuple(a.object().name for a in node.args)))
    return out


def _binder(binding: dict[str, str]):
    def bound(atom):
        return (atom.predicate, tuple(binding.get(a, a) for a in atom.args))

    return bound


def _shown(state) -> str:
    return " ".join(sorted(str(Atom(p, args)) for p, args in state if p != "reachable"))


def replay(parsed, plan, registry) -> str:
    """'' if ``plan`` reaches the goal from ``parsed``'s initial state, else why not.

    The semantics are the registry's, not the domain file's: preconditions
    must hold, then deletes apply before adds.
    """
    state = {
        (k.fluent().name, tuple(a.object().name for a in k.args))
        for k, v in parsed.explicit_initial_values.items()
        if v.bool_constant_value()
    }
    for i, (name, args) in enumerate(plan):
        if name not in registry:
            return f"step {i}: {name} is not a registered skill"
        spec = registry.spec(name)
        if len(args) != len(spec.parameters):
            return f"step {i} {name}: takes {len(spec.parameters)} arguments, got {len(args)}"
        binding = dict(zip((f"?{p}" for p in spec.parameters), args))
        bound = _binder(binding)
        for atom in spec.preconditions:
            if (bound(atom) in state) == atom.negated:
                failed = Atom(*bound(atom), negated=atom.negated)
                return (
                    f"step {i} {name} {' '.join(args)}: precondition {failed}"
                    f" does not hold; state without reachable: {_shown(state)}"
                )
        state -= {bound(a) for a in spec.effects if a.negated}
        state |= {bound(a) for a in spec.effects if not a.negated}
    missing = _atoms(parsed.goals) - state
    return f"the goal is not reached: {sorted(missing)} missing" if missing else ""


def check_task(
    planner, task_path: Path, out: Path, engine: str
) -> tuple[Outcome, list[str]]:
    outcome, actions = Outcome(), []
    registry, kg = default_registry(), load_graph()
    task = json.loads(task_path.read_text())
    try:
        domain_text = planner.domain(registry)
        out.mkdir(parents=True, exist_ok=True)
        (out / "domain.pddl").write_text(domain_text)
        actions = [
            a.name for a in PDDLReader().parse_problem_string(domain_text).actions
        ]
        problem_text = planner.problem(kg, task, registry)
        (out / "problem.pddl").write_text(problem_text)
        parsed = PDDLReader().parse_problem_string(domain_text, problem_text)
        plan = planner.solve(domain_text, problem_text, engine)
        if plan is not None:
            outcome.length = len(plan)
            outcome.replay = replay(parsed, plan, registry)
            outcome.steps = planner.steps(plan, kg, task)
    except NotImplementedError as error:
        outcome.error = str(error)
    except Exception:  # noqa: BLE001 - student code may fail in any way
        outcome.error = traceback.format_exc(limit=3)
    return outcome, actions


def main(
    directory: Path = HERE, out: Path | None = None, engine: str = "fast-downward-opt"
) -> Report:
    get_environment().credits_stream = None
    planner = _module(directory, "planner")
    out = Path(out) if out is not None else HERE / "out"
    report = Report()
    for task_path in sorted((HERE / "tasks").glob("*.json")):
        outcome, actions = check_task(planner, task_path, out / task_path.stem, engine)
        report.tasks[task_path.stem] = outcome
        report.actions = report.actions or actions
    return report


def show(report: Report) -> None:
    print("Domain actions:", ", ".join(sorted(report.actions)) or "none")
    if sorted(report.actions) != sorted(PLANNABLE):
        print("  expected exactly:", ", ".join(sorted(PLANNABLE)))
    for name, o in report.tasks.items():
        print(f"\nTask {name}:")
        error = "  " + o.error.strip().replace("\n", "\n  ")
        if o.error and o.length is None:
            print(error)
            continue
        expected = EXPECTED.get(name)
        got = "no plan" if o.length is None else f"{o.length} steps"
        want = "none exists" if expected is None else f"{expected} steps"
        print(f"  {got} (shortest: {want})")
        if o.replay:
            print("  replay:", o.replay)
        for skill, args in o.steps:
            print(f"  ({skill} {' '.join(str(a) for a in args)})")
        if o.error:
            print(error)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--planner", default="fast-downward-opt")
    show(main(engine=parser.parse_args().planner))
