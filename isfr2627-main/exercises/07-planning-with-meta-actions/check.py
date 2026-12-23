"""Check the week 7 micro-project, part 1: your validate and derive.

    PYTHONPATH=. python3 exercises/07-planning-with-meta-actions/check.py

Loads the base ontology, data/apartment/map.ttl and beliefs.ttl, adds the
meta-actions in meta_actions.ttl, and calls validate and then derive from
derive.py for each of them. One line per meta-action follows.

    name: rejected: <reason>     validate or derive refused it, or it
                                 declares something its steps already fix
    name                         derived; its preconditions and effects follow
    name: not written yet: ...   a function still raises NotImplementedError
    name: <traceback>            your code failed on it; the last lines of
                                 the traceback show where

A failure in one meta-action does not stop the others from being checked.
"""

from __future__ import annotations

import importlib.util
import sys
import traceback
from dataclasses import dataclass, field
from pathlib import Path

from rdflib import RDF, RDFS, Graph, URIRef

import isfr
from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.planning.plans import Composite
from isfr.skills.catalogue import default_registry

HERE = Path(__file__).resolve().parent
DATA = Path(isfr.__file__).resolve().parent.parent / "data" / "apartment"
STRUCTURE = {RDF.type, RDFS.label, RDFS.comment, ISFR.parameter, ISFR.step}


@dataclass
class Report:
    rejected: dict[str, str | None] = field(default_factory=dict)
    derived: dict[str, object] = field(default_factory=dict)


def load_graph(meta_actions: Path | None = None) -> KnowledgeGraph:
    """The base ontology, the reference map and the stub's groundings, plus
    the meta-actions in ``meta_actions`` (default: meta_actions.ttl here)."""
    kg = KnowledgeGraph.load(DATA / "map.ttl")
    kg.belief.parse(DATA / "beliefs.ttl", format="turtle")
    kg.map.parse(meta_actions or HERE / "meta_actions.ttl", format="turtle")
    return kg


def _module(directory: Path, name: str):
    spec = importlib.util.spec_from_file_location(
        f"student_{name}", Path(directory) / f"{name}.py"
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _indexed(graph: Graph, iri, link, index, value) -> list[str]:
    rows = [
        (int(graph.value(n, index)), str(graph.value(n, value)))
        for n in graph.objects(iri, link)
    ]
    return [v for _, v in sorted(rows)]


def _name(graph: Graph, iri) -> str:
    label = graph.value(iri, RDFS.label)
    return str(label) if label is not None else str(iri)


def _iris(graph: Graph) -> list:
    return sorted(graph.subjects(RDF.type, ISFR.MetaAction))


def _read_one(kg, iri, derive):
    graph = kg.map
    return derive.MetaAction(
        _name(graph, iri),
        tuple(_indexed(graph, iri, ISFR.parameter, ISFR.parameterIndex, ISFR.variable)),
        tuple(
            derive.parse_call(c)
            for c in _indexed(graph, iri, ISFR.step, ISFR.stepIndex, ISFR.call)
        ),
    )


def read_meta_actions(kg, derive) -> dict:
    """Each meta-action in ``kg`` as the MetaAction type of ``derive``.
    Raises derive.MetaActionError if a step is not in PDDL shape."""
    return {_name(kg.map, iri): _read_one(kg, iri, derive) for iri in _iris(kg.map)}


def parameter_classes(kg) -> dict[str, tuple[tuple[str, URIRef], ...]]:
    """For each meta-action, its parameters in order as (variable, class).
    A parameter with no isfr:parameterClass is left out."""
    graph, out = kg.map, {}
    for iri in _iris(graph):
        rows = []
        for node in graph.objects(iri, ISFR.parameter):
            cls = graph.value(node, ISFR.parameterClass)
            if cls is not None:
                rows.append(
                    (
                        int(graph.value(node, ISFR.parameterIndex)),
                        str(graph.value(node, ISFR.variable)),
                        cls,
                    )
                )
        out[_name(graph, iri)] = tuple((v, c) for _, v, c in sorted(rows))
    return out


def _unclassed(action, typed) -> str:
    missing = [p for p in action.parameters if p not in dict(typed)]
    if not missing:
        return ""
    return (
        f"{action.name}: parameter {missing[0]} has no isfr:parameterClass, "
        "which names the ontology class its values belong to, such as isfr:Place"
    )


class _WrongShape(TypeError):
    pass


def _derived(derive, action, registry, actions):
    result = derive.derive(action, registry, actions)
    if not isinstance(result, derive.Derived):
        raise _WrongShape(
            f"derive must return Derived, got {type(result).__name__} for {action.name}"
        )
    return result


def composites(
    kg, derive, registry, skip_rejected: bool = False
) -> tuple[Composite, ...]:
    """One Composite per meta-action, from your validate and derive.

    A meta-action that breaks a rule raises derive.MetaActionError, or is
    left out when ``skip_rejected`` is set.
    """
    actions = read_meta_actions(kg, derive)
    classes = parameter_classes(kg)
    out = []
    for name, action in actions.items():
        try:
            derive.validate(action, registry, actions)
            result = _derived(derive, action, registry, actions)
            if message := _unclassed(action, classes[name]):
                raise derive.MetaActionError(message)
        except derive.MetaActionError:
            if skip_rejected:
                continue
            raise
        typed = dict(classes[name])
        out.append(
            Composite(
                name,
                tuple((v, typed[v]) for v in action.parameters),
                tuple(result.preconditions),
                tuple(result.effects),
                tuple(str(c) for c in action.steps),
            )
        )
    return tuple(out)


def check_meta_actions(kg: KnowledgeGraph, directory: Path, report: Report) -> None:
    derive = _module(directory, "derive")
    registry = default_registry()
    classes = parameter_classes(kg)
    actions = {}
    for iri in _iris(kg.map):
        name = _name(kg.map, iri)
        try:
            actions[name] = _read_one(kg, iri, derive)
        except derive.MetaActionError as error:
            report.rejected[name] = f"{name}: {error}"
    for iri in _iris(kg.map):
        name = _name(kg.map, iri)
        if name not in actions:
            continue
        extra = sorted(
            {
                str(p).rpartition("#")[2]
                for p in kg.map.predicates(iri, None)
                if p not in STRUCTURE
            }
        )
        if extra:
            report.rejected[name] = (
                f"{name} declares {', '.join(extra)}. "
                "A meta-action states only its parameters and steps; "
                "its preconditions and effects are derived."
            )
            continue
        action = actions[name]
        if message := _unclassed(action, classes[name]):
            report.rejected[name] = message
            continue
        try:
            derive.validate(action, registry, actions)
            result = _derived(derive, action, registry, actions)
            derived = (
                [str(a) for a in result.preconditions],
                [str(a) for a in result.effects],
            )
        except derive.MetaActionError as error:
            report.rejected[name] = str(error)
            continue
        except NotImplementedError as error:
            report.derived[name] = f"not written yet: {error}"
            continue
        except _WrongShape as error:
            report.derived[name] = str(error)
            continue
        except Exception:  # noqa: BLE001 - student code may fail in any way
            report.derived[name] = traceback.format_exc(limit=-3)
            continue
        report.rejected[name] = None
        report.derived[name] = derived


def main(directory: Path = HERE) -> Report:
    report = Report()
    kg = load_graph(Path(directory) / "meta_actions.ttl")
    check_meta_actions(kg, Path(directory), report)
    return report


def show(report: Report) -> None:
    for name in sorted(set(report.derived) | set(report.rejected)):
        if report.rejected.get(name):
            print(f"{name}: rejected: {report.rejected[name]}")
            continue
        result = report.derived.get(name)
        if isinstance(result, tuple):
            print(
                f"{name}\n  preconditions: {' '.join(result[0])}"
                f"\n  effects: {' '.join(result[1])}"
            )
        else:
            print(f"{name}: {result}")


if __name__ == "__main__":
    show(main())
