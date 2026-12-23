"""A PDDL domain from the skill registry and a problem from the graph (P1.5).

Each plannable skill becomes an action with its own parameters,
preconditions and effects (week 6 spec, section 5.2). The initial state is
closed-world: every ground atom the graph and the task do not make true is
false, while the OWL graph behind it is open-world (section 5.4).
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from rdflib import RDF, RDFS, URIRef
from unified_planning.io import PDDLWriter
from unified_planning.model.metrics import MinimizeActionCosts
from unified_planning.shortcuts import (
    And,
    BoolType,
    Exists,
    Fluent,
    InstantaneousAction,
    Not,
    Object,
    Problem,
    UserType,
    Variable,
)

from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.knowledge.topology import reachable
from isfr.planning.plans import Composite, cost, parse_call

TYPES = ("place", "drink", "person")
# A skill parameter's PDDL type, by its name in the catalogue.
PARAMETER_TYPES = {
    "from": "place",
    "to": "place",
    "place": "place",
    "obj": "drink",
    "person": "person",
}
# A meta-action parameter's PDDL type, by its isfr:parameterClass.
COMPOSITE_TYPES = {
    ISFR.Place: "place",
    ISFR.Drink: "drink",
    ISFR.Container: "drink",
    ISFR.Person: "person",
}
# A drink is any grounded container: the belief graph types a detection by
# what holds the drink, and its content is authored knowledge.
CONTAINERS = """
SELECT DISTINCT ?drink ?place WHERE {
    ?drink isfr:objectAt ?place ; a ?class .
    ?class rdfs:subClassOf* isfr:Container .
}
"""
OF_CLASS = """
SELECT DISTINCT ?drink WHERE {
    ?drink isfr:objectAt ?place ; a ?class .
    ?class rdfs:subClassOf* ?wanted .
}
"""


@dataclass(frozen=True)
class Domain:
    types: dict[str, UserType]
    fluents: dict[str, Fluent]
    actions: tuple[InstantaneousAction, ...]


def _action(name, kinds, preconditions, effects, types, fluents):
    action = InstantaneousAction(name, **{p: types[k] for p, k in kinds.items()})

    def expression(atom):
        names = [a.removeprefix("?") for a in atom.args]
        for n in names:
            if n not in kinds:
                raise ValueError(f"{name}: {atom} uses ?{n}, not a parameter")
        signature = tuple(kinds[n] for n in names)
        fluent = fluents.get(atom.predicate)
        if fluent is None:
            fluent = Fluent(
                atom.predicate,
                BoolType(),
                **{f"a{i}": types[k] for i, k in enumerate(signature)},
            )
            fluents[atom.predicate] = fluent
        elif tuple(p.type.name for p in fluent.signature) != signature:
            raise ValueError(f"predicate {atom.predicate} is used with two signatures")
        return fluent(*(action.parameter(n) for n in names))

    for atom in preconditions:
        e = expression(atom)
        action.add_precondition(Not(e) if atom.negated else e)
    for atom in effects:
        action.add_effect(expression(atom), not atom.negated)
    return action


def _unused(c: Composite) -> list[str]:
    used = {a for atom in (*c.preconditions, *c.effects) for a in atom.args}
    used |= {a for step in c.steps for a in parse_call(step).args}
    return [v for v, _ in c.parameters if v not in used]


def domain(registry, composites: tuple[Composite, ...] = ()) -> Domain:
    types = {name: UserType(name) for name in TYPES}
    fluents: dict[str, Fluent] = {}
    actions = []
    for spec in registry:
        if not spec.plannable:
            continue
        kinds = {}
        for parameter in spec.parameters:
            if parameter not in PARAMETER_TYPES:
                raise ValueError(f"skill {spec.name}: ?{parameter} has no PDDL type")
            kinds[parameter] = PARAMETER_TYPES[parameter]
        actions.append(
            _action(spec.name, kinds, spec.preconditions, spec.effects, types, fluents)
        )
    for c in composites:
        if c.name in registry:
            raise ValueError(f"meta-action {c.name} has the name of a skill")
        kinds = {}
        for variable, iri in c.parameters:
            if iri is None:
                raise ValueError(f"meta-action {c.name}: {variable} has no PDDL type")
            if iri not in COMPOSITE_TYPES:
                raise ValueError(
                    f"meta-action {c.name}: {variable} has class {iri}, "
                    "which has no PDDL type"
                )
            kinds[variable.removeprefix("?")] = COMPOSITE_TYPES[iri]
        unused = _unused(c)
        if unused:
            raise ValueError(
                f"meta-action {c.name}: {', '.join(unused)} appears in no step, "
                "precondition or effect"
            )
        actions.append(
            _action(c.name, kinds, c.preconditions, c.effects, types, fluents)
        )
    return Domain(types, fluents, tuple(actions))


@dataclass(frozen=True)
class Delivery:
    person: str
    place: URIRef
    drink: URIRef | None = None
    drink_class: URIRef | None = None


def _delivery(d: dict) -> Delivery:
    if ("drink" in d) == ("drink_class" in d):
        raise ValueError("a delivery names exactly one of 'drink' and 'drink_class'")
    return Delivery(
        d["person"],
        URIRef(d["person_place"]),
        URIRef(d["drink"]) if "drink" in d else None,
        URIRef(d["drink_class"]) if "drink_class" in d else None,
    )


@dataclass(frozen=True)
class Task:
    start: URIRef
    deliveries: tuple[Delivery, ...]
    blocked: tuple[URIRef, ...] = ()

    @classmethod
    def load(cls, path) -> Task:
        data = json.loads(Path(path).read_text())
        return cls(
            URIRef(data["start"]),
            tuple(_delivery(d) for d in data["deliveries"]),
            tuple(URIRef(e) for e in data.get("blocked", ())),
        )


@dataclass(frozen=True)
class Encoded:
    problem: Problem
    objects: dict[str, URIRef | str]


def _local(iri: URIRef) -> str:
    return str(iri).rsplit("#", 1)[-1].rsplit("/", 1)[-1]


def _require(field: str, iri: URIRef, known, what: str) -> None:
    if iri not in known:
        raise ValueError(f"task field '{field}': {iri} is not {what}")


def _with_blocked(kg: KnowledgeGraph, blocked) -> KnowledgeGraph:
    out = KnowledgeGraph()
    for triple in kg.map:
        out.map.add(triple)
    for triple in kg.belief:
        out.belief.add(triple)
    for edge in blocked:
        _require(
            "blocked",
            edge,
            set(kg.map.subjects(RDF.type, ISFR.Edge)),
            "an edge in the map",
        )
        out.block(edge)
    return out


def problem(
    kg: KnowledgeGraph,
    task: Task,
    registry,
    composites: tuple[Composite, ...] = (),
    state=None,
) -> Encoded:
    """The fetch problem for `task`. With `state`, a `State` from
    isfr.execution, the initial state is the state's atoms, `reachable`
    included, instead of the task's start and the graph's facts. With composites, a
    cost metric makes every skill cost 1 and a composite its expanded steps;
    without, every action costs 1 already and pyperplan can still read the files."""
    kg = _with_blocked(kg, task.blocked)
    d = domain(registry, composites)
    f = d.fluents
    places = sorted(kg.map.subjects(RDF.type, ISFR.Place))
    rows = kg.asserted().query(CONTAINERS, initNs={"isfr": ISFR, "rdfs": RDFS})
    drinks = {URIRef(r.drink): URIRef(r.place) for r in rows}
    _require("start", task.start, places, "a place in the map")
    wanted: dict[str, list[URIRef]] = {}
    for delivery in task.deliveries:
        _require("person_place", delivery.place, places, "a place in the map")
        if delivery.drink is not None:
            _require(
                "drink", delivery.drink, drinks, "a grounded drink in the belief graph"
            )
            continue
        if delivery.person in wanted:
            raise ValueError(
                f"task field 'drink_class': {delivery.person} has two deliveries "
                "by class; give one by drink"
            )
        rows = kg.asserted().query(
            OF_CLASS,
            initNs={"isfr": ISFR, "rdfs": RDFS},
            initBindings={"wanted": delivery.drink_class},
        )
        members = sorted(URIRef(r.drink) for r in rows if URIRef(r.drink) in drinks)
        if not members:
            raise ValueError(
                f"task field 'drink_class': no grounded drink is a {delivery.drink_class}"
            )
        wanted[delivery.person] = members

    out = Problem("fetch")
    for fluent in f.values():
        out.add_fluent(fluent, default_initial_value=False)
    if wanted:
        f = {
            **f,
            "wanted": Fluent(
                "wanted", BoolType(), a0=d.types["person"], a1=d.types["drink"]
            ),
        }
        out.add_fluent(f["wanted"], default_initial_value=False)
    for action in d.actions:
        out.add_action(action)
    if composites:
        costs = {c.name: cost(c, composites) for c in composites}
        out.add_quality_metric(
            MinimizeActionCosts({a: costs.get(a.name, 1) for a in d.actions})
        )
    objects: dict[URIRef | str, Object] = {}
    for key, name, kind in (
        *((p, _local(p), "place") for p in places),
        *((x, _local(x), "drink") for x in sorted(drinks)),
        *((h, h, "person") for h in sorted({x.person for x in task.deliveries})),
    ):
        objects[key] = Object(name, d.types[kind])
        out.add_object(objects[key])

    if state is None:
        out.set_initial_value(f["at"](objects[task.start]), True)
        for p, q in sorted(reachable(kg)):
            out.set_initial_value(f["reachable"](objects[p], objects[q]), True)
        for drink, place in drinks.items():
            out.set_initial_value(f["object-at"](objects[drink], objects[place]), True)
        for x in task.deliveries:
            out.set_initial_value(
                f["person-at"](objects[x.person], objects[x.place]), True
            )
        for person, members in wanted.items():
            for drink in members:
                out.set_initial_value(
                    f["wanted"](objects[person], objects[drink]), True
                )
        out.set_initial_value(f["gripper-empty"](), True)
    else:
        by_name = {str(key): obj for key, obj in objects.items()}
        for atom in sorted(state.atoms(), key=str):
            args = (by_name[a] for a in atom.args)
            out.set_initial_value(f[atom.predicate](*args), True)
    for x in task.deliveries:
        person = objects[x.person]
        if x.drink is not None:
            out.add_goal(f["has"](person, objects[x.drink]))
        else:
            v = Variable(f"drink_{x.person}", d.types["drink"])
            out.add_goal(Exists(And(f["has"](person, v), f["wanted"](person, v)), v))
    return Encoded(out, {o.name: key for key, o in objects.items()})


def write(encoded: Encoded, directory) -> tuple[Path, Path]:
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    domain_path, problem_path = directory / "domain.pddl", directory / "problem.pddl"
    writer = PDDLWriter(encoded.problem)
    writer.write_domain(str(domain_path))
    writer.write_problem(str(problem_path))
    return domain_path, problem_path
