"""Translate the skill catalogue and grounded map into typed STRIPS PDDL."""

from __future__ import annotations

import re

from rdflib import RDF, RDFS, URIRef
from unified_planning.engines import PlanGenerationResultStatus
from unified_planning.io import PDDLReader
from unified_planning.shortcuts import OneshotPlanner, get_environment

from isfr.knowledge.ontology import ISFR
from isfr.knowledge.topology import reachable

PARAMETER_TYPES = {
    "from": "place",
    "to": "place",
    "place": "place",
    "obj": "drink",
    "person": "person",
}


def domain(registry) -> str:
    """Copy every plannable skill's complete symbolic contract."""
    skills = [spec for spec in registry if spec.plannable]
    predicates = {}
    for spec in skills:
        for atom in (*spec.preconditions, *spec.effects):
            types = tuple(PARAMETER_TYPES[arg.removeprefix("?")] for arg in atom.args)
            if atom.predicate in predicates and predicates[atom.predicate] != types:
                raise ValueError(f"Inconsistent signature: {atom.predicate}")
            predicates[atom.predicate] = types
    declarations = []
    for name, types in sorted(predicates.items()):
        args = " ".join(f"?p{i} - {kind}" for i, kind in enumerate(types))
        declarations.append(f"({name} {args})")
    actions = []
    for spec in skills:
        params = " ".join(f"?{p} - {PARAMETER_TYPES[p]}" for p in spec.parameters)
        pre = " ".join(map(str, spec.preconditions))
        effects = " ".join(map(str, spec.effects))
        actions.append(
            f"(:action {spec.name} :parameters ({params}) "
            f":precondition (and {pre}) :effect (and {effects}))"
        )
    requirements = ":strips :typing"
    if any(a.negated for s in skills for a in s.preconditions):
        requirements += " :negative-preconditions"
    return (
        f"(define (domain fetch) (:requirements {requirements}) "
        "(:types place drink person) "
        f"(:predicates {' '.join(declarations)}) " + "\n".join(actions) + ")\n"
    )


def _objects(kg, task):
    """Stable, reversible names; reject collisions rather than mixing objects."""
    places = set(kg.map.subjects(RDF.type, ISFR.Place))
    drinks = set()
    schema = kg.asserted()
    for obj, kind in kg.belief.subject_objects(RDF.type):
        if ISFR.Container in set(schema.transitive_objects(kind, RDFS.subClassOf)):
            drinks.add(obj)
    people = {d["person"] for d in task["deliveries"]}
    symbols, reverse, kinds = {}, {}, {}
    for kind, objects in (("place", places), ("drink", drinks), ("person", people)):
        for obj in sorted(objects, key=str):
            local = str(obj).rsplit("#", 1)[-1].rsplit("/", 1)[-1]
            name = kind + "-" + re.sub(r"[^a-z0-9-]", "-", local.lower())
            if name in reverse or obj in symbols:
                raise ValueError(f"Ambiguous planning object: {obj}")
            symbols[obj], reverse[name], kinds[name] = name, obj, kind
    return symbols, reverse, kinds


def problem(kg, task: dict, registry) -> str:
    """Only known facts enter the initial state; absent facts are false."""
    symbols, _, kinds = _objects(kg, task)
    for edge in task.get("blocked", []):
        iri = URIRef(edge)
        if (iri, RDF.type, ISFR.Edge) not in kg.map:
            raise ValueError(f"Unknown blocked edge: {edge}")
        kg.block(iri)
    facts = {f"(at {symbols[URIRef(task['start'])]})", "(gripper-empty)"}
    for source, target in reachable(kg):
        facts.add(f"(reachable {symbols[source]} {symbols[target]})")
    for obj, place in kg.belief.subject_objects(ISFR.objectAt):
        if obj in symbols and kinds[symbols[obj]] == "drink":
            facts.add(f"(object-at {symbols[obj]} {symbols[place]})")
    goals = set()
    for delivery in task["deliveries"]:
        person = symbols[delivery["person"]]
        place = symbols[URIRef(delivery["person_place"])]
        drink = symbols[URIRef(delivery["drink"])]
        facts.add(f"(person-at {person} {place})")
        goals.add(f"(has {person} {drink})")
    objects = " ".join(f"{name} - {kind}" for name, kind in sorted(kinds.items()))
    return (
        "(define (problem delivery) (:domain fetch) "
        f"(:objects {objects}) (:init {' '.join(sorted(facts))}) "
        f"(:goal (and {' '.join(sorted(goals))})))\n"
    )


def solve(domain: str, problem: str, planner: str):
    """Return action/object pairs; only a proven impossibility yields None."""
    get_environment().credits_stream = None
    parsed = PDDLReader().parse_problem_string(domain, problem)
    with OneshotPlanner(name=planner) as engine:
        result = engine.solve(parsed)
    if result.plan is not None:
        return [
            (step.action.name, tuple(p.object().name for p in step.actual_parameters))
            for step in result.plan.actions
        ]
    if result.status == PlanGenerationResultStatus.UNSOLVABLE_PROVEN:
        return None
    raise RuntimeError(f"Planner did not establish a result: {result.status.name}")


def steps(plan, kg, task: dict) -> list:
    """Recover exact IRIs for places/drinks and original names for people."""
    _, reverse, _ = _objects(kg, task)
    return [(name, tuple(reverse[arg] for arg in args)) for name, args in plan]
