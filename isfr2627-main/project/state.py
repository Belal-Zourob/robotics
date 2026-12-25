"""What the robot believes right now, as the facts the planner reads.

The graph holds what was seen: where drinks are and which edges are blocked.
This adds what the robot did: where it stands and what it holds. A fact that
follows from the graph is worked out when asked for and never stored twice.
"""

from __future__ import annotations

from rdflib import URIRef

from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.knowledge.topology import reachable
from isfr.planning.plans import Step
from isfr.skills.base import Atom
from isfr.skills.registry import SkillSpec
from project.knowledge import Order

# Worked out from the graph and the order in atoms(), so never stored.
DERIVED = {"reachable", "object-at", "person-at"}
# True only until something moves or fails.
POSITIONING = {"base-placed", "base-placed-for", "arm-placed", "gripper-at"}


def bind(atoms, spec: SkillSpec, step: Step) -> list[Atom]:
    """A skill's declared atoms with this step's arguments filled in."""
    names = {f"?{p}": str(a) for p, a in zip(spec.parameters, step.arguments)}
    return [
        Atom(a.predicate, tuple(names.get(x, x) for x in a.args), a.negated)
        for a in atoms
    ]


class State:
    def __init__(self, kg: KnowledgeGraph, order: Order) -> None:
        self.kg, self.order = kg, order
        self.done = {Atom("at", (str(order.start),)), Atom("gripper-empty")}
        # Drinks that are there, but that the robot failed to get too often.
        self.given_up: set[URIRef] = set()

    def atoms(self) -> set[Atom]:
        moved = {a.args[-1] for a in self.done if a.predicate in ("holding", "has")}
        return (
            self.done
            | {
                Atom("object-at", (str(thing), str(place)))
                for thing, place in self.kg.belief.subject_objects(ISFR.objectAt)
                if thing in self.order.drinks and str(thing) not in moved
            }
            | {Atom("reachable", (str(p), str(q))) for p, q in reachable(self.kg)}
            | {Atom("person-at", (self.order.person, str(self.order.place)))}
        )

    def missing(self, spec: SkillSpec, step: Step) -> list[Atom]:
        """The preconditions of `step` that do not hold now."""
        now = self.atoms()
        return [
            a
            for a in bind(spec.preconditions, spec, step)
            if (Atom(a.predicate, a.args) in now) == a.negated
        ]

    def apply(self, spec: SkillSpec, step: Step) -> None:
        """Store the effects of a step that succeeded: deletes, then adds."""
        effects = [
            a for a in bind(spec.effects, spec, step) if a.predicate not in DERIVED
        ]
        self.done -= {Atom(a.predicate, a.args) for a in effects if a.negated}
        self.done |= {a for a in effects if not a.negated}

    def forget_positioning(self) -> None:
        self.done = {a for a in self.done if a.predicate not in POSITIONING}

    def let_go(self, drink: URIRef) -> None:
        """The hand is empty and nobody knows where `drink` is."""
        self.done.discard(Atom("holding", (str(drink),)))
        self.done.add(Atom("gripper-empty"))
        self.kg.belief.remove((drink, ISFR.objectAt, None))

    def stand_at(self, place: URIRef | None) -> None:
        """The robot is at `place`, or lost when None."""
        self.done = {a for a in self.done if a.predicate != "at"}
        if place is not None:
            self.done.add(Atom("at", (str(place),)))

    @property
    def place(self) -> URIRef | None:
        return next((URIRef(a.args[0]) for a in self.done if a.predicate == "at"), None)

    @property
    def held(self) -> URIRef | None:
        return next(
            (URIRef(a.args[0]) for a in self.done if a.predicate == "holding"), None
        )

    @property
    def delivered(self) -> bool:
        return any(a.predicate == "has" for a in self.done)
