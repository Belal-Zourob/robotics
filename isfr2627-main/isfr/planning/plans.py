"""Plans and composites, shared by the tests, the example and the exercise
(P1.5, week 7 spec, section 5.2)."""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass

from rdflib import URIRef

from isfr.skills.base import Atom
from isfr.skills.registry import Registry


@dataclass(frozen=True)
class Step:
    skill: str
    arguments: tuple[URIRef | str, ...]

    def __str__(self) -> str:
        names = (str(a).rsplit("#", 1)[-1] for a in self.arguments)
        return f"({' '.join((self.skill, *names))})"


@dataclass(frozen=True)
class Call:
    name: str
    args: tuple[str, ...]

    def __str__(self) -> str:
        return "(" + " ".join((self.name, *self.args)) + ")"


# Duplicates isfr.knowledge.meta_actions.parse_call, which this package must
# not import: that module is gated to week 8 (spec R8).
def parse_call(text: str) -> Call:
    inner = text.strip()
    if not (inner.startswith("(") and inner.endswith(")")):
        raise ValueError(
            f"call {text!r} is not in PDDL shape, such as '(grasp ?obj ?place)'"
        )
    words = inner[1:-1].split()
    if not words:
        raise ValueError(f"call {text!r} names nothing")
    return Call(words[0], tuple(words[1:]))


@dataclass(frozen=True)
class Composite:
    name: str
    parameters: tuple[tuple[str, URIRef], ...]
    preconditions: tuple[Atom, ...]
    effects: tuple[Atom, ...]
    steps: tuple[str, ...] = ()


def _check_acyclic(composites: Iterable[Composite]) -> None:
    by_name = {c.name: c for c in composites}
    done: set[str] = set()

    def visit(name: str, chain: tuple[str, ...]) -> None:
        if name in chain:
            cycle = " -> ".join((*chain[chain.index(name) :], name))
            raise ValueError(f"meta-actions call each other in a cycle: {cycle}")
        if name in done:
            return
        for step in by_name[name].steps:
            callee = parse_call(step).name
            if callee in by_name:
                visit(callee, (*chain, name))
        done.add(name)

    for name in by_name:
        visit(name, ())


def cost(composite: Composite, composites: tuple[Composite, ...] = ()) -> int:
    """The primitive steps of a composite's full expansion. A step naming a
    composite in `composites` counts as that composite's cost. An empty
    composite has no cost and raises ValueError, since a zero-cost action
    would be free to an optimal planner."""
    by_name = {c.name: c for c in composites}
    by_name[composite.name] = composite
    _check_acyclic(by_name.values())

    def count(c: Composite) -> int:
        if not c.steps:
            raise ValueError(f"meta-action {c.name} has no steps, so no cost")
        return sum(
            count(by_name[call.name]) if call.name in by_name else 1
            for call in map(parse_call, c.steps)
        )

    return count(composite)


def expand(
    plan: Sequence[Step], composites: Sequence[Composite], registry: Registry
) -> list[Step]:
    """The plan with every meta-action replaced by its steps, recursively."""
    by_name = {c.name: c for c in composites}
    _check_acyclic(by_name.values())

    def run(step: Step) -> list[Step]:
        composite = by_name.get(step.skill)
        if composite is None:
            return [step]
        if len(step.arguments) != len(composite.parameters):
            raise ValueError(
                f"meta-action {composite.name} takes {len(composite.parameters)} "
                f"arguments, got {len(step.arguments)}"
            )
        binding = {
            variable: argument
            for (variable, _), argument in zip(composite.parameters, step.arguments)
        }
        out = []
        for index, text in enumerate(composite.steps):
            call = parse_call(text)
            if call.name not in by_name and call.name not in registry:
                raise ValueError(
                    f"meta-action {composite.name}, step {index}: {text} calls "
                    f"{call.name}, which is neither a meta-action nor a skill"
                )
            out += run(Step(call.name, tuple(binding.get(a, a) for a in call.args)))
        return out

    return [s for step in plan for s in run(step)]


@dataclass(frozen=True)
class Replay:
    state: frozenset[tuple[str, tuple[str, ...]]]
    failed: tuple[int, Atom] | None


def _bind(atom: Atom, binding: dict[str, str]) -> Atom:
    args = tuple(binding.get(a, a) for a in atom.args)
    return Atom(atom.predicate, args, atom.negated)


def replay(atoms: Iterable[Atom], plan: Sequence[Step], registry: Registry) -> Replay:
    """Run the plan against the skills' own preconditions and effects, from the
    positive atoms of `atoms`. A meta-action whose derived annotations are too
    weak plans well and fails here."""
    state = {(a.predicate, a.args) for a in atoms if not a.negated}
    for index, step in enumerate(plan):
        spec = registry.spec(step.skill)
        if len(step.arguments) != len(spec.parameters):
            raise ValueError(
                f"step {index} {step}: {spec.name} takes {len(spec.parameters)} "
                f"arguments, got {len(step.arguments)}"
            )
        binding = {f"?{p}": str(a) for p, a in zip(spec.parameters, step.arguments)}

        for precondition in (_bind(a, binding) for a in spec.preconditions):
            holds = (precondition.predicate, precondition.args) in state
            if holds == precondition.negated:
                return Replay(frozenset(state), (index, precondition))
        effects = [_bind(e, binding) for e in spec.effects]
        for e in effects:
            if e.negated:
                state.discard((e.predicate, e.args))
        for e in effects:
            if not e.negated:
                state.add((e.predicate, e.args))
    return Replay(frozenset(state), None)
