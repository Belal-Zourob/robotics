"""Derive a meta-action's preconditions and effects from its steps.

check.py reads each meta-action from meta_actions.ttl into a MetaAction and
calls validate, then derive. In part 2, compare.py feeds the same output to
the planner. The types and parse_call are provided. Write validate and
derive.
"""

from __future__ import annotations

from dataclasses import dataclass

from isfr.skills.base import Atom
from isfr.skills.registry import Registry


class MetaActionError(ValueError):
    """A meta-action breaks a rule."""


class Inconsistent(MetaActionError):
    """A step needs an atom that an earlier step made untrue."""


@dataclass(frozen=True)
class Call:
    name: str
    args: tuple[str, ...]

    def __str__(self) -> str:
        return "(" + " ".join((self.name, *self.args)) + ")"


def parse_call(text: str) -> Call:
    inner = text.strip()
    if not (inner.startswith("(") and inner.endswith(")")):
        raise MetaActionError(
            f"call {text!r} is not in PDDL shape, such as '(grasp ?obj ?place)'"
        )
    words = inner[1:-1].split()
    if not words:
        raise MetaActionError(f"call {text!r} names nothing")
    return Call(words[0], tuple(words[1:]))


@dataclass(frozen=True)
class MetaAction:
    name: str
    parameters: tuple[str, ...]
    steps: tuple[Call, ...]


@dataclass(frozen=True)
class Derived:
    preconditions: tuple[Atom, ...]
    effects: tuple[Atom, ...]


def validate(
    action: MetaAction, registry: Registry, actions: dict[str, MetaAction]
) -> None:
    """Raise MetaActionError if ``action`` breaks a rule.

    Every variable a step uses is one of the action's parameters. Every step
    calls a registered skill or a meta-action in ``actions``, with as many
    arguments as it takes. Calls between meta-actions form no cycle.
    """
    available = {**actions, action.name: action}
    visited = set()

    def visit(current, chain):
        if current.name in chain:
            raise MetaActionError(
                "meta-action cycle: " + " -> ".join((*chain, current.name))
            )
        if current.name in visited:
            return
        if len(set(current.parameters)) != len(current.parameters):
            raise MetaActionError(f"{current.name}: duplicate parameters")
        for index, call in enumerate(current.steps):
            context = f"{current.name}, step {index} {call}"
            for arg in call.args:
                if arg.startswith("?") and arg not in current.parameters:
                    raise MetaActionError(f"{context}: undeclared variable {arg}")
            if call.name in available:
                callee = available[call.name]
                parameters = callee.parameters
            elif call.name in registry:
                callee = None
                parameters = registry.spec(call.name).parameters
            else:
                raise MetaActionError(f"{context}: unknown skill or meta-action")
            if len(call.args) != len(parameters):
                raise MetaActionError(
                    f"{context}: expected {len(parameters)} arguments, got {len(call.args)}"
                )
            if callee is not None:
                visit(callee, (*chain, current.name))
        visited.add(current.name)

    visit(action, ())


def derive(
    action: MetaAction, registry: Registry, actions: dict[str, MetaAction]
) -> Derived:
    """The preconditions and effects of ``action``, from its steps in order.

    A skill's preconditions and effects are in ``registry.spec(name)``, with
    variables named after its parameters: ``spec.parameters`` holds "obj"
    where its atoms hold "?obj". Raise Inconsistent when a step needs an
    atom that an earlier step made untrue.
    """
    validate(action, registry, actions)
    available = {**actions, action.name: action}
    required = {}
    effects = {}

    def bind(atom, binding):
        return Atom(
            atom.predicate, tuple(binding.get(a, a) for a in atom.args), atom.negated
        )

    def apply(current, binding, chain):
        # Expand before composing: two formal parameters may bind to one atom.
        for index, call in enumerate(current.steps):
            context = f"{chain}, step {index} {call}"
            args = tuple(binding.get(a, a) for a in call.args)
            if call.name in available:
                callee = available[call.name]
                apply(callee, dict(zip(callee.parameters, args)), context)
                continue
            spec = registry.spec(call.name)
            local = dict(zip(("?" + p for p in spec.parameters), args))
            for atom in (bind(a, local) for a in spec.preconditions):
                key = (atom.predicate, atom.args)
                known = effects.get(key, required.get(key))
                if known is not None and known.negated != atom.negated:
                    raise Inconsistent(
                        f"{context}: requires {atom}, but earlier steps require or establish {known}"
                    )
                if known is None:
                    required[key] = atom
            # PDDL/skill semantics: all deletes, then all adds, even with aliasing.
            bound_effects = [bind(a, local) for a in spec.effects]
            for atom in sorted(bound_effects, key=lambda a: not a.negated):
                effects[(atom.predicate, atom.args)] = atom

    apply(action, {p: p for p in action.parameters}, action.name)
    return Derived(
        tuple(sorted(required.values(), key=str)),
        tuple(sorted(effects.values(), key=str)),
    )
