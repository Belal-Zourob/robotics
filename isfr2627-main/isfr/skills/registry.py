"""Resolution of skills by name, for the planner and the knowledge graph.

A `SkillSpec` is pure data: a skill's name, parameters, preconditions,
effects, and the learned/provided split. It carries `implementation` as a
lazy `"module:attr"` string so preconditions and effects are readable from
the registry without importing the skill's module or constructing a robot —
and so `import isfr.skills` stays free of torch once the learned skills
arrive. `Registry.load` does the import, only when called.
"""

from __future__ import annotations

import dataclasses
import importlib

from isfr.skills.base import Atom, Skill


@dataclasses.dataclass(frozen=True)
class SkillSpec:
    name: str
    parameters: tuple[str, ...] = ()
    preconditions: tuple[Atom, ...] = ()
    effects: tuple[Atom, ...] = ()
    learned: bool = False
    implementation: str | None = None
    summary: str = ""
    plannable: bool = True


class Registry:
    def __init__(self) -> None:
        self._specs: dict[str, SkillSpec] = {}

    def register(self, spec: SkillSpec) -> None:
        if spec.name in self._specs:
            raise ValueError(f"skill {spec.name!r} is already registered")
        self._specs[spec.name] = spec

    def spec(self, name: str) -> SkillSpec:
        try:
            return self._specs[name]
        except KeyError:
            raise KeyError(f"no skill {name!r}; known: {sorted(self._specs)}") from None

    def names(self) -> list[str]:
        return list(self._specs)

    def __contains__(self, name: object) -> bool:
        return name in self._specs

    def __iter__(self):
        return iter(self._specs.values())

    def __len__(self) -> int:
        return len(self._specs)

    def load(self, name: str) -> type[Skill]:
        """Import and return the skill class for `name`.

        Raises `KeyError` if `name` is not registered, `NotImplementedError`
        if the spec has no implementation yet (a learned skill before P1.3,
        `detect` before P1.7), `ValueError` if `implementation` is not a
        `"module:attr"` string, and `TypeError` if `attr` does not resolve
        to a `Skill` subclass — names ultimately come from the knowledge
        graph, a trust boundary, so a bad one should read as itself rather
        than an incidental `AttributeError` or a wrong type returned
        unchecked."""
        spec = self.spec(name)
        if spec.implementation is None:
            raise NotImplementedError(f"skill {name!r} has no implementation yet")
        module_name, sep, attr = spec.implementation.partition(":")
        if not sep or not attr:
            raise ValueError(
                f"skill {name!r} has a malformed implementation string "
                f"{spec.implementation!r}; expected 'module:attr'"
            )
        module = importlib.import_module(module_name)
        cls = getattr(module, attr, None)
        if not (isinstance(cls, type) and issubclass(cls, Skill)):
            raise TypeError(
                f"skill {name!r}'s implementation {spec.implementation!r} is "
                f"not a Skill subclass"
            )
        return cls
