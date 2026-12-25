"""`fetch` from exercise 07, as one large action the planner may choose.

The graph states only its parameters and its six steps. What it needs and what
it changes is derived from those steps by our own exercise 07 code, which is
loaded from there so that it exists once.
"""

from __future__ import annotations

import functools
import importlib.util
import sys
from pathlib import Path

import isfr
from isfr.knowledge.graph import KnowledgeGraph
from isfr.planning.plans import Composite
from isfr.skills.catalogue import default_registry

EXERCISE = (
    Path(isfr.__file__).resolve().parent.parent
    / "exercises"
    / "07-planning-with-meta-actions"
)


def _load(name: str):
    spec = importlib.util.spec_from_file_location(
        f"exercise07_{name}", EXERCISE / f"{name}.py"
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


@functools.cache
def meta_actions() -> tuple[Composite, ...]:
    kg = KnowledgeGraph.load(EXERCISE / "meta_actions.ttl")
    # The file also holds `grasp-twice`, which has to be rejected.
    found = _load("check").composites(
        kg, _load("derive"), default_registry(), skip_rejected=True
    )
    if [c.name for c in found] != ["fetch"]:
        raise ValueError(f"expected only fetch, got {[c.name for c in found]}")
    return found
