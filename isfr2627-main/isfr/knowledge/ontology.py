"""Load the base ontology and run OWL 2 RL reasoning over it.

The closure goes into a separate inferred graph (D3 spec, section 3.5), so a
student can see what was written apart from what was concluded.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path

import owlrl
from rdflib import Graph, Namespace

import isfr

ISFR = Namespace("https://isfr.tsiogkas.me/ontology/isfr#")


def base_path() -> Path:
    return (
        Path(isfr.__file__).resolve().parent.parent
        / "data"
        / "ontology"
        / "isfr-base.ttl"
    )


def load(*paths: str | Path) -> Graph:
    """The base ontology plus each Turtle file given, in one graph."""
    graph = Graph()
    graph.bind("isfr", ISFR)
    for path in (base_path(), *paths):
        graph.parse(path, format="turtle")
    return graph


@dataclass(frozen=True)
class Closure:
    graph: Graph
    inferred: Graph
    seconds: float


def reason(graph: Graph) -> Closure:
    """The OWL 2 RL closure of ``graph``, which is left unchanged."""
    closed = Graph()
    for prefix, namespace in graph.namespaces():
        closed.bind(prefix, namespace)
    for triple in graph:
        closed.add(triple)
    start = time.perf_counter()
    owlrl.DeductiveClosure(owlrl.OWLRL_Semantics).expand(closed)
    seconds = time.perf_counter() - start
    inferred = Graph()
    for prefix, namespace in graph.namespaces():
        inferred.bind(prefix, namespace)
    for triple in closed:
        if triple not in graph:
            inferred.add(triple)
    return Closure(graph=closed, inferred=inferred, seconds=seconds)
