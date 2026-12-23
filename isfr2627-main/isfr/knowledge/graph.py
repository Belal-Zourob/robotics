"""The knowledge graph as three named graphs: what was written, seen and concluded.

The map graph holds the base ontology and the authored files and does not
change during a run. The belief graph holds grounded detections and blocked
edges. The inferred graph holds the OWL 2 RL closure of the other two, which
close() recomputes when the belief graph changes, never per control tick
(D3 spec, section 3.5).
"""

from __future__ import annotations

from pathlib import Path

from rdflib import Dataset, Graph, Literal, URIRef

from isfr.knowledge.ontology import ISFR, Closure, base_path, reason

GRAPHS = "https://isfr.tsiogkas.me/graph/"
MAP = URIRef(GRAPHS + "map")
BELIEF = URIRef(GRAPHS + "belief")
INFERRED = URIRef(GRAPHS + "inferred")


class KnowledgeGraph:
    def __init__(self) -> None:
        self.dataset = Dataset()
        self.dataset.bind("isfr", ISFR)
        self.map = self.dataset.graph(MAP)
        self.belief = self.dataset.graph(BELIEF)
        self.inferred = self.dataset.graph(INFERRED)

    @classmethod
    def load(cls, *paths: str | Path) -> KnowledgeGraph:
        """The base ontology plus each Turtle file given, in the map graph."""
        kg = cls()
        for path in (base_path(), *paths):
            kg.map.parse(path, format="turtle")
        return kg

    def asserted(self) -> Graph:
        return self._merge(self.map, self.belief)

    def union(self) -> Graph:
        return self._merge(self.map, self.belief, self.inferred)

    def close(self) -> Closure:
        closure = reason(self.asserted())
        self.inferred.remove((None, None, None))
        for triple in closure.inferred:
            self.inferred.add(triple)
        return closure

    def block(self, edge: URIRef) -> None:
        self.belief.add((edge, ISFR.blocked, Literal(True)))

    def is_blocked(self, edge: URIRef) -> bool:
        return (edge, ISFR.blocked, Literal(True)) in self.belief

    def _merge(self, *graphs: Graph) -> Graph:
        out = Graph()
        for prefix, namespace in self.dataset.namespaces():
            out.bind(prefix, namespace)
        for graph in graphs:
            for triple in graph:
                out.add(triple)
        return out
