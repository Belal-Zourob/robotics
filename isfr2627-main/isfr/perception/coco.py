"""From ontology classes to COCO names and back, through isfr:cocoClass."""

from __future__ import annotations

from rdflib import OWL, RDF, RDFS, Graph, Literal, URIRef

from isfr.knowledge.ontology import ISFR, load


def coco_of(graph: Graph, cls: URIRef) -> str | None:
    """The COCO name of ``cls``, or of its nearest superclass that has one."""
    frontier, seen = [cls], set()
    while frontier:
        current = frontier.pop(0)
        if current in seen:
            continue
        seen.add(current)
        name = graph.value(current, ISFR.cocoClass)
        if name is not None:
            return str(name)
        frontier.extend(graph.objects(current, RDFS.subClassOf))
    return None


def carrier(graph: Graph, coco: str) -> URIRef | None:
    """The most general class that carries ``coco`` itself."""
    classes = set(graph.subjects(ISFR.cocoClass, Literal(coco)))
    for cls in sorted(classes):
        parents = set(graph.transitive_objects(cls, RDFS.subClassOf)) - {cls}
        if not parents & classes:
            return cls
    return None


def coco_names(graph: Graph | None = None) -> dict[str, str]:
    """Every isfr: class with a COCO name, keyed by its local name."""
    graph = graph if graph is not None else load()
    out = {}
    for cls in graph.subjects(RDF.type, OWL.Class):
        if isinstance(cls, URIRef) and str(cls).startswith(str(ISFR)):
            name = coco_of(graph, cls)
            if name is not None:
                out[str(cls)[len(str(ISFR)) :]] = name
    return out
