"""Run SPARQL over a graph and return rows a person can read."""

from __future__ import annotations

from rdflib import RDFS, BNode, Graph, Literal, URIRef


def name_of(graph: Graph, term) -> str:
    """An ``rdfs:label`` if the graph has one, else the IRI's local name."""
    if term is None:
        return ""
    if isinstance(term, Literal):
        return str(term)
    label = graph.value(term, RDFS.label)
    if label is not None:
        return str(label)
    if isinstance(term, URIRef):
        text = str(term)
        for separator in ("#", "/"):
            if separator in text:
                text = text.rsplit(separator, 1)[1]
        return text
    if isinstance(term, BNode):
        return "_:" + str(term)
    return str(term)


def select(graph: Graph, sparql: str) -> list[tuple[str, ...]]:
    """The rows of a SELECT query, sorted, each term given by ``name_of``.

    Prefixes bound in the graph are available to the query without a PREFIX
    line, since rdflib passes the graph's bindings as its initial namespaces.
    """
    rows = {tuple(name_of(graph, term) for term in row) for row in graph.query(sparql)}
    return sorted(rows)
