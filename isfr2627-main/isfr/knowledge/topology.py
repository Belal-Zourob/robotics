"""The topological map: places joined by edges with relative-pose hints.

An edge's hint is the approximate pose of its target place's frame in its
source place's frame (D3 spec, section 2.4). One direction is authored, and
the reverse is derived by inverting the hint, so the two cannot disagree.
Routes are found by uniform-cost search: the graph holds no global
coordinates, so there is no admissible heuristic for A* (section 3.2).
"""

from __future__ import annotations

import heapq
import itertools
import math
from dataclasses import dataclass

from rdflib import RDF, URIRef

from isfr.knowledge.ontology import ISFR


@dataclass(frozen=True)
class Hint:
    x: float
    y: float
    yaw: float


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a: Hint, b: Hint) -> Hint:
    """``b``, given in ``a``'s frame, expressed in the frame ``a`` is given in."""
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return Hint(a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrap(a.yaw + b.yaw))


def invert(h: Hint) -> Hint:
    """The source's frame in the target's frame: the hint of the reverse edge."""
    c, s = math.cos(h.yaw), math.sin(h.yaw)
    return Hint(-c * h.x - s * h.y, s * h.x - c * h.y, wrap(-h.yaw))


@dataclass(frozen=True)
class Edge:
    iri: URIRef
    source: URIRef
    target: URIRef
    hint: Hint
    authored: bool

    @property
    def cost(self) -> float:
        return math.hypot(self.hint.x, self.hint.y)


class MapError(ValueError):
    """The authored map breaks a rule the route search depends on."""


def _hint(graph, edge) -> Hint:
    node = graph.value(edge, ISFR.hint)
    if node is None:
        raise MapError(f"edge {edge} has no isfr:hint")
    values = []
    for key in ("x", "y", "yaw"):
        value = graph.value(node, ISFR[key])
        if value is None:
            raise MapError(f"edge {edge} has a hint without isfr:{key}")
        values.append(float(value))
    return Hint(*values)


def edges(kg) -> list[Edge]:
    """Every authored edge and its derived reverse, which shares its IRI.

    Sharing the IRI means blocking an edge closes it in both directions.
    """
    graph = kg.map
    out: list[Edge] = []
    seen: dict[frozenset, URIRef] = {}
    for edge in sorted(graph.subjects(RDF.type, ISFR.Edge)):
        source, target = graph.value(edge, ISFR["from"]), graph.value(edge, ISFR.to)
        for end in (source, target):
            if end is None or (end, RDF.type, ISFR.Place) not in graph:
                raise MapError(
                    f"edge {edge} must join two individuals declared isfr:Place; found {end}"
                )
        if source == target:
            raise MapError(f"edge {edge} joins {source} to itself")
        pair = frozenset((source, target))
        if pair in seen:
            raise MapError(
                f"edges {seen[pair]} and {edge} join the same two places; "
                "author one direction only, since the reverse is derived"
            )
        seen[pair] = edge
        hint = _hint(graph, edge)
        out.append(Edge(edge, source, target, hint, True))
        out.append(Edge(edge, target, source, invert(hint), False))
    return out


def _open(kg) -> dict[URIRef, list[Edge]]:
    out: dict[URIRef, list[Edge]] = {}
    for edge in edges(kg):
        if not kg.is_blocked(edge.iri):
            out.setdefault(edge.source, []).append(edge)
    return out


def neighbours(kg, place: URIRef) -> list[URIRef]:
    return sorted({e.target for e in _open(kg).get(place, [])})


def route(kg, start: URIRef, goal: URIRef) -> list[Edge] | None:
    """The cheapest unblocked route from ``start`` to ``goal``, or None."""
    leaving = _open(kg)
    tie = itertools.count()
    frontier: list = [(0.0, next(tie), start, [])]
    done: set[URIRef] = set()
    while frontier:
        cost, _, place, path = heapq.heappop(frontier)
        if place == goal:
            return path
        if place in done:
            continue
        done.add(place)
        for edge in leaving.get(place, []):
            if edge.target not in done:
                heapq.heappush(
                    frontier, (cost + edge.cost, next(tie), edge.target, [*path, edge])
                )
    return None


def reachable(kg) -> set[tuple[URIRef, URIRef]]:
    """Ordered pairs of places joined by an unblocked route, each place with itself.

    A place is reachable from itself, so that a meta-action binding two
    route ends to one place applies when the robot already stands there
    (week 6 spec, section 5.3). One search per place, over edges read once.
    """
    leaving = _open(kg)
    out: set[tuple[URIRef, URIRef]] = set()
    for start in kg.map.subjects(RDF.type, ISFR.Place):
        seen, frontier = {start}, [start]
        while frontier:
            for edge in leaving.get(frontier.pop(), []):
                if edge.target not in seen:
                    seen.add(edge.target)
                    frontier.append(edge.target)
        out.update((start, place) for place in seen)
    return out
