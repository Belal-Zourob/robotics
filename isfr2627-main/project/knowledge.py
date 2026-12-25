"""What the robot knows at the start: the map, its beliefs and the order.

The map and the beliefs come from data/apartment. The beliefs are the course's
stand-in detections; the camera replaces them later.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from rdflib import RDF, URIRef

import isfr
from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.perception.grounding import BELIEF_NS

APARTMENT = "https://isfr.tsiogkas.me/apartment#"
DATA = Path(isfr.__file__).resolve().parent.parent / "data" / "apartment"


@dataclass(frozen=True)
class Order:
    """`drinks` is in order of preference: the first one that works is fetched."""

    start: URIRef
    drinks: tuple[URIRef, ...]
    person: str
    place: URIRef


def load_knowledge() -> KnowledgeGraph:
    kg = KnowledgeGraph.load(DATA / "map.ttl")
    kg.belief.parse(DATA / "beliefs.ttl", format="turtle")
    return kg


def load_order(path: Path, kg: KnowledgeGraph) -> Order:
    """Read the settings file and mark its blocked edges in the beliefs.

    Every name is checked here, so a typo is an error at the start instead of
    a robot that quietly does something else.
    """
    data = json.loads(Path(path).read_text())

    def place(field: str) -> URIRef:
        iri = URIRef(APARTMENT + data[field])
        if (iri, RDF.type, ISFR.Place) not in kg.map:
            raise ValueError(f"'{field}': {data[field]} is not a place in the map")
        return iri

    order = Order(
        place("start"),
        tuple(BELIEF_NS[name] for name in data["drinks"]),
        data["person"],
        place("place"),
    )
    if not order.drinks:
        raise ValueError("'drinks' is empty")
    for drink in order.drinks:
        if kg.belief.value(drink, ISFR.objectAt) is None:
            raise ValueError(f"'drinks': the robot has never seen {drink}")
    for name in data.get("blocked", []):
        edge = URIRef(APARTMENT + name)
        if (edge, RDF.type, ISFR.Edge) not in kg.map:
            raise ValueError(f"'blocked': {name} is not an edge in the map")
        kg.block(edge)
    return order
