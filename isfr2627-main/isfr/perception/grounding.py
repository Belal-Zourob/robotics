"""Ground detections at a place as typed individuals in the belief graph.

A detection becomes an individual placed at the place by isfr:objectAt, with
a pose relative to that place's frame and never in a world frame (D3 spec,
section 5.3). Its class is the place's anchor class when the anchor explains
it, else the most general class carrying its COCO name (spec section 5.4). A
person detection is left ungrounded (D3 spec, section 5.4).
Data association is one rule: same class, same place, within RADIUS.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from rdflib import RDF, BNode, Literal, Namespace, URIRef

from isfr.knowledge.ontology import ISFR
from isfr.perception.coco import carrier, coco_of
from isfr.perception.detection import Detection

BELIEF_NS = Namespace("https://isfr.tsiogkas.me/belief#")
# Proposed with no noise model behind it: the stub has none, and YOLO's depth
# error is unmeasured (spec section 10).
RADIUS = 0.3


@dataclass(frozen=True)
class Grounding:
    individuals: tuple[URIRef, ...]
    ungrounded: tuple[Detection, ...]

    def __iter__(self):
        return iter((self.individuals, self.ungrounded))


def _local(iri: URIRef) -> str:
    text = str(iri)
    for separator in ("#", "/"):
        if separator in text:
            text = text.rsplit(separator, 1)[1]
    return text


def _anchor_class(graph, place: URIRef) -> URIRef | None:
    anchor = graph.value(place, ISFR.anchoredBy)
    return None if anchor is None else graph.value(anchor, ISFR.anchorClass)


def _existing(belief, place: URIRef) -> list[tuple[URIRef, URIRef, float, float]]:
    out = []
    for iri in sorted(belief.subjects(ISFR.objectAt, place)):
        pose = belief.value(iri, ISFR.pose)
        out.append(
            (
                iri,
                belief.value(iri, RDF.type),
                float(belief.value(pose, ISFR.x)),
                float(belief.value(pose, ISFR.y)),
            )
        )
    return out


def _mint(belief, place: URIRef, coco: str) -> URIRef:
    stem = f"{_local(place)}-{coco.replace(' ', '-')}-"
    taken = {str(s) for s in belief.subjects(ISFR.objectAt, place)}
    n = 1
    while str(BELIEF_NS[stem + str(n)]) in taken:
        n += 1
    return BELIEF_NS[stem + str(n)]


def ground(kg, place: URIRef, detections) -> Grounding:
    detections = list(detections)
    anchor = _anchor_class(kg.map, place)
    anchor_coco = coco_of(kg.map, anchor) if anchor is not None else None
    explained = min(
        (i for i, d in enumerate(detections) if d.coco == anchor_coco),
        key=lambda i: math.hypot(detections[i].x, detections[i].y),
        default=None,
    )
    before = _existing(kg.belief, place)
    used: set[URIRef] = set()
    individuals, ungrounded = [], []
    for i, det in enumerate(detections):
        cls = anchor if i == explained else carrier(kg.map, det.coco)
        # The person who asked is authored in the problem (D3 spec, section 5.4).
        if cls is None or cls == ISFR.Person:
            ungrounded.append(det)
            continue
        candidates = [
            (math.hypot(x - det.x, y - det.y), iri)
            for iri, kind, x, y in before
            if iri not in used
            and kind == cls
            and math.hypot(x - det.x, y - det.y) <= RADIUS
        ]
        if candidates:
            iri = min(candidates)[1]
        else:
            iri = _mint(kg.belief, place, det.coco)
            pose = BNode()
            kg.belief.add((iri, RDF.type, cls))
            kg.belief.add((iri, ISFR.objectAt, place))
            kg.belief.add((iri, ISFR.pose, pose))
            kg.belief.add((pose, ISFR.x, Literal(float(det.x))))
            kg.belief.add((pose, ISFR.y, Literal(float(det.y))))
        used.add(iri)
        individuals.append(iri)
    return Grounding(tuple(individuals), tuple(ungrounded))
