"""Verify the exercise targets and the consistency of the authored frames."""

import csv
import math

from check import APARTMENT, DRINKS, HERE, REQUIRED, main, show
from rdflib import RDF, URIRef

from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.knowledge.topology import edges


def verify():
    report = main()
    show(report)
    assert not report.errors, report.errors
    assert not report.stray_predicates, report.stray_predicates
    assert len(report.routes) == len(REQUIRED)
    assert all(path for path in report.routes.values())
    assert report.rooms == [("kitchen", "Kitchen")], report.rooms
    for drink in DRINKS:
        expected_room = (
            "kitchen" if drink in ("water bottle", "beer bottle(3)")
            else "living_room_2" if drink == "beer bottle(4)"
            else "living_room_1"
        )
        sightings = report.grounded.get(drink, [])
        assert sightings and all(room == expected_room for _, room in sightings)
    assert len(report.drinks) == 6, report.drinks
    assert all(row[1] == "Bottle" for row in report.drinks)

    kg = KnowledgeGraph.load(HERE / "map.ttl")
    with (HERE / "approach.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    poses = {
        URIRef(APARTMENT + row["place"]): tuple(float(row[k]) for k in ("x", "y", "yaw"))
        for row in rows
    }
    places = set(kg.map.subjects(RDF.type, ISFR.Place))
    assert len(rows) == len(places) == 10 and set(poses) == places
    for place in places:
        anchors = list(kg.map.objects(place, ISFR.anchoredBy))
        assert len(anchors) == 1
        kinds = set(kg.map.objects(anchors[0], RDF.type))
        assert kinds in ({ISFR.GapAnchor}, {ISFR.ObjectAnchor})
        assert len(list(kg.map.objects(place, ISFR.inRoom))) == 1
    hints = set(kg.map.objects(None, ISFR.hint))
    for predicate in (ISFR.x, ISFR.y, ISFR.yaw):
        assert set(kg.map.subjects(predicate, None)) <= hints
    for edge in edges(kg):
        x, y, yaw = poses[edge.source]
        tx, ty, tyaw = poses[edge.target]
        actual_x = x + math.cos(yaw) * edge.hint.x - math.sin(yaw) * edge.hint.y
        actual_y = y + math.sin(yaw) * edge.hint.x + math.cos(yaw) * edge.hint.y
        angle = yaw + edge.hint.yaw - tyaw
        assert math.hypot(actual_x - tx, actual_y - ty) < 1e-6
        assert abs(math.atan2(math.sin(angle), math.cos(angle))) < 1e-6
    print("\nPASS: all exercise targets, 10 anchored places and relative hints (both directions).")


if __name__ == "__main__":
    verify()
