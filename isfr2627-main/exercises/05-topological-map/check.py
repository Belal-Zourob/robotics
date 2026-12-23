"""Check the week 5 micro-project: the map and grounding.

    PYTHONPATH=. python3 exercises/05-topological-map/check.py

Loads map.ttl over the base ontology, searches a route between each required
pair of places, runs the stub detector from each row of approach.csv, grounds
what it sees at that place, closes the graph, and runs the two queries. Each
part reports on its own, so one unfinished part does not hide the others.
"""

from __future__ import annotations

import csv
import sys
import traceback
from dataclasses import dataclass, field
from pathlib import Path

from rdflib import RDF, RDFS, Graph, URIRef

from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.knowledge.queries import name_of, select
from isfr.knowledge.topology import MapError, edges, route
from isfr.perception.grounding import ground
from isfr.perception.stub import StubDetector

HERE = Path(__file__).resolve().parent
APARTMENT = "https://isfr.tsiogkas.me/apartment#"
REQUIRED = [
    ("round_table_place", "coffee_table_place"),
    ("coffee_table_place", "sofa_place"),
    ("coffee_table_place", "dining_table_place"),
    ("dining_table_place", "round_table_place"),
]
MAP_PREDICATES = {
    RDF.type,
    RDF.first,
    RDF.rest,
    RDFS.label,
    RDFS.comment,
    ISFR.inRoom,
    ISFR.anchoredBy,
    ISFR.joins,
    ISFR.width,
    ISFR.anchorClass,
    ISFR.approach,
    ISFR.standOff,
    ISFR["from"],
    ISFR.to,
    ISFR.hint,
    ISFR.x,
    ISFR.y,
    ISFR.yaw,
}
DRINKS = [
    "water bottle",
    "beer bottle",
    "beer bottle(1)",
    "beer bottle(2)",
    "beer bottle(3)",
    "beer bottle(4)",
]


@dataclass
class Report:
    routes: dict = field(default_factory=dict)
    stray_predicates: list = field(default_factory=list)
    rooms: list = field(default_factory=list)
    drinks: list = field(default_factory=list)
    grounded: dict = field(default_factory=dict)
    seconds: float = 0.0
    errors: list = field(default_factory=list)


def check_map(kg: KnowledgeGraph, directory: Path, report: Report) -> None:
    alone = Graph().parse(directory / "map.ttl", format="turtle")
    report.stray_predicates = sorted(
        {name_of(alone, p) for p in alone.predicates() if p not in MAP_PREDICATES}
    )
    try:
        edges(kg)
    except MapError as error:
        report.errors.append(f"map: {error}")
        return
    for a, b in REQUIRED:
        path = route(kg, URIRef(APARTMENT + a), URIRef(APARTMENT + b))
        report.routes[(a, b)] = (
            None if path is None else [name_of(kg.map, e.target) for e in path]
        )


def check_grounding(kg: KnowledgeGraph, directory: Path, report: Report) -> None:
    stub = StubDetector()
    with (directory / "approach.csv").open() as file:
        rows = list(csv.DictReader(file))
    places = set(kg.map.subjects(RDF.type, ISFR.Place))
    for row in rows:
        place = URIRef(APARTMENT + row["place"])
        if place not in places:
            report.errors.append(
                f"approach.csv: {row['place']} is not a place in map.ttl"
            )
            continue
        seen = stub.detect(float(row["x"]), float(row["y"]), float(row["yaw"]))
        ground(kg, place, seen)
        room = name_of(kg.map, kg.map.value(place, ISFR.inRoom))
        for detection in seen:
            report.grounded.setdefault(detection.source, []).append(
                (row["place"], room)
            )
    closure = kg.close()
    report.seconds = closure.seconds
    union = kg.union()
    for name, target in (("rooms", "rooms"), ("drinks", "drinks")):
        try:
            text = (directory / "queries" / f"{name}.rq").read_text()
            setattr(report, target, select(union, text))
        except Exception as error:  # noqa: BLE001 - student code may fail in any way
            report.errors.append(f"queries/{name}.rq: {error}")


def main(directory: Path = HERE) -> Report:
    report = Report()
    try:
        kg = KnowledgeGraph.load(directory / "map.ttl")
    except Exception as error:  # noqa: BLE001 - student code may fail in any way
        report.errors.append(f"loading: {error}")
        return report
    for part in (check_map, check_grounding):
        try:
            part(kg, directory, report)
        except Exception:  # noqa: BLE001 - student code may fail in any way
            report.errors.append(f"{part.__name__}: {traceback.format_exc(limit=-3)}")
    return report


def show(report: Report) -> None:
    print("Part 1: the map")
    for (a, b), path in report.routes.items():
        print(f"  {a} to {b}: " + ("no route" if path is None else " -> ".join(path)))
    if report.stray_predicates:
        print(
            "  predicates outside the map vocabulary: "
            + ", ".join(report.stray_predicates)
        )
    print(f"\nPart 2: grounding (closure took {report.seconds:.2f} s)")
    for row in report.rooms:
        print("  room: " + " | ".join(row))
    for row in report.drinks:
        print("  seen: " + " | ".join(row))
    for drink in DRINKS:
        where = report.grounded.get(drink, [])
        print(
            f"  {drink}: "
            + (", ".join(f"{p} ({r})" for p, r in where) or "not grounded")
        )
    for error in report.errors:
        print(f"\nerror: {error}")


if __name__ == "__main__":
    show(main(Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else HERE))
