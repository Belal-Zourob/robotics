"""Week 5 example: a small flat as a map, a route, a reroute and a grounded kitchen.

    PYTHONPATH=. python3 examples/05-topological-map/main.py

A flat of four places and four edges. The script prints the edges with their
hints, finds the route from the bed to the counter, blocks the serving hatch
and finds the route again. It then stands a stub detector at two places,
grounds what it sees there, and asks which rooms have a type before and after
reasoning. Rows the reasoner added are marked +.

POSES holds world coordinates for the stub detector. They never enter a graph.
"""

from __future__ import annotations

from pathlib import Path

from rdflib import RDF, URIRef

from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.queries import name_of, select
from isfr.knowledge.topology import edges, route
from isfr.perception.grounding import ground
from isfr.perception.stub import StubDetector

HERE = Path(__file__).resolve().parent
FLAT = "https://isfr.tsiogkas.me/ontology/flat#"
POSES = {
    "counter_place": (2.0, 0.0, 0.0),
    "bed_place": (1.38, -1.9, -1.57),
}
ROOM_TYPES = """
    SELECT ?room ?type WHERE {
        ?room a isfr:Room ; a ?type .
        ?type rdfs:subClassOf isfr:Room .
        FILTER (isIRI(?type) && ?type != isfr:Room)
    }
"""


def place(name: str) -> URIRef:
    return URIRef(FLAT + name)


def two_decimals(value: float) -> str:
    return f"{round(value, 2) + 0.0:.2f}"


def show_route(kg: KnowledgeGraph, start: str, goal: str, prefix: str) -> None:
    path = route(kg, place(start), place(goal))
    if path is None:
        print(prefix + "no route")
        return
    names = [name_of(kg.map, place(start))]
    names += [name_of(kg.map, step.target) for step in path]
    print(prefix + " -> ".join(names))


def main() -> None:
    kg = KnowledgeGraph.load(HERE / "flat.ttl")

    print("edges:")
    for edge in edges(kg):
        h = edge.hint
        print(
            f"  {name_of(kg.map, edge.source)} -> {name_of(kg.map, edge.target)}: "
            f"x {two_decimals(h.x)} m, y {two_decimals(h.y)} m, yaw {two_decimals(h.yaw)} rad"
            + ("" if edge.authored else " (derived)")
        )

    show_route(kg, "bed_place", "counter_place", "route: ")
    kg.block(place("hatch"))
    show_route(kg, "bed_place", "counter_place", "after blocking the hatch: ")

    stub = StubDetector(HERE / "flat_world.json")
    for name, pose in POSES.items():
        here = place(name)
        seen = stub.detect(*pose)
        individuals, ungrounded = ground(kg, here, seen)
        print(f"\nat the {name_of(kg.map, here)} the stub sees:")
        for d in seen:
            print(
                f"  {d.coco}: {two_decimals(d.x)} m ahead, {two_decimals(d.y)} m left"
            )
        print("grounded as:")
        for iri in individuals:
            kind = kg.belief.value(iri, RDF.type)
            print(f"  {name_of(kg.belief, iri)}: {name_of(kg.map, kind)}")
        for d in ungrounded:
            print(f"  {d.coco}: no class carries this name")

    before = set(select(kg.asserted(), ROOM_TYPES))
    closure = kg.close()
    after = select(kg.union(), ROOM_TYPES)
    print("\nWhich rooms have a type beyond Room?")
    print(f"  before reasoning: {len(before)} rows; after: {len(after)} rows")
    for row in after:
        print(f"  {' ' if row in before else '+'} " + " | ".join(row))
    print(f"closure took {closure.seconds:.3f} s")


if __name__ == "__main__":
    main()
