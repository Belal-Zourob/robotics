"""P1.4b: hints, edges and route search (spec sections 5.3, R11, R12)."""

import math

import pytest
from rdflib import URIRef

from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.topology import (
    Hint,
    MapError,
    compose,
    edges,
    invert,
    neighbours,
    reachable,
    route,
    wrap,
)
from isfr.testing import SMALL

HINTS = [
    Hint(2.0, 0.5, 1.57),
    Hint(-0.5, 3.0, 0.0),
    Hint(1.2, -2.2, -2.9),
    Hint(0.0, 0.0, math.pi),
]


def _close(a: Hint, b: Hint, tol: float = 1e-9) -> bool:
    return (
        abs(a.x - b.x) < tol and abs(a.y - b.y) < tol and abs(wrap(a.yaw - b.yaw)) < tol
    )


@pytest.mark.parametrize("h", HINTS)
def test_a_hint_composed_with_its_inverse_is_the_identity(h):
    assert _close(compose(h, invert(h)), Hint(0.0, 0.0, 0.0))
    assert _close(compose(invert(h), h), Hint(0.0, 0.0, 0.0))


def test_invert_of_a_quarter_turn():
    # Target 2 m ahead, facing left. The target's x axis is the source's y axis,
    # so the source, 2 m behind the target in the source's x, lies 2 m to the
    # target's left, and faces the target's right.
    h = invert(Hint(2.0, 0.0, math.pi / 2))
    assert h.x == pytest.approx(0.0, abs=1e-12)
    assert h.y == pytest.approx(2.0)
    assert h.yaw == pytest.approx(-math.pi / 2)


def test_compose_chains_two_edges():
    # 1 m ahead and turn left, then 1 m ahead: 1 m ahead and 1 m to the left.
    h = compose(Hint(1.0, 0.0, math.pi / 2), Hint(1.0, 0.0, 0.0))
    assert _close(h, Hint(1.0, 1.0, math.pi / 2))


def test_wrap_keeps_angles_in_minus_pi_to_pi():
    assert wrap(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap(-3 * math.pi / 2) == pytest.approx(math.pi / 2)


def P(name: str) -> URIRef:
    return URIRef(SMALL + name)


def _names(path):
    return [e.target.split("#")[1] for e in path]


def test_every_authored_edge_gains_a_reverse_with_the_inverted_hint(small_kg):
    found = edges(small_kg)
    assert len(found) == 8
    e1 = next(e for e in found if e.iri == P("e1") and e.authored)
    back = next(e for e in found if e.iri == P("e1") and not e.authored)
    assert (back.source, back.target) == (e1.target, e1.source)
    assert _close(compose(e1.hint, back.hint), Hint(0.0, 0.0, 0.0))


def test_neighbours_follow_edges_in_both_directions(small_kg):
    assert neighbours(small_kg, P("sink_place")) == [P("kitchen_door"), P("sofa_place")]


def test_route_takes_the_cheapest_path(small_kg):
    assert _names(route(small_kg, P("sofa_place"), P("sink_place"))) == ["sink_place"]


def test_route_goes_round_a_blocked_edge(small_kg):
    small_kg.block(P("hatch"))
    assert _names(route(small_kg, P("sofa_place"), P("sink_place"))) == [
        "lounge_door",
        "kitchen_door",
        "sink_place",
    ]


def test_blocking_an_edge_closes_both_directions(small_kg):
    small_kg.block(P("hatch"))
    assert P("sofa_place") not in neighbours(small_kg, P("sink_place"))
    assert P("sink_place") not in neighbours(small_kg, P("sofa_place"))


def test_route_is_none_when_nothing_connects(small_kg):
    small_kg.block(P("hatch"))
    small_kg.block(P("e2"))
    assert route(small_kg, P("sofa_place"), P("sink_place")) is None


def test_route_to_the_start_is_empty(small_kg):
    assert route(small_kg, P("sofa_place"), P("sofa_place")) == []


def test_reachable_holds_connected_pairs_and_each_place_with_itself(small_kg):
    pairs = reachable(small_kg)
    assert len(pairs) == 16
    assert (P("sofa_place"), P("sofa_place")) in pairs
    small_kg.block(P("hatch"))
    small_kg.block(P("e2"))
    pairs = reachable(small_kg)
    assert (P("sofa_place"), P("sink_place")) not in pairs
    assert (P("sofa_place"), P("lounge_door")) in pairs
    assert (P("sink_place"), P("sink_place")) in pairs


BROKEN = {
    "both directions": """
:a a isfr:Place . :b a isfr:Place .
:e1 a isfr:Edge ; isfr:from :a ; isfr:to :b ; isfr:hint [ isfr:x 1.0 ; isfr:y 0.0 ; isfr:yaw 0.0 ] .
:e2 a isfr:Edge ; isfr:from :b ; isfr:to :a ; isfr:hint [ isfr:x -1.0 ; isfr:y 0.0 ; isfr:yaw 0.0 ] .
""",
    "not a place": """
:a a isfr:Place . :b a isfr:Room .
:e1 a isfr:Edge ; isfr:from :a ; isfr:to :b ; isfr:hint [ isfr:x 1.0 ; isfr:y 0.0 ; isfr:yaw 0.0 ] .
""",
    "no yaw": """
:a a isfr:Place . :b a isfr:Place .
:e1 a isfr:Edge ; isfr:from :a ; isfr:to :b ; isfr:hint [ isfr:x 1.0 ; isfr:y 0.0 ] .
""",
    "a loop": """
:a a isfr:Place .
:e1 a isfr:Edge ; isfr:from :a ; isfr:to :a ; isfr:hint [ isfr:x 1.0 ; isfr:y 0.0 ; isfr:yaw 0.0 ] .
""",
}


@pytest.mark.parametrize("case", sorted(BROKEN))
def test_a_broken_map_raises_naming_the_edge(tmp_path, case):
    path = tmp_path / "map.ttl"
    path.write_text(
        "@prefix isfr: <https://isfr.tsiogkas.me/ontology/isfr#> .\n"
        "@prefix : <https://example.org/test#> .\n" + BROKEN[case]
    )
    with pytest.raises(MapError, match="e1"):
        edges(KnowledgeGraph.load(path))
