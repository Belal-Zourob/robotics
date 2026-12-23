"""P1.4a: the base ontology and isfr.knowledge (docs/specs/2026-10-04-week-4-bundle.md)."""

import subprocess
import sys
from pathlib import Path

from rdflib import OWL, RDF, URIRef

import isfr
from isfr.knowledge.ontology import ISFR, base_path, load, reason
from isfr.knowledge.queries import name_of, select

TWO_ROOMS = """
@prefix isfr: <https://isfr.tsiogkas.me/ontology/isfr#> .
@prefix : <https://example.org/test#> .
:room_a a isfr:Room . :room_b a isfr:Room . :room_c a isfr:Room .
:worktop isfr:inRoom :room_a . :vanity isfr:inRoom :room_b .
:sofa_place isfr:inRoom :room_c .
:sink_1 a isfr:KitchenSink ; isfr:objectAt :worktop .
:sink_2 a isfr:BathroomSink ; isfr:objectAt :vanity .
"""
T = "https://example.org/test#"


def _graph(tmp_path, text=TWO_ROOMS):
    path = tmp_path / "facts.ttl"
    path.write_text(text)
    return load(path)


def test_the_namespace_is_the_course_domain():
    assert str(ISFR) == "https://isfr.tsiogkas.me/ontology/isfr#"


def test_the_base_ontology_is_in_the_repository():
    root = Path(isfr.__file__).resolve().parent.parent
    assert base_path() == root / "data" / "ontology" / "isfr-base.ttl"
    assert base_path().is_file()


def test_the_base_ontology_parses_and_declares_its_core_classes():
    graph = load()
    for name in (
        "Room",
        "Place",
        "Drink",
        "Container",
        "Person",
        "Kitchen",
        "KitchenSink",
    ):
        assert (ISFR[name], RDF.type, OWL.Class) in graph, name


def test_a_room_with_a_kitchen_sink_is_inferred_to_be_a_kitchen(tmp_path):
    closure = reason(_graph(tmp_path))
    from rdflib import URIRef

    assert (URIRef(T + "room_a"), RDF.type, ISFR.Kitchen) in closure.graph
    assert (URIRef(T + "room_a"), RDF.type, ISFR.Kitchen) in closure.inferred


def test_a_bathroom_sink_does_not_make_a_kitchen(tmp_path):
    from rdflib import URIRef

    closure = reason(_graph(tmp_path))
    assert (URIRef(T + "room_b"), RDF.type, ISFR.Kitchen) not in closure.graph
    assert (URIRef(T + "room_c"), RDF.type, ISFR.Kitchen) not in closure.graph


def test_reason_leaves_its_input_unchanged_and_returns_only_new_triples(tmp_path):
    graph = _graph(tmp_path)
    before = set(graph)
    closure = reason(graph)
    assert set(graph) == before
    assert not (set(closure.inferred) & before)
    assert set(closure.graph) == before | set(closure.inferred)
    assert closure.seconds > 0


LABELLED = (
    TWO_ROOMS
    + """
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .
:room_a rdfs:label "the kitchen" .
:sink_1 isfr:volume 12 .
"""
)


def test_name_of_prefers_the_label_then_the_local_name(tmp_path):
    from rdflib import Literal, URIRef

    graph = _graph(tmp_path, LABELLED)
    assert name_of(graph, URIRef(T + "room_a")) == "the kitchen"
    assert name_of(graph, URIRef(T + "room_b")) == "room_b"
    assert name_of(graph, ISFR.Kitchen) == "Kitchen"
    assert name_of(graph, Literal(12)) == "12"


def test_select_returns_sorted_readable_rows(tmp_path):
    graph = reason(_graph(tmp_path, LABELLED)).graph
    rows = select(graph, "SELECT ?room WHERE { ?room a isfr:Room }")
    assert rows == [("room_b",), ("room_c",), ("the kitchen",)]


def test_select_sees_the_graph_prefixes(tmp_path):
    graph = _graph(tmp_path)
    graph.bind("t", T)
    assert select(graph, "SELECT ?s WHERE { ?s isfr:objectAt t:worktop }") == [
        ("sink_1",)
    ]


def test_import_isfr_knowledge_is_light():
    code = (
        "import sys, isfr.knowledge, isfr.knowledge.ontology, isfr.knowledge.queries, isfr.knowledge.graph;"
        "print(sorted(m for m in ('mujoco', 'torch', 'zmq', 'ultralytics') if m in sys.modules))"
    )
    cwd = Path(isfr.__file__).resolve().parents[1]
    out = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        check=True,
        cwd=cwd,
    )
    assert out.stdout.strip() == "[]"


W5_CLASSES = (
    "Corridor",
    "Anchor",
    "GapAnchor",
    "ObjectAnchor",
    "Edge",
    "MetaAction",
    "Parameter",
    "Step",
)
W5_OBJECT_PROPERTIES = (
    "anchoredBy",
    "joins",
    "anchorClass",
    "approach",
    "from",
    "to",
    "hint",
    "pose",
    "parameter",
    "parameterClass",
    "step",
)
W5_DATA_PROPERTIES = (
    "width",
    "standOff",
    "x",
    "y",
    "yaw",
    "blocked",
    "parameterIndex",
    "variable",
    "stepIndex",
    "call",
)


def test_the_base_ontology_declares_the_map_and_meta_action_terms():
    graph = load()
    for name in W5_CLASSES:
        assert (ISFR[name], RDF.type, OWL.Class) in graph, name
    for name in W5_OBJECT_PROPERTIES:
        assert (ISFR[name], RDF.type, OWL.ObjectProperty) in graph, name
    for name in W5_DATA_PROPERTIES:
        assert (ISFR[name], RDF.type, OWL.DatatypeProperty) in graph, name


def test_the_map_terms_keep_the_kitchen_inference(tmp_path):
    text = (
        TWO_ROOMS
        + """
:door a isfr:Place ; isfr:inRoom :room_a ;
    isfr:anchoredBy [ a isfr:GapAnchor ; isfr:width 0.9 ; isfr:joins ( :room_a :room_b ) ] .
:e1 a isfr:Edge ; isfr:from :door ; isfr:to :worktop ;
    isfr:hint [ isfr:x 1.0 ; isfr:y 0.0 ; isfr:yaw 0.0 ] .
"""
    )
    closure = reason(_graph(tmp_path, text))
    assert (URIRef(T + "room_a"), RDF.type, ISFR.Kitchen) in closure.graph
    assert (URIRef(T + "room_b"), RDF.type, ISFR.Kitchen) not in closure.graph
    assert (URIRef(T + "worktop"), RDF.type, ISFR.Place) in closure.graph
