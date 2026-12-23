"""P1.4b: the knowledge graph's three named graphs (spec section 5.2)."""

from rdflib import RDF, Literal, URIRef

from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR

T = "https://example.org/test#"
FACTS = """
@prefix isfr: <https://isfr.tsiogkas.me/ontology/isfr#> .
@prefix : <https://example.org/test#> .
:kitchen a isfr:Room . :sink_place a isfr:Place ; isfr:inRoom :kitchen .
:e1 a isfr:Edge .
"""


def _kg(tmp_path):
    path = tmp_path / "map.ttl"
    path.write_text(FACTS)
    return KnowledgeGraph.load(path)


def test_load_puts_the_base_and_the_files_in_the_map_graph(tmp_path):
    kg = _kg(tmp_path)
    assert (ISFR.Kitchen, None, None) in kg.map
    assert (URIRef(T + "sink_place"), ISFR.inRoom, URIRef(T + "kitchen")) in kg.map
    assert len(kg.belief) == 0
    assert len(kg.inferred) == 0


def test_block_writes_to_the_belief_graph_only(tmp_path):
    kg = _kg(tmp_path)
    edge = URIRef(T + "e1")
    before = len(kg.map)
    assert not kg.is_blocked(edge)
    kg.block(edge)
    assert kg.is_blocked(edge)
    assert (edge, ISFR.blocked, Literal(True)) in kg.belief
    assert len(kg.map) == before


def test_close_infers_from_map_and_belief_into_the_inferred_graph(tmp_path):
    kg = _kg(tmp_path)
    sink = URIRef(T + "sink_1")
    kg.belief.add((sink, RDF.type, ISFR.KitchenSink))
    kg.belief.add((sink, ISFR.objectAt, URIRef(T + "sink_place")))
    map_size = len(kg.map)
    closure = kg.close()
    assert (URIRef(T + "kitchen"), RDF.type, ISFR.Kitchen) in kg.inferred
    assert closure.seconds >= 0
    assert len(kg.map) == map_size


def test_close_replaces_what_it_inferred_before(tmp_path):
    kg = _kg(tmp_path)
    sink = URIRef(T + "sink_1")
    kg.belief.add((sink, RDF.type, ISFR.KitchenSink))
    kg.belief.add((sink, ISFR.objectAt, URIRef(T + "sink_place")))
    kg.close()
    kg.belief.remove((sink, None, None))
    kg.close()
    assert (URIRef(T + "kitchen"), RDF.type, ISFR.Kitchen) not in kg.inferred


def test_union_holds_all_three_graphs(tmp_path):
    kg = _kg(tmp_path)
    sink = URIRef(T + "sink_1")
    kg.belief.add((sink, RDF.type, ISFR.KitchenSink))
    kg.belief.add((sink, ISFR.objectAt, URIRef(T + "sink_place")))
    kg.close()
    union = kg.union()
    assert (URIRef(T + "sink_place"), ISFR.inRoom, URIRef(T + "kitchen")) in union
    assert (sink, RDF.type, ISFR.KitchenSink) in union
    assert (URIRef(T + "kitchen"), RDF.type, ISFR.Kitchen) in union
    assert ("isfr", URIRef(str(ISFR))) in set(union.namespaces())
