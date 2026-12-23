"""Probe 1 of the D3 spec (docs/specs/2026-09-11-d3-knowledge-graph.md,
section 7): owlrl infers a room's type from what is seen in it, using only
constructs the OWL 2 RL profile admits. Kept as a test so that an owlrl
upgrade that loses the inference fails here, not inside P1.4.

The namespace is a placeholder on example.org on purpose. P1.4 owns the
real base namespace, and minting it here would mean reconciling two IRI
choices later."""

import owlrl
from rdflib import RDF, Graph, Namespace

ISFR = Namespace("http://example.org/isfr-probe#")

AXIOMS = """
@prefix isfr: <http://example.org/isfr-probe#> .
@prefix owl: <http://www.w3.org/2002/07/owl#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .

isfr:inRoom a owl:ObjectProperty .
isfr:objectAt a owl:ObjectProperty .
isfr:contains a owl:ObjectProperty ;
    owl:propertyChainAxiom ( [ owl:inverseOf isfr:inRoom ]
                             [ owl:inverseOf isfr:objectAt ] ) .

[ owl:intersectionOf ( isfr:Room
                       [ a owl:Restriction ;
                         owl:onProperty isfr:contains ;
                         owl:someValuesFrom isfr:Sink ] ) ]
    rdfs:subClassOf isfr:Kitchen .
"""

FACTS = """
@prefix isfr: <http://example.org/isfr-probe#> .

isfr:room_a a isfr:Room .
isfr:room_b a isfr:Room .
isfr:sink_place isfr:inRoom isfr:room_a .
isfr:couch_place isfr:inRoom isfr:room_b .
isfr:sink_1 a isfr:Sink ;
    isfr:objectAt isfr:sink_place .
"""


def _closure(*documents: str) -> Graph:
    graph = Graph()
    for document in documents:
        graph.parse(data=document, format="turtle")
    owlrl.DeductiveClosure(owlrl.OWLRL_Semantics).expand(graph)
    return graph


def test_a_room_where_a_sink_is_seen_is_inferred_to_be_a_kitchen():
    graph = _closure(AXIOMS, FACTS)
    assert (ISFR.room_a, RDF.type, ISFR.Kitchen) in graph


def test_a_room_where_no_sink_is_seen_is_not_inferred_to_be_a_kitchen():
    graph = _closure(AXIOMS, FACTS)
    assert (ISFR.room_b, RDF.type, ISFR.Kitchen) not in graph
