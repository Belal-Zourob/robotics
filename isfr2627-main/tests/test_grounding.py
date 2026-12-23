"""P1.7: grounding detections into the belief graph (spec 5.4, R10, R15)."""

from rdflib import RDF, URIRef

from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.perception.detection import Detection
from isfr.perception.grounding import ground

T = "https://example.org/test#"


def _kg(tmp_path, anchor_class):
    path = tmp_path / "map.ttl"
    path.write_text(
        f"""
@prefix isfr: <https://isfr.tsiogkas.me/ontology/isfr#> .
@prefix : <{T}> .
:room a isfr:Room .
:here a isfr:Place ; isfr:inRoom :room ;
    isfr:anchoredBy [ a isfr:ObjectAnchor ; isfr:anchorClass isfr:{anchor_class} ] .
"""
    )
    return KnowledgeGraph.load(path)


HERE = URIRef(T + "here")
ROOM = URIRef(T + "room")
SINK = Detection("sink", 0.9, 0.6, 0.0)


def test_a_sink_at_a_kitchen_sink_place_makes_a_kitchen(tmp_path):
    kg = _kg(tmp_path, "KitchenSink")
    (sink,), _ = ground(kg, HERE, [SINK])
    assert (sink, RDF.type, ISFR.KitchenSink) in kg.belief
    kg.close()
    assert (ROOM, RDF.type, ISFR.Kitchen) in kg.inferred


def test_a_sink_at_a_bathroom_sink_place_does_not(tmp_path):
    kg = _kg(tmp_path, "BathroomSink")
    ground(kg, HERE, [SINK])
    kg.close()
    assert (ROOM, RDF.type, ISFR.Kitchen) not in kg.union()


def test_a_detection_the_anchor_does_not_explain_takes_the_general_class(tmp_path):
    kg = _kg(tmp_path, "Sofa")
    (sink,), _ = ground(kg, HERE, [SINK])
    assert (sink, RDF.type, ISFR.Sink) in kg.belief
    kg.close()
    assert (ROOM, RDF.type, ISFR.Kitchen) not in kg.union()


def test_only_the_nearest_matching_detection_takes_the_anchor_class(tmp_path):
    kg = _kg(tmp_path, "KitchenSink")
    near, far = Detection("sink", 0.9, 0.6, 0.0), Detection("sink", 0.9, 2.5, 1.0)
    (a, b), _ = ground(kg, HERE, [far, near])
    assert (b, RDF.type, ISFR.KitchenSink) in kg.belief
    assert (a, RDF.type, ISFR.Sink) in kg.belief


def test_a_pose_is_relative_to_the_place_and_written_to_belief_only(tmp_path):
    kg = _kg(tmp_path, "KitchenSink")
    map_size = len(kg.map)
    (sink,), _ = ground(kg, HERE, [SINK])
    assert (sink, ISFR.objectAt, HERE) in kg.belief
    pose = kg.belief.value(sink, ISFR.pose)
    assert float(kg.belief.value(pose, ISFR.x)) == 0.6
    assert float(kg.belief.value(pose, ISFR.y)) == 0.0
    assert len(kg.map) == map_size


def test_seeing_the_same_thing_again_reuses_the_individual(tmp_path):
    kg = _kg(tmp_path, "Sofa")
    bottles = [Detection("bottle", 0.8, 0.7, 0.1), Detection("bottle", 0.8, 0.7, 0.3)]
    first, _ = ground(kg, HERE, bottles)
    again, _ = ground(kg, HERE, [Detection("bottle", 0.8, 0.72, 0.12)])
    assert len(set(first)) == 2
    assert again == (first[0],)


def test_a_detection_no_class_carries_is_returned_ungrounded(tmp_path):
    kg = _kg(tmp_path, "Sofa")
    odd = Detection("giraffe", 0.5, 1.0, 0.0)
    individuals, ungrounded = ground(kg, HERE, [odd])
    assert individuals == ()
    assert ungrounded == (odd,)


def test_a_person_is_left_ungrounded(tmp_path):
    kg = _kg(tmp_path, "Sofa")
    person = Detection("person", 0.9, 1.0, 0.2)
    individuals, ungrounded = ground(kg, HERE, [person])
    assert individuals == ()
    assert ungrounded == (person,)
    assert not list(kg.belief.subjects(RDF.type, ISFR.Person))
