"""P1.4b: the bus @context maps the keys the ontology shares (D6)."""

import json
from pathlib import Path

from rdflib import BNode, Graph

import isfr
from isfr.knowledge.ontology import ISFR

CONTEXT = Path(isfr.__file__).resolve().parent / "knowledge" / "context.jsonld"


def test_a_pose_message_expands_to_isfr_terms():
    message = {"tick": 41, "x": 1.5, "y": -0.25, "yaw": 0.75}
    document = {"@context": json.loads(CONTEXT.read_text())["@context"], **message}
    graph = Graph().parse(data=json.dumps(document), format="json-ld")
    (subject,) = set(graph.subjects())
    assert isinstance(subject, BNode)
    assert float(graph.value(subject, ISFR.x)) == 1.5
    assert float(graph.value(subject, ISFR.y)) == -0.25
    assert float(graph.value(subject, ISFR.yaw)) == 0.75
    assert len(graph) == 3
