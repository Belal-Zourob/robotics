"""P1.7: detections, COCO names and the stub detector (spec 5.6, R8, R16)."""

import math
import subprocess
import sys
from pathlib import Path

import isfr
from isfr.knowledge.ontology import ISFR, load
from isfr.perception.coco import carrier, coco_names, coco_of
from isfr.perception.detection import Detection
from isfr.perception.stub import StubDetector, crosses

WALL = {"name": "w", "x": 0.0, "y": 0.0, "yaw": 0.0, "size": [0.2, 2.0]}
SMALL_WORLD = {
    "objects": [
        {
            "name": "bottle near",
            "class": "Bottle",
            "room": "a",
            "on": "",
            "x": 0.8,
            "y": 0.0,
        },
        {
            "name": "bottle far",
            "class": "Bottle",
            "room": "a",
            "on": "",
            "x": 1.5,
            "y": 0.0,
        },
        {
            "name": "sink",
            "class": "KitchenSink",
            "room": "a",
            "on": "",
            "x": 3.0,
            "y": 0.0,
        },
        {"name": "can", "class": "Can", "room": "a", "on": "", "x": 0.5, "y": 0.0},
        {
            "name": "fridge behind",
            "class": "Fridge",
            "room": "a",
            "on": "",
            "x": -3.0,
            "y": 0.0,
        },
        {
            "name": "sink past wall",
            "class": "KitchenSink",
            "room": "b",
            "on": "",
            "x": 0.0,
            "y": 3.0,
        },
    ],
    "walls": [{"name": "w", "x": 0.0, "y": 2.0, "yaw": 0.0, "size": [4.0, 0.2]}],
}


def test_a_class_inherits_its_coco_name():
    graph = load()
    assert coco_of(graph, ISFR.KitchenSink) == "sink"
    assert coco_of(graph, ISFR.WineGlass) == "wine glass"
    assert coco_of(graph, ISFR.Can) is None
    assert carrier(graph, "sink") == ISFR.Sink
    assert carrier(graph, "cup") == ISFR.Glass
    assert coco_names()["Bottle"] == "bottle"


def test_crosses_detects_a_segment_through_a_box():
    assert crosses((-1.0, 0.0), (1.0, 0.0), WALL)
    assert not crosses((-1.0, 1.5), (1.0, 1.5), WALL)
    assert not crosses((-1.0, 0.0), (-0.5, 0.0), WALL)
    turned = {**WALL, "yaw": math.pi / 2}
    assert not crosses((-1.0, 0.5), (1.0, 0.5), turned)


def test_the_stub_sees_by_range_field_of_view_and_line_of_sight():
    stub = StubDetector(SMALL_WORLD)
    seen = stub.detect(0.0, 0.0, 0.0)
    assert [d.source for d in seen] == ["bottle near", "sink"]
    near = seen[0]
    assert near == Detection("bottle", 1.0, 0.8, 0.0, "bottle near")
    assert [d.source for d in stub.detect(0.0, 0.0, math.pi / 2)] == []


def test_detections_are_in_the_robot_frame():
    stub = StubDetector(SMALL_WORLD)
    (d,) = [d for d in stub.detect(3.0, -0.6, math.pi / 2) if d.source == "sink"]
    assert d.x == 0.6
    assert d.y == 0.0


def test_the_stub_is_deterministic_on_the_apartment():
    stub = StubDetector()
    assert stub.detect(-2.8, -1.52, math.pi) == stub.detect(-2.8, -1.52, math.pi)
    assert "sink" in [d.coco for d in stub.detect(-2.8, -1.52, math.pi)]


MOUNTED_WORLD = {
    "objects": [
        {
            "name": "tap",
            "class": "KitchenSink",
            "room": "a",
            "on": "",
            "x": 2.0,
            "y": 0.0,
        }
    ],
    "walls": [{"name": "w", "x": 2.05, "y": 0.0, "yaw": 0.0, "size": [0.3, 3.0]}],
}


def test_the_stub_sees_an_object_mounted_on_a_wall():
    stub = StubDetector(MOUNTED_WORLD)
    assert [d.source for d in stub.detect(0.0, 0.0, 0.0)] == ["tap"]
    screen = {"name": "s", "x": 1.0, "y": 0.0, "yaw": 0.0, "size": [0.1, 3.0]}
    screened = {**MOUNTED_WORLD, "walls": [*MOUNTED_WORLD["walls"], screen]}
    assert StubDetector(screened).detect(0.0, 0.0, 0.0) == []


def test_the_stub_sees_the_apartment_bathroom_sink_from_inside_its_room():
    # wall 7(2) spans x -10.02..-6.82, y -6.75..-6.45 and the sink sits on its
    # south face (-8.35, -6.75). The wc region spans y -8.43..-6.60, so the
    # robot stands 1.0 m south of the sink, facing +y (yaw pi/2).
    seen = StubDetector().detect(-8.35, -7.75, math.pi / 2)
    assert "bathroom sink" in [d.source for d in seen]


def test_a_mounting_wall_still_hides_the_object_from_its_far_side():
    stub = StubDetector(MOUNTED_WORLD)
    assert stub.detect(4.0, 0.0, math.pi) == []
    on_the_face = {**MOUNTED_WORLD["objects"][0], "x": 1.9 - 1e-6}
    world = {**MOUNTED_WORLD, "objects": [on_the_face]}
    assert [d.source for d in StubDetector(world).detect(0.0, 0.0, 0.0)] == ["tap"]
    assert StubDetector(world).detect(4.0, 0.0, math.pi) == []


def test_the_apartment_sinks_are_hidden_from_the_far_side_of_their_wall():
    stub = StubDetector()
    # From the living room, through wall 7(2).
    assert "bathroom sink" not in [
        d.source for d in stub.detect(-8.35, -5.75, -math.pi / 2)
    ]
    # From room_1, through wall 7(9), whose sink(2) faces east.
    assert "sink(2)" not in [d.source for d in stub.detect(-6.444, -9.99, 0.0)]
    assert "sink(2)" in [d.source for d in stub.detect(-4.444, -9.99, math.pi)]


def test_import_isfr_perception_is_light():
    code = (
        "import sys, isfr.perception, isfr.perception.stub, isfr.perception.coco, isfr.perception.detection, isfr.perception.grounding;"
        "print(sorted(m for m in ('mujoco', 'torch', 'zmq', 'ultralytics') if m in sys.modules))"
    )
    out = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        check=True,
        cwd=Path(isfr.__file__).resolve().parents[1],
    )
    assert out.stdout.strip() == "[]"


def test_the_stub_sees_the_person_beside_the_sofa():
    seen = StubDetector().detect(-7.40, -1.30, math.pi / 2)
    assert ("person", "pedestrian") in [(d.coco, d.source) for d in seen]
