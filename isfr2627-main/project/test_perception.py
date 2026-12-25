"""Seeing a drink, without Webots and without YOLO's own file."""

import math

import numpy as np
import pytest
from rdflib import RDF

from isfr.envs import camera_memory as cam
from isfr.envs.base import Pose
from isfr.knowledge.ontology import ISFR
from isfr.knowledge.topology import Hint
from isfr.perception.detection import Detection
from isfr.perception.grounding import BELIEF_NS
from isfr.skills.base import Outcome
from project import webots
from project.execution import NOT_SEEN
from project.knowledge import APARTMENT, load_knowledge
from project.perception import (
    BESIDE,
    FOCAL,
    NECK,
    REST_PITCH,
    detections,
    from_place,
    position,
)

BOTTLE = BELIEF_NS["worktop_place-bottle-1"]
WORKTOP = next(iter(load_knowledge().belief.objects(BOTTLE, ISFR.objectAt)))


def picture(x, y, z, tilt, torso=0.15, radius=0.031):
    """The box and depth picture of a bottle at (x, y, z) in the base frame."""
    z -= torso - 0.15  # the camera goes up with the torso
    a = cam.TILT - tilt
    d = np.array(cam.CAMERA_POSITION)[[0, 2]] - NECK
    c, s = math.cos(a), math.sin(a)
    eye = NECK + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])
    down = REST_PITCH + tilt
    ahead, up = x - radius - eye[0], z - eye[1]
    distance = math.cos(down) * ahead - math.sin(down) * up
    v = 240 - FOCAL * (math.sin(down) * ahead + math.cos(down) * up) / distance
    side = cam.CAMERA_POSITION[1] - BESIDE - y
    u, half = 320 + FOCAL * side / distance, FOCAL * radius / distance
    box = (u - half, v - 0.7 * 160, u + half, v + 0.3 * 160)
    depth = np.full((480, 640), 3.0, dtype=np.float32)  # a wall behind it
    shift = BESIDE * FOCAL / distance
    rows = slice(max(int(box[1]), 0), int(box[3]))
    depth[rows, int(box[0] + shift) : int(box[2] + shift)] = distance
    return box, depth


@pytest.mark.parametrize("tilt", [0.2, 0.35, 0.5])
@pytest.mark.parametrize("torso", [0.15, 0.35])
@pytest.mark.parametrize("y", [-0.3, 0.0, 0.3])
def test_the_position_comes_out_right_at_every_tilt_and_height(tilt, torso, y):
    box, depth = picture(1.15, y, 0.95, tilt, torso)
    assert position(box, depth, tilt, torso) == pytest.approx((1.15, y, 0.95), abs=0.02)


def test_only_the_asked_kind_with_a_known_distance_counts():
    box, depth = picture(1.15, 0.0, 0.95, 0.35)
    found = [("airplane", 0.8, box), ("bottle", 0.9, box)]
    assert [d.coco for d in detections(found, depth, 0.35, 0.15, "bottle")] == [
        "bottle"
    ]
    nothing = np.full_like(depth, np.inf)
    assert detections(found, nothing, 0.35, 0.15, "bottle") == []


def test_a_position_is_kept_relative_to_the_place():
    place = Pose(2.0, 1.0, math.pi / 2)
    robot = Pose(2.0, 0.6, math.pi / 2)  # 40 cm back
    seen = from_place(place, robot, Detection("bottle", 0.9, 1.15, 0.1))
    assert (seen.x, seen.y) == pytest.approx((0.75, 0.1))


class Eyes:
    """A robot that stands still and sees the same picture again and again."""

    def __init__(self, depth) -> None:
        self.t, self.frame, self.x = 0.0, depth, 0.0
        self.at = {
            "head_1_joint_sensor": 0.0,
            "head_2_joint_sensor": 0.0,
            "torso_lift_joint_sensor": 0.15,
        }

    def pose(self):
        return {"x": self.x, "y": 0.0, "yaw": 0.0}

    def time(self):
        return self.t

    def set_joints(self, positions):
        self.at.update({name + "_sensor": at for name, at in positions.items()})

    def joints(self):
        return {"positions": self.at}

    def drive(self, v, w):
        self.x += v * 0.1

    def wait_for_sample(self):
        self.t += 0.1

    def camera(self):
        return np.zeros((480, 640, 4), dtype=np.uint8)

    def depth(self):
        return self.frame


def look(found, depth):
    kg = load_knowledge()
    skill = webots.LookFor(
        Eyes(depth), kg, BOTTLE, WORKTOP, Hint(0.0, 0.0, 0.0), lambda picture: found
    )
    return kg, skill.run_to_completion(max_ticks=skill.max_ticks)


def test_a_drink_it_sees_is_the_one_it_knew_and_gets_the_measured_position():
    box, depth = picture(1.15, 0.2, 0.95, webots.LOOKS[0], webots.LOOK_FROM)
    kg, verdict = look([("bottle", 0.9, box)], depth)
    bottles = [
        b
        for b in kg.belief.subjects(ISFR.objectAt, WORKTOP)
        if (b, RDF.type, ISFR.Bottle) in kg.belief
    ]
    assert verdict.outcome is Outcome.SUCCESS and bottles == [BOTTLE]
    x = float(kg.belief.value(kg.belief.value(BOTTLE, ISFR.pose), ISFR.x))
    assert x == pytest.approx(1.15 - webots.LOOK_BACK, abs=0.04)


def test_a_bottle_that_seems_to_have_moved_corrects_the_robot_not_the_bottle():
    kg, (box, depth) = (
        load_knowledge(),
        picture(1.15, 0.2, 0.95, webots.LOOKS[0], webots.LOOK_FROM),
    )
    pose = kg.belief.value(BOTTLE, ISFR.pose)
    x = float(kg.belief.value(pose, ISFR.x))
    y = float(kg.belief.value(pose, ISFR.y))
    # The robot thinks the place lies 40 cm to the side of where it really is.
    ahead = 1.15 - x  # so far from the place that it need not drive back first
    stood = {WORKTOP: Hint(ahead, 0.2 - y - 0.4, 0.0)}
    found = [("bottle", 0.9, box)]
    skill = webots.LookFor(
        Eyes(depth), kg, BOTTLE, WORKTOP, stood[WORKTOP], lambda picture: found, stood
    )
    assert skill.run_to_completion(max_ticks=600).outcome is Outcome.SUCCESS
    assert stood[WORKTOP].x == pytest.approx(ahead, abs=0.05)
    assert stood[WORKTOP].y == pytest.approx(0.2 - y, abs=0.05)


def test_the_head_turns_to_where_the_drink_should_be():
    """After backing up askew the bottle stood outside the picture."""
    kg, eyes = load_knowledge(), Eyes(np.full((480, 640), 3.0, dtype=np.float32))
    aside = Hint(0.0, 0.0, 0.6)
    skill = webots.LookFor(eyes, kg, BOTTLE, WORKTOP, aside, lambda picture: [])
    skill.run_to_completion(max_ticks=skill.max_ticks)
    assert eyes.at["head_1_joint_sensor"] > webots.PAN_FROM


def test_a_drink_that_is_gone_is_reported_after_every_look():
    _, verdict = look([], np.full((480, 640), 3.0, dtype=np.float32))
    assert verdict.reason == NOT_SEEN


def test_the_places_the_names_come_from_exist():
    assert str(WORKTOP) == APARTMENT + "worktop_place"


@pytest.mark.parametrize(
    ("y", "outcome"), [(0.2, Outcome.SUCCESS), (0.65, Outcome.FAILURE)]
)
def test_a_doubtful_bottle_counts_only_where_one_is_expected(y, outcome):
    """On the dining table YOLO gave a bottle in plain sight 0.47."""
    box, depth = picture(1.15, y, 0.95, webots.LOOKS[0], webots.LOOK_FROM)
    _, verdict = look([("bottle", 0.3, box)], depth)
    assert verdict.outcome is outcome
