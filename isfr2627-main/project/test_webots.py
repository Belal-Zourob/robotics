"""Our two repairs around `go-to`, against the course's fake bridge."""

import itertools
import math

import numpy as np
import pytest
from rdflib import URIRef

from isfr.envs.base import LIDAR_OFFSET, N_BEAMS, Pose
from isfr.envs.goto import GENERAL, GOAL_CLIP, arrived, relative_goal
from isfr.envs.local import DEFAULT_LIMITS, Limits, velocity_to_action
from isfr.knowledge.topology import Hint, compose, route
from isfr.planning.plans import Step
from isfr.skills.base import Outcome, Skill, Termination
from isfr.testing import headless_robot
from project import skills, webots
from project.knowledge import APARTMENT, load_knowledge
from project.skills import WebotsSkills


class Policy:
    """Drives straight at the goal, but stands still in the first `lazy` tries."""

    def __init__(self, lazy: int = 0) -> None:
        self.lazy, self.skill = lazy, None

    def predict(self, obs, deterministic=True):
        awake = self.skill.tries > self.lazy
        x = float(obs[N_BEAMS]) * GOAL_CLIP if awake else 0.0
        return velocity_to_action(min(max(0.8 * x, 0.0), 0.2), 0.0), None


def run(goal, policy, retreat, limits=DEFAULT_LIMITS):
    """The verdict, the furthest the robot went back, and where it ended."""
    with headless_robot(lidar_resolution=667) as (_, robot):
        xs = []
        drive = robot.drive
        robot.drive = lambda v, w: (xs.append(robot.pose()["x"]), drive(v, w))
        skill = policy.skill = webots.LeaveAndGoTo(
            robot, goal, policy, retreat=retreat, limits=limits, camera=False
        )
        verdict = skill.run_to_completion(max_ticks=2000)
        return verdict, min(xs), robot.pose()["x"]


def test_it_goes_back_first_and_still_reaches_the_same_goal():
    verdict, back, end = run(Pose(0.2, 0.0, 0.0), Policy(), retreat=True)
    assert verdict.outcome is Outcome.SUCCESS
    assert back == pytest.approx(-webots.RETREAT, abs=0.1)
    assert end == pytest.approx(0.2, abs=0.11)


def test_without_furniture_it_does_not_go_back():
    verdict, back, _ = run(Pose(0.3, 0.0, 0.0), Policy(), retreat=False)
    assert verdict.outcome is Outcome.SUCCESS and back > -0.01


@pytest.mark.parametrize(("lazy", "reason"), [(2, ""), (3, "edge blocked")])
def test_a_stalled_edge_gets_three_tries_before_it_counts_as_blocked(
    lazy, reason, monkeypatch
):
    monkeypatch.setattr(webots, "way_around", lambda goal, points: None)
    limits = Limits(window=2.0, grace=1.0)
    verdict, back, _ = run(Pose(0.8, 0.0, 0.0), Policy(lazy), False, limits)
    assert verdict.reason == reason
    assert back < -0.7  # twice 0.4 m back


def test_a_new_try_drives_the_free_way_itself_when_the_policy_stalls():
    limits = Limits(window=2.0, grace=1.0)
    verdict, _, end = run(Pose(0.8, 0.0, 0.0), Policy(99), False, limits)
    assert verdict.outcome is Outcome.SUCCESS and end == pytest.approx(0.8, abs=0.11)


class Legs:
    """Stands in for the robot and its `go-to`: each leg jumps to its goal, `miss`
    beside it, unless the leg's number is in `fail`."""

    def __init__(self, miss=(0.0, 0.0, 0.0), fail=()) -> None:
        self.miss, self.fail, self.here = Pose(*miss), fail, Pose(3.0, 1.0, 0.7)
        self.legs, self.looks = [], []

    def pose(self) -> dict:
        return {"x": self.here.x, "y": self.here.y, "yaw": self.here.yaw}

    def time(self) -> float:
        return float(len(self.legs))

    def go_to(self, goal, retreat, look, passing, straight, rough) -> Skill:
        self.looks.append(look)
        self.legs.append((retreat, passing, straight))
        works = len(self.legs) not in self.fail
        if works:
            self.here = self.here.compose(goal).compose(self.miss)
        verdict = Termination.succeeded() if works else Termination.failed("stuck")
        return Done(verdict)


class Done(Skill):
    def __init__(self, verdict) -> None:
        self.verdict = verdict

    def reset(self) -> None: ...

    def can_start(self, state) -> bool:
        return True

    def is_done(self, state):
        return self.verdict

    def step(self, obs) -> None: ...

    def wait(self) -> None: ...

    def sense(self) -> dict:
        return {}


def drive(monkeypatch, legs, source, target):
    monkeypatch.setattr(skills, "load_policy", lambda: None)
    monkeypatch.setattr(
        webots, "LeaveAndGoTo", lambda robot, goal, policy, **k: legs.go_to(goal, **k)
    )
    kg = load_knowledge()
    start = Hint(legs.here.x, legs.here.y, legs.here.yaw)
    places = tuple(URIRef(APARTMENT + n) for n in (source, target))
    skill = WebotsSkills(legs, kg).make_skill(Step("navigate-to", places))
    verdict = skill.run_to_completion(max_ticks=100)
    end = start
    for edge in route(load_knowledge(), *places):
        end = compose(end, edge.hint)
    return skill, verdict, math.hypot(legs.here.x - end.x, legs.here.y - end.y)


def test_small_errors_do_not_add_up(monkeypatch):
    legs = Legs(miss=(0.06, 0.05, 0.15))
    _, verdict, off = drive(monkeypatch, legs, "sofa2_place", "worktop_place")
    assert verdict.outcome is Outcome.SUCCESS
    assert off == pytest.approx(math.hypot(0.06, 0.05), abs=1e-6)  # one miss, not six


def test_it_drives_from_opening_to_opening_and_straight_through_the_door(monkeypatch):
    legs = Legs()
    skill, _, _ = drive(monkeypatch, legs, "sofa2_place", "worktop_place")
    reached = [str(place).split("#")[1] for place, *_ in skill.arrivals]
    assert reached == ["corridor_opening", "kitchen_door", "worktop_place"]
    # corridor opening, in front of the door, behind the door, worktop
    assert [retreat for retreat, _, _ in legs.legs] == [True, False, False, False]
    assert legs.looks == [True, False, False, True]  # leaving, and arriving
    assert [straight for _, _, straight in legs.legs] == [False, False, True, False]


def test_it_does_not_go_back_again_after_looking_for_a_drink(monkeypatch):
    legs = Legs()
    drive(monkeypatch, legs, "sofa2_place", "worktop_place")
    place = Hint(legs.here.x, legs.here.y, legs.here.yaw)
    legs.here = legs.here.compose(Pose(-webots.LOOK_BACK, 0.0, 0.0))
    monkeypatch.setattr(
        webots, "LeaveAndGoTo", lambda robot, goal, policy, **k: legs.go_to(goal, **k)
    )
    first = len(legs.legs)
    places = [URIRef(APARTMENT + n) for n in ("worktop_place", "dining_table_place")]
    maker = WebotsSkills(legs, load_knowledge())
    maker.stood[places[0]] = place
    maker.make_skill(Step("navigate-to", tuple(places))).run_to_completion(
        max_ticks=100
    )
    assert legs.legs[first][0] is False


def test_without_a_direct_way_it_goes_place_by_place_and_blocks_nothing(monkeypatch):
    legs = Legs(fail={2})
    skill, verdict, off = drive(monkeypatch, legs, "sofa2_place", "worktop_place")
    reached = [str(place).split("#")[1] for place, *_ in skill.arrivals]
    assert verdict.outcome is Outcome.SUCCESS and off < 1e-6
    assert reached[1] == "coffee_table_south" and skill.failures == []
    assert legs.legs[2][1] == webots.PASSED


def test_a_shut_door_is_the_only_edge_that_gets_blocked(monkeypatch):
    # Leg 2 lines up in front of the door, leg 3 goes through it.
    legs = Legs(fail={3})
    skill, verdict, _ = drive(monkeypatch, legs, "sofa2_place", "worktop_place")
    assert verdict.reason == "no route"
    assert [str(edge).split("#")[1] for edge, _ in skill.failures] == [
        "kitchen_door__coffee_table_place"
    ]
    assert str(skill.place).split("#")[1] == "coffee_table_place"


def test_the_next_route_starts_from_the_place_not_from_where_the_robot_parked(
    monkeypatch,
):
    legs = Legs(miss=(0.06, 0.05, 0.15))
    monkeypatch.setattr(skills, "load_policy", lambda: None)
    monkeypatch.setattr(
        webots, "LeaveAndGoTo", lambda robot, goal, policy, **k: legs.go_to(goal, **k)
    )
    kg = load_knowledge()
    maker = WebotsSkills(legs, kg)
    start = Hint(legs.here.x, legs.here.y, legs.here.yaw)
    there, back = (
        tuple(URIRef(APARTMENT + n) for n in pair)
        for pair in (
            ("corridor_opening", "worktop_place"),
            ("worktop_place", "corridor_opening"),
        )
    )
    for places in (there, back):
        skill = maker.make_skill(Step("navigate-to", places))
        assert skill.run_to_completion(max_ticks=100).outcome is Outcome.SUCCESS
    off = math.hypot(legs.here.x - start.x, legs.here.y - start.y)
    assert off == pytest.approx(math.hypot(0.06, 0.05), abs=0.02)


def test_an_edge_that_fails_too_is_blocked_and_gets_a_detour(monkeypatch):
    # Leg 1 is the direct way, leg 2 the edge to the sink, leg 3 the drive back.
    legs = Legs(fail={1, 2})
    skill, verdict, _ = drive(monkeypatch, legs, "kitchen_door", "worktop_place")
    reached = [str(place).split("#")[1] for place, *_ in skill.arrivals]
    assert verdict.outcome is Outcome.SUCCESS
    assert reached == ["round_table_place", "sink_place", "worktop_place"]
    assert [str(edge).split("#")[1] for edge, _ in skill.failures] == [
        "kitchen_door__sink_place"
    ]


@pytest.mark.parametrize("slide", [0.0, 0.04, -0.04])
@pytest.mark.parametrize(
    "goal", [(0.4, 0.2, 1.5), (-0.3, 0.1, -2.0), (0.05, -0.2, 3.0), (0.0, 0.07, -1.0)]
)
def test_parking_arrives_although_the_base_slides_while_it_turns(goal, slide):
    here, goal, parking = Pose(0.0, 0.0, 0.0), Pose(*goal), webots.Parking()
    for _ in range(250):  # 24 s
        rel = relative_goal(here, goal)
        if arrived(rel, 0.0, GENERAL):
            return
        v, w = parking.speeds(rel)
        here = here.compose(Pose((v + slide * abs(w)) * 0.096, 0.0, w * 0.096))
    pytest.fail(f"still at {rel}")


def test_the_door_brake_sees_what_is_ahead_but_not_the_posts():
    def scan(x, y):
        beams = [None] * 667
        angle = math.atan2(y, x - LIDAR_OFFSET[0])
        step = math.radians(240) / 666
        beams[round((angle + math.radians(120)) / step)] = math.hypot(
            x - LIDAR_OFFSET[0], y
        )
        return {
            "ranges": beams,
            "angle_min": -math.radians(120),
            "angle_max": math.radians(120),
            "angle_increment": step,
        }

    assert webots.something_ahead(scan(0.42, 0.1))
    assert not webots.something_ahead(scan(0.42, 0.45))
    assert not webots.something_ahead(scan(1.0, 0.0))
    assert not webots.something_ahead(scan(0.42, 0.1), distance=0.1)


def test_the_way_around_takes_the_free_side():
    goal = Pose(2.34, 0.0, 0.0)
    table = np.array([[x, y] for x in (0.74, 1.3, 1.94) for y in (0.15, 0.5, 0.95)])
    assert webots.way_around(goal, np.empty((0, 2))) == [(2.34, 0.0)]
    way = webots.way_around(goal, table)
    assert way[-1] == pytest.approx((2.34, 0.0)) and way[0][1] < 0  # table on the left
    for a, b in itertools.pairwise([(0.0, 0.0), *way]):
        assert webots._clearance(a, b, table) >= webots.TIGHT
    wall = np.array([[1.2, y] for y in np.arange(-3, 3, 0.1)])
    assert webots.way_around(goal, wall) == []


def test_between_a_chair_and_a_cabinet_it_takes_more_than_one_corner():
    """Beside the sofa: one point in between was not enough, so it hit the armchair."""
    chair = np.array([[x, y] for x in np.arange(0.4, 1.2, 0.1) for y in (0.1, 0.5)])
    cabinet = np.array([[1.1 + 0.1 * i, -1.05 - 0.04 * i] for i in range(9)])
    goal, seen = Pose(2.8, -1.8, 0.0), np.concatenate([chair, cabinet])
    way = webots.way_around(goal, seen)
    assert len(way) > 1
    for a, b in itertools.pairwise([(0.0, 0.0), *way]):
        assert webots._clearance(a, b, seen) >= webots.TIGHT - 0.02


def test_past_the_goal_it_backs_up_instead_of_turning_round():
    parking = webots.Parking()
    assert parking.speeds(Pose(0.3, 0.0, 0.0))[0] > 0
    v, w = parking.speeds(Pose(-0.1, 0.02, 0.0))
    assert v < 0 and abs(w) < 0.4


@pytest.mark.parametrize(
    ("ahead", "outcome"), [(0.15, Outcome.SUCCESS), (0.35, Outcome.FAILURE)]
)
def test_nearly_there_is_not_a_blocked_way(ahead, outcome, monkeypatch):
    """At the coffee table 15 cm off once ended in "no route", with the bottle in the
    hand."""
    monkeypatch.setattr(webots, "TRIES", 1)
    monkeypatch.setattr(webots, "PARK_SPEED", 0.0)  # it does not get any nearer
    limits = Limits(window=2.0, grace=1.0, settle=2.0)
    verdict, *_ = run(Pose(ahead, 0.0, 0.0), Policy(), False, limits)
    assert verdict.outcome is outcome


def test_a_slide_while_turning_at_furniture_does_not_start_over():
    rough, exact = webots.Parking(webots.ROUGHLY), webots.Parking()
    for parking in (rough, exact):
        parking.speeds(Pose(0.03, 0.0, 2.8))
        parking.speeds(Pose(0.12, 0.0, 1.5))
    assert rough.on_the_spot and not exact.on_the_spot
