"""navigate-to, the route skill of the D3 spec, section 3.2 (P1.6).

Every test drives the skill with run_to_completion and a scripted go-to
that moves a fake robot, so no simulator is needed.
"""

from __future__ import annotations

import math

import pytest
from rdflib import URIRef

from isfr.knowledge.topology import Hint, compose, edges
from isfr.skills.base import Termination
from isfr.skills.navigate_to import NavigateTo
from isfr.testing import SMALL, FakeGoTo, FakeRobot

T = lambda name: URIRef(SMALL + name)


@pytest.fixture
def drive(small_kg):
    def make(source, target, outcomes):
        robot, goals, waits = FakeRobot(), [], []
        left = iter(outcomes)

        def go_to(goal):
            goals.append(goal)
            return FakeGoTo(robot, goal, next(left), waits)

        skill = NavigateTo(robot, small_kg, T(source), T(target), go_to)
        verdict = skill.run_to_completion(max_ticks=100)
        return skill, verdict, goals, robot, waits

    return make


def _hint(kg, source, target) -> Hint:
    return next(
        e.hint for e in edges(kg) if e.source == T(source) and e.target == T(target)
    )


def test_a_route_is_driven_one_go_to_per_edge(drive, small_kg):
    skill, verdict, goals, _, waits = drive("kitchen_door", "sofa_place", [True, True])
    assert verdict.outcome.name == "SUCCESS"
    assert skill.place == T("sofa_place")
    assert goals == [
        _hint(small_kg, "kitchen_door", "lounge_door"),
        _hint(small_kg, "lounge_door", "sofa_place"),
    ]
    assert waits == goals


def test_a_route_of_no_edges_constructs_no_go_to(drive):
    skill, verdict, goals, _, _ = drive("sink_place", "sink_place", [])
    assert verdict.outcome.name == "SUCCESS"
    assert goals == []
    assert skill.place == T("sink_place")


def test_a_failed_edge_drives_back_blocks_it_and_reroutes(drive, small_kg):
    skill, verdict, goals, _, _ = drive(
        "kitchen_door", "sofa_place", [False, True, True, True]
    )
    assert verdict.outcome.name == "SUCCESS"
    assert small_kg.is_blocked(T("e2"))
    failed_at = Hint(goals[0].x / 2, goals[0].y / 2, 0.3)
    back = compose(failed_at, goals[1])
    assert math.hypot(back.x, back.y) < 1e-9 and abs(back.yaw) < 1e-9
    assert goals[2] == _hint(small_kg, "kitchen_door", "sink_place")
    assert skill.place == T("sofa_place")
    assert skill.failures == [(T("e2"), "edge blocked")]


def test_the_drive_back_returns_to_the_start_of_the_failed_edge(drive):
    _, verdict, _, robot, _ = drive(
        "kitchen_door", "sofa_place", [True, False] + [True] * 4
    )
    assert verdict.outcome.name == "SUCCESS"
    edge_start, after_back = robot.starts[1], robot.starts[3]
    assert math.hypot(edge_start.x, edge_start.y) > 0.1 and abs(edge_start.yaw) > 0.1
    assert abs(after_back.x - edge_start.x) < 1e-9
    assert abs(after_back.y - edge_start.y) < 1e-9
    assert abs(math.remainder(after_back.yaw - edge_start.yaw, math.tau)) < 1e-9


def test_no_route_fails_at_the_edges_source(drive, small_kg):
    skill, verdict, _, _, _ = drive(
        "kitchen_door", "sink_place", [False, True, False, True]
    )
    assert verdict == Termination.failed("no route")
    assert skill.place == T("kitchen_door")
    assert small_kg.is_blocked(T("e1")) and small_kg.is_blocked(T("e2"))
    assert skill.failures == [(T("e1"), "edge blocked"), (T("e2"), "edge blocked")]


def test_a_failed_return_is_lost(drive):
    skill, verdict, _, _, _ = drive("kitchen_door", "sofa_place", [False, False])
    assert verdict == Termination.failed("lost")
    assert skill.place is None
    assert skill.failures == [
        (T("e2"), "edge blocked"),
        (T("e2"), "return: edge blocked"),
    ]


def test_a_new_leg_is_not_stepped_with_the_old_legs_observation(drive):
    # FakeGoTo.step asserts that the observation it is given is its own.
    _, verdict, _, _, _ = drive("kitchen_door", "sofa_place", [False, True, True, True])
    assert verdict.outcome.name == "SUCCESS"


def test_stopping_mid_leg_terminates_the_leg_once(small_kg):
    robot, legs = FakeRobot(), []

    def go_to(goal):
        legs.append(FakeGoTo(robot, goal, True, []))
        return legs[-1]

    skill = NavigateTo(robot, small_kg, T("kitchen_door"), T("sofa_place"), go_to)
    skill.reset()
    assert skill.can_start(skill.sense())
    for _ in range(2):
        obs = skill.sense()
        assert not skill.is_done(obs)
        skill.step(obs)
        skill.wait()
    skill.on_terminate(Termination.RUNNING)
    assert [leg.terminations for leg in legs] == [["SUCCESS"], ["RUNNING"]]


def test_no_route_at_the_start_cannot_start(small_kg):
    for edge in ("e1", "e2", "hatch"):
        small_kg.block(T(edge))
    skill = NavigateTo(FakeRobot(), small_kg, T("kitchen_door"), T("sofa_place"), None)
    assert skill.run_to_completion() == Termination.failed(
        "initiation set not satisfied"
    )
