"""The arm: finding a way, choosing a spot, and noticing an empty hand."""

import itertools
import math

import numpy as np
import pytest

from isfr.envs.base import Pose
from project import hand, webots
from project.arm import BODY_RADIUS, CARRY, HOLD_AT, TUCKED, Arm, blocks
from project.hand import (
    Seen,
    free_spots,
    level,
    move,
    stands,
    steps,
    underneath,
    without_bottle,
)
from project.perception import surface

TOP = 0.55


def table(x=(0.45, 1.25), y=(-0.6, 0.6), top=TOP, grain=0.02):
    """A table top as the depth camera sees it."""
    xs, ys = np.arange(*x, grain), np.arange(*y, grain)
    grid = np.stack(np.meshgrid(xs, ys), axis=-1).reshape(-1, 2)
    return np.column_stack([grid, np.full(len(grid), top)])


def bottle(x, y, top=TOP):
    angles = np.linspace(0, 2 * math.pi, 12)
    ring = np.stack([x + 0.03 * np.cos(angles), y + 0.03 * np.sin(angles)], axis=1)
    return np.concatenate(
        [
            np.column_stack([ring, np.full(12, z)])
            for z in top + np.arange(0.04, 0.2, 0.02)
        ]
    )


def test_the_folded_arm_is_free_with_and_without_a_bottle():
    assert Arm().free(TUCKED)
    assert Arm(holding=True).free(CARRY)


def test_a_bottle_would_stick_into_the_chest_without_turning_the_wrist():
    assert not Arm(holding=True).free(TUCKED)


def test_the_hand_gets_where_it_should_and_stays_level():
    arm, goal = Arm(), np.array([0.75, 0.1, 0.9])
    q = arm.solve(goal, level(goal))
    assert np.linalg.norm(arm.tool_at(q) - goal) < 0.015


def test_a_way_around_touches_nothing_on_the_way():
    arm = Arm(table())
    hold = np.array([0.75, 0.2, TOP + 0.22])
    ends = (arm.solve(hold, level(hold)) for _ in range(12))
    q = next(q for q in ends if q is not None and arm.free(q))
    way = arm.around(TUCKED, q)
    assert way is not None
    for a, b in itertools.pairwise(way):
        for part in np.linspace(0, 1, 15):
            assert arm.free(a + part * (b - a))


def test_what_the_camera_saw_is_in_the_way():
    arm = Arm()
    hold = np.array([0.75, 0.0, 0.9])
    q = arm.solve(hold, level(hold))
    assert arm.free(q)
    wall = np.array([[0.7, y, z] for y in (-0.03, 0, 0.03) for z in (0.87, 0.9)])
    assert not Arm(wall).free(q)


def test_a_bottle_that_stands_is_told_from_one_that_fell():
    """The detector missed two out of three bottles that stood there."""
    up = bottle(0.8, 0.0)
    fallen = up.copy()
    fallen[:, 2] = TOP + 0.06
    fallen[:, 1] = up[:, 2] - TOP - 0.1
    assert stands(np.concatenate([table(), up]), (0.8, 0.01), TOP)
    assert not stands(np.concatenate([table(), fallen]), (0.8, 0.0), TOP)
    assert not stands(np.concatenate([table(), bottle(0.65, -0.16)]), (0.8, 0.0), TOP)


def test_the_space_below_a_table_top_is_not_free():
    """The arm once swung the bottle against the coffee table from below."""
    top = table()
    q = Arm().solve([0.75, 0.0, 0.3], np.array([1.0, 0.0, 0.0]))
    assert Arm().free(q)
    assert not Arm(boxes=underneath(top, TOP)).free(q)


def test_points_become_blocks_once():
    assert len(blocks(np.tile([[0.5, 0.0, 0.5]], (100, 1)))) == 1


def test_a_free_spot_is_on_the_table_and_away_from_things():
    points = np.concatenate([table(), bottle(0.8, 0.0)])
    spots = free_spots(points, TOP)
    assert spots
    for x, y in spots:
        assert math.hypot(x - 0.8, y) > 0.1
        assert 0.5 < x < 1.2 and abs(y) < 0.55


def test_a_full_table_has_no_free_spot():
    things = [
        bottle(x, y)
        for x in np.arange(0.5, 1.2, 0.1)
        for y in np.arange(-0.5, 0.6, 0.1)
    ]
    assert free_spots(np.concatenate([table(), *things]), TOP) == []


def test_the_height_of_the_table_is_measured():
    assert surface(table(), 0.75, 0.0, under=1.0) == pytest.approx(TOP, abs=0.01)


def test_the_bottle_stays_where_it_was_seen_when_the_robot_drives():
    seen = Seen(points=np.zeros((1, 3)), top=TOP, bottle=(1.0, 0.0))
    x, y, z = seen.bottle_from(Pose(0.4, 0.0, math.pi / 2))
    assert (x, y) == (pytest.approx(0.0, abs=1e-9), pytest.approx(-0.6))
    assert z == pytest.approx(TOP + HOLD_AT)


def test_moving_points_there_and_back():
    points, pose = bottle(0.8, 0.1), Pose(1.0, 2.0, 0.7)
    assert np.allclose(move(move(points, pose), pose.inverse()), points)


def test_the_bottle_is_not_in_its_own_way():
    points = np.concatenate([table(), bottle(0.8, 0.0)])
    left = without_bottle(points, (0.8, 0.0), TOP)
    assert len(left) == len(table())


def test_a_straight_line_has_short_steps_and_ends_right():
    line = steps(np.zeros(3), np.array([0.1, 0.0, 0.0]))
    assert np.allclose(line[-1], [0.1, 0, 0]) and len(line) >= 5
    assert BODY_RADIUS * 2 < 0.085  # it fits between the fingers at all


class Hand:
    def __init__(self, left, right):
        self.at = {
            "front left finger joint sensor": left,
            "front right finger sensor": right,
        }

    def gripper_limits(self):
        return 0.0, 0.8

    def joints(self):
        return {"positions": self.at}


@pytest.mark.parametrize(
    ("left", "right", "full"),
    [
        (0.26, 0.26, True),
        (0.39, 0.11, True),  # the bottle lies down and pushes one finger open
        (0.4, 0.4, False),  # nothing stopped them
        (0.8, 0.8, False),
        (-0.01, -0.01, False),
    ],
)
def test_both_fingers_tell_whether_the_hand_holds_something(left, right, full):
    assert webots.carrying(Hand(left, right)) is full


def test_the_torso_lifts_the_bottle_when_the_arm_cannot(monkeypatch):
    arm, hold = Arm(), np.array([0.85, 0.0, 0.98])
    now = arm.solve(hold, np.array([1.0, 0.0, 0.0]))
    now[0] = 0.17
    before = arm.tool_at(now)
    monkeypatch.setattr(arm, "straight", lambda *_: None)
    _, up = hand.lift(arm, now, hold)
    assert arm.tool_at(up) - before == pytest.approx([0, 0, hand.RAISE], abs=0.006)
    now[0] = arm.ik.hi[0] - 0.02  # no room left above
    assert hand.lift(arm, now, hold) is None


def test_the_hand_ends_where_it_was_sent():
    """5 mm too low, and a bottle turned upside down on the way."""
    arm, forward = Arm(), np.array([1.0, 0.0, 0.0])
    for z in (0.65, 0.83, 0.98):
        q = arm.solve([0.8, 0.0, z], forward)
        assert arm.tool_at(q) == pytest.approx([0.8, 0.0, z], abs=0.003)
