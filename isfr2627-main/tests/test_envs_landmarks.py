"""The table-leg fit on MuJoCo ray casts (P1.3c)."""

import math

import numpy as np
import pytest

from isfr.envs.base import LIDAR_OFFSET, Pose, TableBox
from isfr.envs.landmarks import LEG_MIN_RANGE, fit_table, leg_candidates, model_legs
from isfr.envs.scenes import WALL_HALF_HEIGHT, WALL_HALF_THICKNESS, Box, Layout

pytest.importorskip("mujoco")
from isfr.envs.mujoco_env import KinematicScene

TABLE = TableBox(1.6, 0.3, 0.4, 0.8, 0.6, 0.74)
TRUTH = Pose(TABLE.x, TABLE.y, TABLE.yaw)
ORIGIN = Pose(0.0, 0.0, 0.0)


def scan_of(layout, robot=ORIGIN):
    scene = KinematicScene()
    scene.set_layout(layout)
    scene.set_base(robot)
    return scene.scan()


def test_leg_candidates_find_a_lone_box_at_its_centre():
    box = Box(1.0, 0.5, 0.3, 0.0, 0.05, 0.05, 0.3)
    candidates = leg_candidates(scan_of(Layout(table=None, clutter=[box])))
    assert len(candidates) == 1
    assert math.dist(candidates[0], (1.0, 0.5)) < 0.01


def test_a_leg_inside_the_minimum_range_is_ignored():
    near = LIDAR_OFFSET[0] + LEG_MIN_RANGE - 0.05
    box = Box(near + 0.05, 0.0, 0.3, 0.0, 0.05, 0.05, 0.3)
    assert len(leg_candidates(scan_of(Layout(table=None, clutter=[box])))) == 0


def test_fit_recovers_the_table_from_a_displaced_prior():
    prior = Pose(TRUTH.x + 0.12, TRUTH.y - 0.08, TRUTH.yaw + math.radians(8))
    fit = fit_table(scan_of(Layout(TABLE)), prior, TABLE.length, TABLE.width)
    assert fit is not None and fit.legs >= 3
    assert math.hypot(fit.pose.x - TRUTH.x, fit.pose.y - TRUTH.y) < 0.02
    assert abs(fit.pose.yaw - TRUTH.yaw) < math.radians(2)


def test_fit_holds_with_a_wall_behind_the_table():
    """Legs 1 cm from a wall join it in one cluster. Removing the wall's line
    recovers some of them, not all; the fit must hold on the others."""
    c, s = math.cos(TABLE.yaw), math.sin(TABLE.yaw)
    offset = TABLE.length / 2 + 0.01 + WALL_HALF_THICKNESS
    wall = Box(
        TABLE.x + c * offset,
        TABLE.y + s * offset,
        WALL_HALF_HEIGHT,
        TABLE.yaw,
        WALL_HALF_THICKNESS,
        1.0,
        WALL_HALF_HEIGHT,
    )
    scan = scan_of(Layout(TABLE, walls=[wall]))
    fit = fit_table(scan, TRUTH, TABLE.length, TABLE.width)
    assert fit is not None and fit.legs >= 2
    assert math.hypot(fit.pose.x - TRUTH.x, fit.pose.y - TRUTH.y) < 0.02
    assert abs(fit.pose.yaw - TRUTH.yaw) < math.radians(2)


def test_fit_is_none_with_the_table_behind_the_robot():
    robot = Pose(0.0, 0.0, math.pi)
    truth = robot.inverse().compose(TRUTH)
    assert (
        fit_table(scan_of(Layout(TABLE), robot), truth, TABLE.length, TABLE.width)
        is None
    )


def test_model_legs_sit_inside_the_corners():
    legs = model_legs(0.8, 0.6)
    assert np.allclose(np.abs(legs), [0.35, 0.25])


def test_table_goal_corrects_an_odometry_error():
    """The robot believes it is 12 cm and 6 degrees from where it is. Re-anchored
    to the table's legs, the goal it sees relative to itself is still right."""
    from isfr.envs.landmarks import TableGoal

    goal = Pose(1.0, -0.2, 0.3)
    at = Pose(0.1, 0.05, 0.1)
    believed = Pose(at.x + 0.12, at.y - 0.04, at.yaw + math.radians(6))
    tracker = TableGoal.from_goal(TABLE, goal)
    seen = tracker.update(scan_of(Layout(TABLE), at), believed)
    assert tracker.fits == 1
    rel_seen = believed.inverse().compose(seen)
    rel_true = at.inverse().compose(goal)
    assert math.hypot(rel_seen.x - rel_true.x, rel_seen.y - rel_true.y) < 0.02
    assert abs(rel_seen.yaw - rel_true.yaw) < math.radians(2)


def test_table_goal_carries_the_goal_when_the_table_is_out_of_view():
    from isfr.envs.landmarks import TableGoal

    goal = Pose(1.0, -0.2, 0.3)
    tracker = TableGoal.from_goal(TABLE, goal)
    away = Pose(0.0, 0.0, math.pi)
    seen = tracker.update(scan_of(Layout(TABLE), away), away)
    assert tracker.fits == 0
    assert (seen.x, seen.y, seen.yaw) == pytest.approx((goal.x, goal.y, goal.yaw))


def test_docking_env_with_landmark_goals_sees_the_goal_closely():
    from isfr.envs.goto import PLACEMENT, GoToEnv
    from isfr.envs.goto_mujoco import GoToMujocoBackend

    env = GoToEnv(
        GoToMujocoBackend("docking", seed=4),
        lambda t: 0.0,
        PLACEMENT,
        landmark_goals=True,
    )
    env.reset(seed=4)
    errors = []
    for _ in range(30):
        _, _, terminated, truncated, info = env.step([0.2, 0.3])
        errors.append(info["goal_error"])
        if terminated or truncated:
            break
    assert env._tracker is not None and env._tracker.fits > 0
    assert np.median(errors) < 0.05
