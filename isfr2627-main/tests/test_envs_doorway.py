"""Two-room scenes for go-to among obstacles (P1.3d)."""

import math

import numpy as np
import pytest

from isfr.envs.scenes import (
    DIVIDER_LENGTH,
    DOOR_OFFSET,
    DOOR_WIDTH,
    sample_doorway_layout,
)


def _pair(seed):
    a = sample_doorway_layout(np.random.default_rng(seed), plugged=False)
    b = sample_doorway_layout(np.random.default_rng(seed), plugged=True)
    return a, b


@pytest.mark.parametrize("seed", range(20))
def test_a_seed_gives_a_pair_that_differs_only_in_the_plug(seed):
    (open_, g1), (plugged, g2) = _pair(seed)
    assert g1 == g2
    assert open_.walls == plugged.walls
    assert plugged.clutter[:-1] == open_.clutter
    assert len(plugged.clutter) == len(open_.clutter) + 1
    assert open_.table is None and plugged.table is None


@pytest.mark.parametrize("seed", range(20))
def test_the_doorway_is_near_the_line_and_of_door_width(seed):
    (_, goal), (plugged, _) = _pair(seed)
    plug = plugged.clutter[-1]
    bearing = math.atan2(goal.y, goal.x)
    off_line = abs(-math.sin(bearing) * plug.x + math.cos(bearing) * plug.y)
    assert off_line <= DOOR_OFFSET + 1e-9
    a, b = plugged.walls
    width = math.hypot(a.x - b.x, a.y - b.y) - DIVIDER_LENGTH
    assert DOOR_WIDTH[0] - 1e-9 <= width <= DOOR_WIDTH[1] + 1e-9


@pytest.mark.parametrize("seed", range(20))
def test_the_pair_fits_the_mujoco_pool(seed):
    (_, _), (plugged, _) = _pair(seed)
    assert len(plugged.walls) == 2 and len(plugged.clutter) <= 3


def test_poses_ok_is_asked_about_the_plugged_layout():
    seen = []

    def ok(layout, start, goal):
        seen.append(len(layout.clutter))
        return True

    open_, _ = sample_doorway_layout(np.random.default_rng(0), False, ok)
    assert seen == [len(open_.clutter) + 1]


def test_the_backend_draws_a_matched_pair():
    from isfr.envs.goto_mujoco import GoToMujocoBackend

    goals, layouts = [], []
    for family in ("doorway", "doorway-plugged"):
        b = GoToMujocoBackend(family, seed=3, randomise=False, pose_source="true")
        goals.append(b.new_episode())
        layouts.append(b._layout)
    assert goals[0] == goals[1]
    assert layouts[0].walls == layouts[1].walls
