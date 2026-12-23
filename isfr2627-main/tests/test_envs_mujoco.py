"""The kinematic MuJoCo world: collisions, lidar, and the scan convention
shared with the bridge (P1.3a, R3)."""

import math

import numpy as np
import pytest
from gymnasium.utils.env_checker import check_env

from isfr.envs.base import (
    CLEARANCE_CAP,
    Pose,
    TableBox,
    action_to_pose,
    resample_scan,
    sample_placement,
)
from isfr.envs.mujoco_env import (
    LIDAR_BEAMS,
    LIDAR_OFFSET,
    KinematicScene,
    MujocoBackend,
)
from isfr.envs.scenes import Box, Layout, sample_layout, table_boxes
from isfr.testing import headless_robot
from tests.env_fixtures import placement_env

EMPTY = Layout(table=None, walls=[], clutter=[], obj=None)


def test_table_boxes_follow_the_webots_table():
    top, *legs = table_boxes(TableBox(1.0, 0.0, 0.0, 0.8, 1.0, 0.74))
    assert (top.z, top.hz) == pytest.approx((0.715, 0.025))
    assert (top.hx, top.hy) == pytest.approx((0.4, 0.5))
    assert len(legs) == 4
    assert {(round(b.x, 3), round(b.y, 3)) for b in legs} == {
        (1.35, 0.45),
        (1.35, -0.45),
        (0.65, 0.45),
        (0.65, -0.45),
    }
    assert all(
        b.hz == pytest.approx(0.345) and b.z == pytest.approx(0.345) for b in legs
    )


def test_empty_scene_is_collision_free():
    scene = KinematicScene()
    scene.set_layout(EMPTY)
    scene.set_base(Pose(0.0, 0.0, 0.0))
    assert not scene.base_collides()


def test_a_resized_table_over_the_base_collides():
    scene = KinematicScene()
    scene.set_layout(
        Layout(
            table=TableBox(0.2, 0.0, 0.0, 0.6, 0.8, 0.74),
            walls=[],
            clutter=[],
            obj=None,
        )
    )
    scene.set_base(Pose(0.0, 0.0, 0.0))
    assert scene.base_collides()
    scene.set_base(Pose(-2.0, 0.0, 0.0))
    assert not scene.base_collides()


def test_clearance_is_capped_in_an_empty_scene():
    scene = KinematicScene()
    scene.set_layout(EMPTY)
    scene.set_base(Pose(0.0, 0.0, 0.0))
    assert scene.clearance() == CLEARANCE_CAP


def test_clearance_shrinks_by_the_distance_driven_towards_a_wall():
    scene = KinematicScene()
    scene.set_layout(
        Layout(
            table=None,
            walls=[Box(0.5, 0.0, 0.5, 0.0, 0.05, 2.0, 0.5)],
            clutter=[],
            obj=None,
        )
    )
    scene.set_base(Pose(0.0, 0.0, 0.0))
    far = scene.clearance()
    scene.set_base(Pose(0.1, 0.0, 0.0))
    near = scene.clearance()
    assert 0.1 < far < CLEARANCE_CAP
    assert far - near == pytest.approx(0.1, abs=1e-3)


def test_wall_one_metre_ahead_reads_one_metre_on_the_centre_beam():
    scene = KinematicScene()
    face = LIDAR_OFFSET[0] + 1.0
    scene.set_layout(
        Layout(
            table=None,
            walls=[Box(face + 0.05, 0.0, 0.5, 0.0, 0.05, 2.0, 0.5)],
            clutter=[],
            obj=None,
        )
    )
    scene.set_base(Pose(0.0, 0.0, 0.0))
    scan = scene.scan()
    assert len(scan["ranges"]) == LIDAR_BEAMS
    assert scan["ranges"][LIDAR_BEAMS // 2] == pytest.approx(1.0, abs=0.01)


def test_a_wall_turned_a_quarter_turn_reads_as_the_same_wall():
    # MuJoCo caches a world geom's rotation when it compiles with an
    # identity quaternion (geom_sameframe), so a yaw set afterwards is
    # ignored unless the scene clears that flag.
    scene = KinematicScene()
    face = LIDAR_OFFSET[0] + 1.0
    scene.set_layout(
        Layout(
            table=None,
            walls=[Box(face + 0.05, 0.0, 0.5, math.pi / 2, 2.0, 0.05, 0.5)],
            clutter=[],
            obj=None,
        )
    )
    scene.set_base(Pose(0.0, 0.0, 0.0))
    assert not scene.base_collides()
    assert scene.scan()["ranges"][LIDAR_BEAMS // 2] == pytest.approx(1.0, abs=0.01)


def test_scan_follows_the_base_pose():
    scene = KinematicScene()
    scene.set_layout(
        Layout(
            table=None,
            walls=[Box(3.0, 0.0, 0.5, 0.0, 0.05, 2.0, 0.5)],
            clutter=[],
            obj=None,
        )
    )
    scene.set_base(Pose(0.0, 0.0, math.pi))
    assert math.isinf(scene.scan()["ranges"][LIDAR_BEAMS // 2])


def test_scan_convention_matches_across_backends():
    angle = math.radians(50)
    scene = KinematicScene()
    centre = np.array(LIDAR_OFFSET[:2]) + 1.05 * np.array(
        [math.cos(angle), math.sin(angle)]
    )
    box = Box(centre[0], centre[1], 0.3, angle, 0.05, 0.05, 0.3)
    scene.set_layout(Layout(table=None, walls=[], clutter=[box], obj=None))
    scene.set_base(Pose(0.0, 0.0, 0.0))
    mujoco_bin = int(np.argmin(resample_scan(scene.scan())))

    with headless_robot(lidar_resolution=667) as (_, robot):
        scan = dict(robot.scan())
    i = round((angle - scan["angle_min"]) / scan["angle_increment"])
    ranges = [5.6] * len(scan["ranges"])
    ranges[i] = 1.0
    scan["ranges"] = ranges
    bridge_bin = int(np.argmin(resample_scan(scan)))

    assert mujoco_bin == bridge_bin == 45


def test_sampled_layouts_keep_the_can_on_the_table():
    rng = np.random.default_rng(0)
    for _ in range(200):
        layout, start = sample_layout(rng)
        t = layout.table
        c, s = math.cos(-t.yaw), math.sin(-t.yaw)
        dx, dy = layout.obj[0] - t.x, layout.obj[1] - t.y
        lx, ly = c * dx - s * dy, s * dx + c * dy
        assert abs(lx) <= t.length / 2 - 0.033 and abs(ly) <= t.width / 2 - 0.033
        assert layout.obj[2] == pytest.approx(t.height + 0.06)
        assert len(layout.walls) <= 2 and len(layout.clutter) <= 3
        assert (
            1.0
            <= math.hypot(start.x - t.x, start.y - t.y)
            <= 2.0 + math.hypot(0.6, 0.5)
        )


def test_backend_passes_the_gymnasium_checker():
    check_env(placement_env(MujocoBackend(seed=0)), skip_render_check=True)


def test_backend_scene_is_in_the_start_frame():
    backend = MujocoBackend(seed=1)
    info = backend.new_scene()
    start = backend.start
    world = start.apply(info.obj)
    assert world == pytest.approx(backend.layout.obj)


def test_verdict_reports_the_standoff_and_clearance():
    backend = MujocoBackend(seed=1)
    info = backend.new_scene()
    verdict = backend.execute(action_to_pose([1.0, 0.3, 0.0], info.obj))
    assert verdict.standoff == pytest.approx(1.2)
    assert 0.0 <= verdict.clearance <= CLEARANCE_CAP


def test_scenes_are_solvable():
    backend = MujocoBackend(seed=0)
    rng = np.random.default_rng(0)
    solved = 0
    for i in range(100):
        backend.seed(i)
        info = backend.new_scene()
        pose, _ = sample_placement(backend, info.obj, rng, n=64)
        solved += pose is not None
    assert solved >= 95
