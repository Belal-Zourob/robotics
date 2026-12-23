"""Free-space motion tubes (docs/specs/2026-10-04-p1.3d-go-to-obstacles.md)."""

import math

import numpy as np

from isfr.envs import tubes
from isfr.envs.base import Pose, _ranges
from tests.scan_fixtures import open_scan, wall_ahead


def test_reverse_tubes_are_not_free_without_memory():
    s = open_scan()
    ts = tubes.TubeSet(s)
    free = ts.free(_ranges(s))
    reverse = [i for i, t in enumerate(ts.tubes) if t.v < 0]
    assert reverse
    assert all(len(ts.tubes[i].hidden) for i in reverse)
    assert not free[reverse].any()


def test_forward_straight_tubes_are_free_in_open_space():
    s = open_scan()
    ts = tubes.TubeSet(s)
    free = ts.free(_ranges(s))
    straight = [i for i, t in enumerate(ts.tubes) if t.v > 0 and t.w == 0.0]
    assert straight and free[straight].all()


def test_a_wall_blocks_the_long_straight_tube_and_not_the_short_one():
    s = wall_ahead(0.8)
    ts = tubes.TubeSet(s)
    free = ts.free(_ranges(s))
    by = {(t.T, t.v): i for i, t in enumerate(ts.tubes) if t.w == 0.0}
    assert not free[by[(3.0, 0.4)]]
    assert free[by[(0.5, 0.1)]]


def test_reverse_end_cap_lies_behind_the_end_pose():
    p = tubes.boundary(-0.2, 0.0, 1.0, 0.27)
    assert p[:, 0].min() < -0.2 - 0.27


def test_check_agrees_with_the_templates_on_their_own_commands():
    s = wall_ahead(1.0)
    r = _ranges(s)
    ts = tubes.TubeSet(s)
    free = ts.free(r)
    for i, t in enumerate(ts.tubes):
        assert ts.check(ts.arc(t.v, t.w, t.T), r) == free[i]


class _AllFree:
    def free_points(self, points, pose):
        return np.ones(len(points), bool)


def _behind(ts, point):
    return ts.unseen(np.array([point]))


def test_unseen_keeps_points_outside_the_lidar_view_within_reach():
    ts = tubes.TubeSet(open_scan())
    kept = ts.unseen(np.array([[1.0, 0.0], [-0.4, 0.0], [-ts.reach - 0.1, 0.0]]))
    assert kept.tolist() == [[-0.4, 0.0]]


def test_a_held_camera_point_behind_the_base_vetoes_the_reverse_tubes():
    # docs/specs/2026-10-09-p1.3d-camera-behind.md, R2: the lidar cannot see a
    # tabletop behind the base, and the scan memory would clear the floor below it.
    s = open_scan()
    r, ts, pose = _ranges(s), tubes.TubeSet(s), Pose(0.0, 0.0, 0.0)
    camera = _behind(ts, (-0.4, 0.0))
    reverse = [i for i, t in enumerate(ts.tubes) if t.v < 0]
    assert ts.free(r, _AllFree(), pose)[reverse].all()
    assert not ts.free(r, _AllFree(), pose, camera)[reverse].any()
    for i in reverse:
        t = ts.arc(ts.tubes[i].v, ts.tubes[i].w, ts.tubes[i].T)
        assert ts.check(t, r, _AllFree(), pose)
        assert not ts.check(t, r, _AllFree(), pose, camera)


def test_a_held_point_just_behind_the_base_leaves_the_forward_tubes_free():
    # A contact needs an approach: a point the tube leaves vetoes nothing.
    s = open_scan()
    r, ts, pose = _ranges(s), tubes.TubeSet(s), Pose(0.0, 0.0, 0.0)
    camera = _behind(ts, (-0.29, 0.0))
    forward = [i for i, t in enumerate(ts.tubes) if t.v > 0]
    assert ts.free(r, _AllFree(), pose, camera)[forward].all()


def test_a_sequence_starts_forward_and_continues_on_a_3_s_tube():
    # docs/specs/2026-10-09-p1.3d-tube-sequences.md, section 4.
    ts = tubes.TubeSet(open_scan())
    first = {ts.tubes[i].v > 0 for i in ts.seq_first}
    second = {ts.tubes[j].T for j in ts.seq_second}
    assert first == {True} and second == {tubes.SEQUEL}


def test_every_sequence_puts_the_target_at_least_0_4_m_out():
    # R1: a target 5 to 9 cm away read to the policy as arrival in R4.
    ts = tubes.TubeSet(open_scan())
    d = [
        math.hypot(p.x, p.y)
        for p in (ts.along(k, 0.5) for k in range(len(ts.seq_first)))
    ]
    assert min(d) > 0.4


def test_a_sequence_ahead_of_a_wall_is_not_free():
    s = wall_ahead(1.0)
    ts = tubes.TubeSet(s)
    free = ts.sequences_free(_ranges(s), ts.free(_ranges(s)))
    straight = [
        k
        for k in range(len(free))
        if ts.tubes[ts.seq_first[k]].w == 0.0 and ts.tubes[ts.seq_second[k]].w == 0.0
    ]
    assert straight and not free[straight].any()


def _footprints(layout):
    from isfr.envs.scenes import table_boxes

    boxes = [*layout.clutter, *layout.walls]
    if layout.table is not None:
        boxes += table_boxes(layout.table)[1:]
    return boxes


def _distance(px, py, box):
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    dx, dy = px - box.x, py - box.y
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return np.hypot(
        np.maximum(np.abs(lx) - box.hx, 0), np.maximum(np.abs(ly) - box.hy, 0)
    )


def test_no_tube_marked_free_meets_an_obstacle():
    """R8: 150 open-set scenes, every free tube's base disc against every
    footprint at base height, at 2 cm along the tube."""
    from isfr.envs.goto_mujoco import GoToMujocoBackend

    b = GoToMujocoBackend("general", seed=0, randomise=False, pose_source="true")
    checked = 0
    for e in range(150):
        b.seed(20_000 + e)
        b.new_episode()
        scan = b.scan()
        ts = tubes.TubeSet(scan)
        free = ts.free(_ranges(scan))
        boxes = _footprints(b._layout)
        for t, ok in zip(ts.tubes, free):
            if not ok:
                continue
            checked += 1
            n = max(2, math.ceil(abs(t.v) * t.T / 0.02) + 1)
            path = np.array([t.pose_at(x)[:2] for x in np.linspace(0.0, t.T, n)])
            for box in boxes:
                assert _distance(path[:, 0], path[:, 1], box).min() >= tubes.BASE_RADIUS
    assert checked > 1000
