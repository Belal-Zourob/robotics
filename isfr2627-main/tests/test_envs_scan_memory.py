"""The lidar scan memory (docs/specs/2026-10-04-p1.3d-go-to-obstacles.md, 5.4)."""

import math

import numpy as np
import pytest

from isfr.envs import scan_memory, tubes
from isfr.envs.base import Pose
from tests.scan_fixtures import open_scan, wall_ahead


def test_a_point_driven_past_is_free():
    m = scan_memory.ScanMemory()
    m.add(open_scan(), Pose(0.0, 0.0, 0.0), 0.0)
    assert m.free_points(np.array([[-0.5, 0.0]]), Pose(1.0, 0.0, 0.0)).all()


def test_a_point_behind_a_seen_wall_is_not_free():
    m = scan_memory.ScanMemory()
    m.add(wall_ahead(1.0), Pose(0.0, 0.0, 0.0), 0.0)
    # Turned round: world (1.2, 0) lies 1.2 m behind the base.
    assert not m.free_points(np.array([[-1.2, 0.0]]), Pose(0.0, 0.0, math.pi)).any()


def test_a_point_no_scan_covered_is_not_free():
    m = scan_memory.ScanMemory()
    assert not m.free_points(np.array([[-0.5, 0.0]]), Pose(0.0, 0.0, 0.0)).any()


def test_ground_the_base_stood_on_is_free_where_no_scan_decides():
    # docs/specs/2026-10-09-p1.3d-start-stalls.md, R1: the lidar never sees under
    # the base, nor within its minimum range.
    m = scan_memory.ScanMemory()
    m.add(open_scan(), Pose(0.0, 0.0, 0.0), 0.0)
    here = Pose(0.0, 0.0, 0.0)
    assert m.free_points(np.array([[-0.2, 0.0]]), here).all()
    assert not m.free_points(np.array([[-0.3, 0.0]]), here).any()


def test_a_return_outweighs_the_ground_the_base_stood_on():
    # R2: world (1.2, 0) lies behind a wall the first scan saw, and 0.2 m behind
    # the pose of the second, which does not cover it.
    m = scan_memory.ScanMemory()
    m.add(wall_ahead(1.0), Pose(0.0, 0.0, 0.0), 0.0)
    m.add(open_scan(), Pose(1.4, 0.0, 0.0), 0.5)
    assert not m.free_points(np.array([[-0.2, 0.0]]), Pose(1.4, 0.0, 0.0)).any()


def _body_blocked() -> dict:
    # Webots' beams beyond SELF_HIT_SECTOR hit the base at about 0.25 m.
    from isfr.envs.base import SELF_HIT_SECTOR
    from tests.scan_fixtures import scan_of

    return scan_of(lambda a: 0.25 if abs(a) >= SELF_HIT_SECTOR else math.inf)


def test_a_beam_the_base_blocks_decides_nothing():
    # World (0.5, 0.5) lies 59 degrees left of the lidar at the origin and 112
    # degrees left of it 0.5 m on, where the base blocks the beam.
    point, there = np.array([[0.0, 0.5]]), Pose(0.5, 0.0, 0.0)
    m = scan_memory.ScanMemory()
    m.add(_body_blocked(), there, 0.5)
    assert not m.free_points(point, there).any()
    m = scan_memory.ScanMemory()
    m.add(open_scan(), Pose(0.0, 0.0, 0.0), 0.0)
    m.add(_body_blocked(), there, 0.5)
    assert m.free_points(point, there).all()


def test_a_scan_5_s_old_still_decides():
    # A base crawling beside an obstacle needs the ground it crossed seconds ago
    # (docs/specs/2026-10-09-p1.3d-scan-memory-window.md, R1).
    m = scan_memory.ScanMemory()
    m.add(open_scan(), Pose(0.0, 0.0, 0.0), 0.0)
    m.add(open_scan(), Pose(1.0, 0.0, 0.0), 5.0)
    assert m.free_points(np.array([[-0.5, 0.0]]), Pose(1.0, 0.0, 0.0)).all()


def test_memory_keeps_its_window_and_spacing():
    m = scan_memory.ScanMemory(window=3.0, spacing=0.25)
    m.add(open_scan(), Pose(0.0, 0.0, 0.0), 0.0)
    m.add(open_scan(), Pose(0.0, 0.0, 0.0), 0.1)
    assert len(m) == 1
    m.add(open_scan(), Pose(0.0, 0.0, 0.0), 3.5)
    assert len(m) == 1


def _hit_memory():
    return scan_memory.HitMemory(reach=1.5, window=3.0, spacing=0.25)


def test_a_hit_the_scan_can_no_longer_read_is_kept():
    # A wall 0.66 m ahead; the base then drives to 0.16 m from it, nearer than
    # the lidar's minimum range, and waits there past the window.
    m = _hit_memory()
    m.add(wall_ahead(0.66), Pose(-0.3, 0.0, 0.0), 0.0)
    m.add(open_scan(), Pose(0.0, 0.0, 0.0), 10.0)
    geometry = tubes.ScanGeometry.of(open_scan())
    r = m.virtual_ranges(Pose(0.0, 0.0, 0.0), geometry)
    assert r[geometry.n_beams // 2] == pytest.approx(0.36 - 0.202, abs=0.01)


@pytest.mark.parametrize("beyond", [wall_ahead(1.5), open_scan()])
def test_a_hit_its_ray_reads_past_leaves_at_once(beyond):
    # A lone spurious return, then the same rays read further, or nothing
    # within the lidar's range.
    m = _hit_memory()
    m.add(wall_ahead(1.0), Pose(0.0, 0.0, 0.0), 0.0)
    m.add(beyond, Pose(0.0, 0.0, 0.0), 0.1)
    assert not len(m)


def test_a_beam_the_base_blocks_does_not_clear_a_hit():
    # Webots' beams beyond SELF_HIT_SECTOR hit the base at about 0.25 m, which
    # the self-hit filter reads as inf; a wall beside the base stays held.
    from isfr.envs.base import SELF_HIT_SECTOR
    from tests.scan_fixtures import scan_of

    def side_wall(a):
        return 0.6 / abs(math.sin(a)) if abs(math.sin(a)) > 0.5 else math.inf

    def body(a):
        return 0.25 if abs(a) >= SELF_HIT_SECTOR else side_wall(a)

    m = _hit_memory()
    origin = Pose(0.0, 0.0, 0.0)
    m.add(scan_of(side_wall), origin, 0.0)
    behind = m.points(origin)[:, 0] < -0.1
    assert behind.any()
    m.add(scan_of(body), origin, 0.1)
    assert (m.points(origin)[:, 0] < -0.1).sum() == behind.sum()


def test_a_hit_hidden_behind_a_nearer_return_leaves_after_the_window():
    m = _hit_memory()
    origin = Pose(0.0, 0.0, 0.0)
    m.add(wall_ahead(1.0), origin, 0.0)
    m.add(wall_ahead(0.6), origin, 2.0)
    assert (m.points(origin)[:, 0] > 0.9).any()
    m.add(wall_ahead(0.6), origin, 3.5)
    assert not (m.points(origin)[:, 0] > 0.9).any()


def test_a_hit_beyond_reach_is_not_kept():
    m = _hit_memory()
    m.add(wall_ahead(2.0), Pose(0.0, 0.0, 0.0), 0.0)
    assert not len(m)
