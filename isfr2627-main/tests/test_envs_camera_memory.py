"""The head camera's points and memory (docs/specs/2026-10-05-p1.3d-head-camera.md)."""

import math
from types import SimpleNamespace

import numpy as np

from isfr.envs import camera_memory as cm
from isfr.envs.base import LIDAR_OFFSET, Pose

FOV = 4.18879
BEAMS = 667
GEOMETRY = SimpleNamespace(
    angle_min=-FOV / 2, angle_increment=FOV / (BEAMS - 1), n_beams=BEAMS
)


def beam(bearing: float) -> int:
    return round((bearing - GEOMETRY.angle_min) / GEOMETRY.angle_increment)


# --- depth to points


def test_sample_takes_the_grid_from_a_full_frame():
    frame = np.arange(480 * 640, dtype=np.float32).reshape(480, 640)
    grid = cm.sample(frame)
    assert grid.shape == (cm.ROWS, cm.COLS)
    assert grid[0, 0] == frame[10, 10] and grid[-1, -1] == frame[470, 630]


def test_out_of_range_depths_are_dropped():
    for d in (0.5, 8.5, math.inf):
        grid = np.full((cm.ROWS, cm.COLS), d)
        assert len(cm.depth_to_points(grid, band=(-9.0, 9.0))) == 0


def test_points_outside_the_band_are_dropped():
    grid = np.full((cm.ROWS, cm.COLS), 2.0)
    every = cm.depth_to_points(grid, band=(-9.0, 9.0))
    kept = cm.depth_to_points(grid)
    assert len(kept) < len(every)
    assert np.all((kept[:, 2] >= cm.BAND[0]) & (kept[:, 2] <= cm.BAND[1]))


def test_image_right_is_the_robots_right_and_image_top_is_higher():
    grid = np.full((cm.ROWS, cm.COLS), 1.5)
    p = cm.depth_to_points(grid, band=(-9.0, 9.0)).reshape(cm.ROWS, cm.COLS, 3)
    y = p[12, :, 1] - cm.CAMERA_POSITION[1]
    assert y[-1] < 0 < y[0]
    assert np.allclose(y, -y[::-1])
    assert p[0, 16, 2] > p[-1, 16, 2]


def test_the_axis_ray_lies_ahead_and_below_the_lens():
    grid = np.full((cm.ROWS, cm.COLS), 1.0)
    p = cm.depth_to_points(grid, band=(-9.0, 9.0)).reshape(cm.ROWS, cm.COLS, 3)
    mid = p[11:13, 15:17].reshape(-1, 3).mean(0)
    c, s = math.cos(cm.CAMERA_PITCH), math.sin(cm.CAMERA_PITCH)
    expected = np.array(cm.CAMERA_POSITION) + [c, 0.0, -s]
    assert np.allclose(mid, expected, atol=0.01)


# --- camera memory


def test_a_point_ahead_is_read_on_the_forward_beam_from_a_later_pose():
    m = cm.CameraMemory()
    m.add(np.array([[1.0, 0.0, 0.75]]), Pose(0.0, 0.0, 0.0), 0.0)
    r = m.virtual_ranges(Pose(0.5, 0.0, 0.0), GEOMETRY)
    assert math.isclose(r[beam(0.0)], 0.5 - LIDAR_OFFSET[0], abs_tol=1e-9)


def test_a_turned_robot_reads_the_point_on_its_side():
    m = cm.CameraMemory()
    m.add(np.array([[1.0, 0.0, 0.75]]), Pose(0.0, 0.0, 0.0), 0.0)
    r = m.virtual_ranges(Pose(0.0, 0.0, math.pi / 2), GEOMETRY)
    lx, ly = -LIDAR_OFFSET[0], -1.0
    assert math.isclose(r[beam(math.atan2(ly, lx))], math.hypot(lx, ly), abs_tol=1e-9)


def test_a_point_covers_the_beams_within_splat():
    m = cm.CameraMemory()
    m.add(np.array([[1.0 + LIDAR_OFFSET[0], 0.0, 0.75]]), Pose(0.0, 0.0, 0.0), 0.0)
    r = m.virtual_ranges(Pose(0.0, 0.0, 0.0), GEOMETRY)
    half = math.asin(cm.SPLAT / 1.0)
    assert math.isclose(r[beam(0.9 * half)], 1.0) and math.isclose(
        r[beam(-0.9 * half)], 1.0
    )
    assert math.isinf(r[beam(1.2 * half)]) and math.isinf(r[beam(-1.2 * half)])


def test_points_behind_the_lidar_are_dropped():
    m = cm.CameraMemory()
    m.add(np.array([[-1.0, 0.0, 0.75]]), Pose(0.0, 0.0, 0.0), 0.0)
    assert np.all(np.isinf(m.virtual_ranges(Pose(0.0, 0.0, 0.0), GEOMETRY)))


def test_frames_expire_after_the_window():
    m = cm.CameraMemory()
    m.add(np.array([[1.0, 0.0, 0.75]]), Pose(0.0, 0.0, 0.0), 0.0)
    m.add(np.empty((0, 3)), Pose(0.0, 0.0, 0.0), cm.WINDOW + 0.5)
    assert len(m) == 1
    assert np.all(np.isinf(m.virtual_ranges(Pose(0.0, 0.0, 0.0), GEOMETRY)))


def test_a_frame_15_s_old_is_still_held():
    # In S1 the base backed into tabletops it had seen 11 to 16 s before
    # (DECISIONS.md, 2026-10-09, "the ground the base stood on, measured").
    m = cm.CameraMemory()
    m.add(np.array([[1.0, 0.0, 0.75]]), Pose(0.0, 0.0, 0.0), 0.0)
    m.add(np.empty((0, 3)), Pose(0.0, 0.0, 0.0), 15.0)
    assert len(m.points(Pose(0.0, 0.0, 0.0))) == 1


def test_the_latest_frame_counts_between_stored_frames():
    m = cm.CameraMemory()
    m.add(np.empty((0, 3)), Pose(0.0, 0.0, 0.0), 0.0)
    m.add(np.array([[1.0, 0.0, 0.75]]), Pose(0.0, 0.0, 0.0), 0.1)
    assert len(m) == 1
    assert np.isfinite(m.virtual_ranges(Pose(0.0, 0.0, 0.0), GEOMETRY)[beam(0.0)])


def test_reset_empties_the_memory():
    m = cm.CameraMemory()
    m.add(np.array([[1.0, 0.0, 0.75]]), Pose(0.0, 0.0, 0.0), 0.0)
    m.reset()
    assert len(m) == 0
    assert np.all(np.isinf(m.virtual_ranges(Pose(0.0, 0.0, 0.0), GEOMETRY)))
