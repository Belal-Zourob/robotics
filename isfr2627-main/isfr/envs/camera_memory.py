"""The head depth camera as obstacle points for the tubes (P1.3d).

docs/specs/2026-10-05-p1.3d-head-camera.md. A depth frame becomes points in the
base frame. The memory keeps them 20 s by odometry and each step bins
them onto the lidar's beams as the nearest range, for the tubes to read beside
the scan. The camera adds obstacles and never clears them: its 60 degree view
and 0.6 m minimum range leave most of the base's surroundings unseen, the
tabletop the arm is about to touch among them.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

from isfr.envs.base import LIDAR_OFFSET, Pose

# Orbbec Astra, Astra.proto (R2025a).
HFOV = 1.04
WIDTH, HEIGHT = 640, 480
RANGE = (0.6, 8.0)
COLS, ROWS = 32, 24
# head_2_joint is commanded to -TILT. The depth sensor in the base frame and its
# pitch below horizontal, measured in Webots on 2026-10-09 with the arm and torso
# at TUCK, the base's rest pitch included; the MuJoCo model's head_camera is
# placed to match, which tests/instructor/test_camera_probe.py checks.
TILT = 0.6
CAMERA_POSITION = (0.287, 0.044, 1.129)
CAMERA_PITCH = 0.621
# isfr_bridge publishes depth at the first 32 ms tick 100 ms after the last
# frame, so every fourth tick.
FRAME_PERIOD = 0.128
# Above the floor and the tucked arm's highest point, 0.26 m, and above a 0.30 m box,
# which the lidar sees whole: held, its top's points made it 5 to 8 cm wider and
# blocked R4 in Webots (DECISIONS.md, 2026-10-09).
BAND = (0.35, 1.00)
# Half the tubes' sample spacing: points up to 10 cm apart cover every beam
# between them, so a tube sample never falls between two points unseen.
SPLAT = 0.05
# Twice the scan memory's: in S1 the base backed into tabletops it had last seen
# 11 to 16 s before (DECISIONS.md, 2026-10-09).
WINDOW = 20.0
SPACING = 0.25

_TAN = math.tan(HFOV / 2)
TAN_X = ((np.arange(COLS) + 0.5) / COLS * 2 - 1) * _TAN
TAN_Y = ((np.arange(ROWS) + 0.5) / ROWS * 2 - 1) * _TAN * HEIGHT / WIDTH


def sample(depth: np.ndarray) -> np.ndarray:
    """The ROWS x COLS grid of a full frame, at the pixels the grid's rays pass."""
    h, w = depth.shape
    r = ((np.arange(ROWS) + 0.5) * h / ROWS).astype(int)
    c = ((np.arange(COLS) + 0.5) * w / COLS).astype(int)
    return np.asarray(depth)[np.ix_(r, c)]


def optical_rays() -> np.ndarray:
    """One ray per grid cell, row-major: x right, y down, z along the axis, z = 1."""
    gx, gy = np.meshgrid(TAN_X, TAN_Y)
    return np.stack([gx.ravel(), gy.ravel(), np.ones(gx.size)], 1)


def depth_to_points(depth: np.ndarray, band: tuple[float, float] = BAND) -> np.ndarray:
    """`depth`: ROWS x COLS planar depth in metres, infinity for no return, as
    Webots' RangeFinder writes it. The points within `band` of height, in the
    base frame: x ahead, y left, z up."""
    d = np.asarray(depth, dtype=float).ravel()
    ok = np.isfinite(d) & (d >= RANGE[0]) & (d <= RANGE[1])
    p = optical_rays()[ok] * d[ok, None]
    c, s = math.cos(CAMERA_PITCH), math.sin(CAMERA_PITCH)
    pts = np.stack(
        [c * p[:, 2] - s * p[:, 1], -p[:, 0], -s * p[:, 2] - c * p[:, 1]], 1
    ) + np.asarray(CAMERA_POSITION)
    return pts[(pts[:, 2] >= band[0]) & (pts[:, 2] <= band[1])]


def beam_ranges(points: np.ndarray, geometry) -> np.ndarray:
    """One range per lidar beam: the nearest horizontal distance from the lidar's
    origin among `points` (n, 2), in the base frame, within SPLAT of the beam,
    or infinity where none falls. Points outside the scan's view drop out."""
    out = np.full(geometry.n_beams, np.inf)
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    if not len(p):
        return out
    lx = p[:, 0] - LIDAR_OFFSET[0]
    ly = p[:, 1]
    r = np.hypot(lx, ly)
    b = np.arctan2(ly, lx)
    half = np.arcsin(np.minimum(1.0, SPLAT / np.maximum(r, 1e-9)))
    a0, inc = geometry.angle_min, geometry.angle_increment
    lo = np.maximum(np.ceil((b - half - a0) / inc), 0).astype(int)
    hi = np.minimum(np.floor((b + half - a0) / inc), geometry.n_beams - 1).astype(int)
    n = hi - lo + 1
    keep = n > 0
    lo, n, r = lo[keep], n[keep], r[keep]
    if not len(n):
        return out
    start = np.repeat(np.cumsum(n) - n, n)
    idx = np.repeat(lo, n) + np.arange(n.sum()) - start
    np.minimum.at(out, idx, np.repeat(r, n))
    return out


class CameraMemory:
    def __init__(self, window: float = WINDOW, spacing: float = SPACING) -> None:
        self.window = window
        self.spacing = spacing
        self._frames: deque = deque()
        self._latest: np.ndarray | None = None

    def __len__(self) -> int:
        return len(self._frames)

    def reset(self) -> None:
        self._frames.clear()
        self._latest = None

    def add(self, points: np.ndarray, pose: Pose, t: float) -> None:
        """`points` in the frame of the robot at `pose`; only x and y are kept."""
        p = np.asarray(points, dtype=float).reshape(-1, np.shape(points)[-1])[:, :2]
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        world = np.stack(
            [pose.x + c * p[:, 0] - s * p[:, 1], pose.y + s * p[:, 0] + c * p[:, 1]], 1
        )
        # The newest frame always counts, while only frames SPACING apart are kept.
        self._latest = world
        if self._frames and t - self._frames[-1][0] < self.spacing:
            return
        self._frames.append((t, world))
        while t - self._frames[0][0] > self.window:
            self._frames.popleft()

    def points(self, pose: Pose) -> np.ndarray:
        """The held points, (n, 2), in the frame of the robot at `pose`."""
        parts = [f[1] for f in self._frames]
        if self._latest is not None and not (parts and parts[-1] is self._latest):
            parts.append(self._latest)
        if not parts:
            return np.empty((0, 2))
        w = np.concatenate(parts)
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        dx, dy = w[:, 0] - pose.x, w[:, 1] - pose.y
        return np.stack([c * dx + s * dy, -s * dx + c * dy], 1)

    def virtual_ranges(self, pose: Pose, geometry) -> np.ndarray:
        return beam_ranges(self.points(pose), geometry)
