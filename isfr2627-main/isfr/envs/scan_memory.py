"""Ten seconds of lidar scans, registered by odometry (P1.3d).

The lidar sees 240 degrees, so nothing behind the base is in the current scan.
While the base drives forward, that area was in front of the lidar a moment
ago. `free_points` answers, for each point, whether the newest stored scan that
covered it read beyond it. A point no stored scan covered is not free. Nothing
outlives the window, so this is not a map. A base crawling beside an obstacle
needs the ground it crossed several seconds ago to back out; with 3 s, R4 in
Webots stalled with every reverse tube unknown
(docs/specs/2026-10-09-p1.3d-scan-memory-window.md). A point no scan decides is
free within STOOD of a stored scan's pose, where the base itself stood: the lidar
never sees under the base (docs/specs/2026-10-09-p1.3d-start-stalls.md).
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

from isfr.envs.base import (
    LIDAR_OFFSET,
    SELF_HIT_RANGE,
    SELF_HIT_SECTOR,
    Pose,
    _ranges,
    _raw_ranges,
    _self_hits,
)
from isfr.envs.camera_memory import beam_ranges

WINDOW = 10.0
# Stored scans this far apart in time at least: about 40 in the window.
SPACING = 0.25
# BASE_RADIUS less the 2 cm Webots odometry stayed within in R4.
STOOD = 0.25
# A held hit the scan could read again leaves after this long.
HIT_WINDOW = 3.0
# A held hit whose own beam reads this much further, or inf, is gone: more than
# the lidar's 1 cm noise and a few steps of odometry drift.
SEEN_THROUGH = 0.05


class ScanMemory:
    """A beam that met the base itself saw nothing beyond it, so it decides no
    sample; Webots' beams beyond about 104 degrees do (DECISIONS.md, 2026-09-28)."""

    def __init__(self, window: float = WINDOW, spacing: float = SPACING) -> None:
        self.window = window
        self.spacing = spacing
        self._scans: deque = deque()

    def __len__(self) -> int:
        return len(self._scans)

    def reset(self) -> None:
        self._scans.clear()

    def add(self, scan: dict, pose: Pose, t: float) -> None:
        if self._scans and t - self._scans[-1][0] < self.spacing:
            return
        r = _raw_ranges(scan)
        r[_self_hits(scan, r)] = math.nan
        self._scans.append(
            (
                t,
                pose,
                scan["angle_min"],
                scan["angle_increment"],
                r,
                scan.get("range_min", 0.0),
            )
        )
        while t - self._scans[0][0] > self.window:
            self._scans.popleft()

    def free_points(self, points: np.ndarray, pose: Pose) -> np.ndarray:
        """`points` (n, 2) in the frame of the robot at `pose`."""
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        wx = pose.x + c * pts[:, 0] - s * pts[:, 1]
        wy = pose.y + s * pts[:, 0] + c * pts[:, 1]
        decided = np.zeros(len(pts), bool)
        free = np.zeros(len(pts), bool)
        for _, p, a0, inc, ranges, rmin in reversed(self._scans):
            pc, ps = math.cos(p.yaw), math.sin(p.yaw)
            dx, dy = wx - p.x, wy - p.y
            lx = pc * dx + ps * dy - LIDAR_OFFSET[0]
            ly = -ps * dx + pc * dy
            dist = np.hypot(lx, ly)
            k = np.round((np.arctan2(ly, lx) - a0) / inc).astype(int)
            seen = ranges[np.clip(k, 0, len(ranges) - 1)]
            cover = ~decided & (k >= 0) & (k < len(ranges)) & (dist >= rmin)
            cover &= ~np.isnan(seen)
            free[cover] = seen[cover] > dist[cover]
            decided |= cover
            if decided.all():
                return free
        poses = np.array([(s[1].x, s[1].y) for s in self._scans]).reshape(-1, 2)
        rest = np.flatnonzero(~decided)
        if len(rest) and len(poses):
            d = np.hypot(wx[rest, None] - poses[:, 0], wy[rest, None] - poses[:, 1])
            free[rest] = (d < STOOD).any(1)
        return free


class HitMemory:
    """The scan's returns as points, registered by odometry, for the beams that
    read inf. Webots' Lidar reads inf for a hit nearer than its minimum range,
    and the self-hit filter drops returns near the base beyond SELF_HIT_SECTOR,
    so an obstacle the base has come up to vanishes from the scan. A point
    leaves as soon as the scan could read it and its beam reads beyond it, inf
    included, since inf means nothing within the lidar's range. A beam that hits
    the base itself reads short and clears nothing, so this is judged before the
    self-hit filter turns such returns into inf. A point also leaves once it is older
    than `window` and the scan could read it, hidden behind a nearer return; or
    once it lies beyond `reach` of the lidar. One the scan cannot read stays,
    however long the base waits beside it."""

    def __init__(
        self, reach: float, window: float = HIT_WINDOW, spacing: float = SPACING
    ) -> None:
        self.reach = reach
        self.window = window
        self.spacing = spacing
        self.reset()

    def __len__(self) -> int:
        return len(self._points)

    def reset(self) -> None:
        self._points = np.empty((0, 2))
        self._t = np.empty(0)
        self._last = -math.inf

    def add(self, scan: dict, pose: Pose, t: float) -> None:
        r = _ranges(scan)
        if t - self._last >= self.spacing:
            self._last = t
            a = scan["angle_min"] + scan["angle_increment"] * np.arange(len(r))
            ok = r <= self.reach
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            x = LIDAR_OFFSET[0] + r[ok] * np.cos(a[ok])
            y = r[ok] * np.sin(a[ok])
            world = np.stack([pose.x + c * x - s * y, pose.y + s * x + c * y], 1)
            self._points = np.concatenate([self._points, world])
            self._t = np.concatenate([self._t, np.full(len(world), t)])
        lx, ly = self._local(pose)
        lx = lx - LIDAR_OFFSET[0]
        dist = np.hypot(lx, ly)
        angle = np.arctan2(ly, lx)
        half = scan["angle_max"] - scan["angle_min"]
        readable = (
            (np.abs(angle) <= half / 2)
            & (dist >= scan.get("range_min", 0.0))
            & ~((np.abs(angle) >= SELF_HIT_SECTOR) & (dist < SELF_HIT_RANGE))
        )
        seen = _raw_ranges(scan)
        k = np.round((angle - scan["angle_min"]) / scan["angle_increment"]).astype(int)
        beyond = seen[np.clip(k, 0, len(seen) - 1)] > dist + SEEN_THROUGH
        old = t - self._t > self.window
        keep = (dist <= self.reach) & ~(readable & (beyond | old))
        self._points, self._t = self._points[keep], self._t[keep]

    def _local(self, pose: Pose):
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        dx, dy = self._points[:, 0] - pose.x, self._points[:, 1] - pose.y
        return c * dx + s * dy, -s * dx + c * dy

    def points(self, pose: Pose) -> np.ndarray:
        """The held points, (n, 2), in the frame of the robot at `pose`."""
        return np.stack(self._local(pose), 1)

    def virtual_ranges(self, pose: Pose, geometry) -> np.ndarray:
        """One range per beam from the held points, as camera_memory gives them."""
        return beam_ranges(self.points(pose), geometry)
