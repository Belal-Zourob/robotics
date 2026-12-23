"""Fit a table's pose to its legs in a lidar scan (P1.3c).

The lidar sits 9 cm above the floor, so it sees a table's four legs and
not its top. A leg is a small, isolated cluster of returns. Matching the
clusters to the legs of a table of known size, seeded by where the table
was last believed to be, gives the table's pose in the robot frame. D3
anchors places to what the robot perceives; this is that idea at the
lowest level, for the one landmark W3 needs.

The same function runs on a MuJoCo ray cast and on the Webots scan, so a
policy trained on fitted goals meets the fit's own errors in training.
Imports numpy only.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from isfr.envs.base import LIDAR_OFFSET, Pose, TableBox, _ranges, wrap
from isfr.envs.scenes import TABLE_FOOT

# Consecutive returns further apart than this start a new cluster.
CLUSTER_GAP = 0.05
# A cluster wider than this is a wall, a box or the robot's own body.
LEG_MAX_EXTENT = 0.2
# The visible faces' centroid lies in front of the leg's centre by about
# this much, along the line of sight. Calibrated in MuJoCo (DECISIONS.md).
LEG_DEPTH = 0.04
# A candidate further than this from a predicted leg is not that leg.
MATCH_GATE = 0.3
# A leg closer than this to the lidar is cut short by its 0.2 m minimum
# range, and its centroid is biased enough to fail the residual check.
LEG_MIN_RANGE = 0.3
# Returns within WALL_TOLERANCE of a line, in runs that add up to at least
# WALL_MIN_LENGTH, are a wall and are removed before clustering. The line is
# found over the whole scan, since legs in front of a wall cut it into
# pieces, some short enough to pass for a leg. Runs further apart than
# WALL_BRIDGE along the line are not the same wall.
WALL_TOLERANCE = 0.02
WALL_MIN_LENGTH = 0.4
WALL_BRIDGE = 0.3
WALL_LINES = 3
RANSAC_TRIES = 60
MIN_LEGS = 2
ITERATIONS = 3


@dataclass(frozen=True)
class TableFit:
    """The table's centre and heading in the robot frame, how many legs the
    fit used, and the root-mean-square distance of those legs to the fitted
    model, in metres."""

    pose: Pose
    legs: int
    residual: float


def scan_points(scan: dict) -> list[np.ndarray]:
    """Returns in the robot frame, split into clusters of consecutive beams.
    A beam with no return also ends a cluster."""
    r = _ranges(scan)
    angles = scan["angle_min"] + scan["angle_increment"] * np.arange(len(r))
    idx = np.nonzero(np.isfinite(r))[0]
    if len(idx) == 0:
        return []
    pts = np.stack(
        [
            LIDAR_OFFSET[0] + r[idx] * np.cos(angles[idx]),
            LIDAR_OFFSET[1] + r[idx] * np.sin(angles[idx]),
        ],
        axis=1,
    )
    breaks = (np.diff(idx) > 1) | (
        np.linalg.norm(np.diff(pts, axis=0), axis=1) > CLUSTER_GAP
    )
    return np.split(pts, np.nonzero(breaks)[0] + 1)


def _extent(points: np.ndarray) -> float:
    return 2.0 * float(np.max(np.linalg.norm(points - points.mean(axis=0), axis=1)))


def _split(points: np.ndarray) -> list[np.ndarray]:
    """Consecutive points, split where two neighbours are CLUSTER_GAP apart."""
    if len(points) == 0:
        return []
    gaps = np.linalg.norm(np.diff(points, axis=0), axis=1) > CLUSTER_GAP
    return np.split(points, np.nonzero(gaps)[0] + 1)


def _wall(
    points: np.ndarray, idx: np.ndarray, i: int, j: int
) -> tuple[np.ndarray, float]:
    """The indices among `idx` on the line through points i and j, in the
    stretch of it with the most visible length, and that length."""
    direction = points[j] - points[i]
    norm = float(np.linalg.norm(direction))
    if norm < 1e-6:
        return idx[:0], 0.0
    direction = direction / norm
    normal = np.array([-direction[1], direction[0]])
    inliers = idx[np.abs((points[idx] - points[i]) @ normal) < WALL_TOLERANCE]
    t = (points[inliers] - points[i]) @ direction
    order = np.argsort(t)
    inliers, t = inliers[order], t[order]
    stretches = np.split(np.arange(len(t)), np.nonzero(np.diff(t) > WALL_BRIDGE)[0] + 1)
    best = max(stretches, key=lambda k: _visible(t[k]))
    return inliers[best], _visible(t[best])


def _visible(t: np.ndarray) -> float:
    """Total length of the runs in sorted positions `t` along a line."""
    if len(t) == 0:
        return 0.0
    runs = np.split(t, np.nonzero(np.diff(t) > CLUSTER_GAP)[0] + 1)
    return float(sum(r[-1] - r[0] for r in runs))


def _wall_points(points: np.ndarray) -> np.ndarray:
    """A mask of the returns on up to WALL_LINES walls. Each line is seeded by
    two nearby returns; the search is seeded, so repeatable."""
    rng = np.random.default_rng(0)
    on_wall = np.zeros(len(points), dtype=bool)
    for _ in range(WALL_LINES):
        idx = np.nonzero(~on_wall)[0]
        if len(idx) < 2:
            break
        best, length = None, 0.0
        for _ in range(RANSAC_TRIES):
            a = int(rng.integers(len(idx)))
            b = min(len(idx) - 1, a + int(rng.integers(2, 10)))
            if a == b:
                continue
            wall, seen = _wall(points, idx, idx[a], idx[b])
            if seen > length:
                best, length = wall, seen
        if best is None or length < WALL_MIN_LENGTH:
            break
        on_wall[best] = True
    return on_wall


def leg_candidates(scan: dict) -> np.ndarray:
    """Estimated centres of leg-sized clusters, robot frame, shape (n, 2)."""
    centres = []
    lidar = np.array(LIDAR_OFFSET[:2])
    clusters = scan_points(scan)
    if not clusters:
        return np.zeros((0, 2))
    on_wall = np.split(
        _wall_points(np.concatenate(clusters)),
        np.cumsum([len(c) for c in clusters])[:-1],
    )
    for c, wall in zip(clusters, on_wall, strict=True):
        for piece in _split(c[~wall]):
            if len(piece) < 2 or _extent(piece) > LEG_MAX_EXTENT:
                continue
            centroid = piece.mean(axis=0)
            sight = centroid - lidar
            if np.linalg.norm(sight) < LEG_MIN_RANGE:
                continue
            centres.append(centroid + LEG_DEPTH * sight / np.linalg.norm(sight))
    return np.array(centres).reshape(-1, 2)


def model_legs(length: float, width: float) -> np.ndarray:
    """Leg centres in the table's own frame, shape (4, 2)."""
    ox = length / 2 - TABLE_FOOT / 2
    oy = width / 2 - TABLE_FOOT / 2
    return np.array([(ox, oy), (ox, -oy), (-ox, oy), (-ox, -oy)])


def _rigid_fit(model: np.ndarray, seen: np.ndarray) -> Pose:
    """The pose mapping `model` points onto `seen` points, least squares."""
    mc, sc = model.mean(axis=0), seen.mean(axis=0)
    m, s = model - mc, seen - sc
    yaw = math.atan2(
        float(np.sum(m[:, 0] * s[:, 1] - m[:, 1] * s[:, 0])),
        float(np.sum(m[:, 0] * s[:, 0] + m[:, 1] * s[:, 1])),
    )
    c, sn = math.cos(yaw), math.sin(yaw)
    t = sc - np.array([c * mc[0] - sn * mc[1], sn * mc[0] + c * mc[1]])
    return Pose(float(t[0]), float(t[1]), wrap(yaw))


def fit_table(scan: dict, prior: Pose, length: float, width: float) -> TableFit | None:
    """The table's pose in the robot frame, from the legs in `scan`, starting
    from `prior`. None when fewer than MIN_LEGS legs match."""
    candidates = leg_candidates(scan)
    if len(candidates) < MIN_LEGS:
        return None
    model = model_legs(length, width)
    pose = prior
    fit = None
    for _ in range(ITERATIONS):
        predicted = np.array([pose.apply(p)[:2] for p in model])
        pairs = []
        used = set()
        d = np.linalg.norm(predicted[:, None, :] - candidates[None, :, :], axis=2)
        for flat in np.argsort(d, axis=None):
            i, j = np.unravel_index(flat, d.shape)
            if d[i, j] > MATCH_GATE:
                break
            if i in {p[0] for p in pairs} or j in used:
                continue
            pairs.append((int(i), int(j)))
            used.add(int(j))
        if len(pairs) < MIN_LEGS:
            return fit
        m = model[[i for i, _ in pairs]]
        s = candidates[[j for _, j in pairs]]
        pose = _rigid_fit(m, s)
        err = np.array([pose.apply(p)[:2] for p in m]) - s
        fit = TableFit(
            pose, len(pairs), float(np.sqrt(np.mean(np.sum(err**2, axis=1))))
        )
    return fit


def table_pose(table: TableBox) -> Pose:
    return Pose(table.x, table.y, table.yaw)


# A fit whose legs sit further than this from the fitted model, root mean
# square, is rejected: it matched a spurious cluster (DECISIONS.md).
MAX_RESIDUAL = 0.02


class TableGoal:
    """A goal held relative to a table, re-anchored whenever the table is
    fitted in a scan and carried by odometry in between.

    `table` is the table's pose in the odometry frame as far as it is known
    at the start, from the world file or the knowledge graph. `local` is the
    goal in the table's own frame."""

    def __init__(self, table: TableBox, local: Pose) -> None:
        self.length, self.width = table.length, table.width
        self.table = table_pose(table)
        self.local = local
        self.fits = 0

    @classmethod
    def from_goal(cls, table: TableBox, goal: Pose) -> TableGoal:
        """For a goal given in the same frame as the table."""
        return cls(table, table_pose(table).inverse().compose(goal))

    def update(self, scan: dict, pose: Pose) -> Pose:
        """The goal in the odometry frame, given a scan taken at `pose`."""
        prior = pose.inverse().compose(self.table)
        fit = fit_table(scan, prior, self.length, self.width)
        if fit is not None and fit.residual <= MAX_RESIDUAL:
            self.table = pose.compose(fit.pose)
            self.fits += 1
        return self.table.compose(self.local)
