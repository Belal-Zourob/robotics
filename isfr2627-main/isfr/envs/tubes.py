"""Free-space motion tubes (Rodrigues, Tsiogkas, Huebel and Bruyninckx, ISRR 2022),
adapted to TIAGo's round base (P1.3d).

A tube is the area the base sweeps in T seconds at constant (v, w). Its boundary,
pushed out by D_AUG >= D_SAMPLE / 2, is sampled every D_SAMPLE metres and each
sample tied to the lidar beam that points at it, with the range the beam must
exceed. A tube is free when every one of its beams reads further than its sample:
no scan point is ever moved into a map frame. Any obstacle wider than D_SAMPLE
inside or across the tube is then seen (the paper's section 3.3).

Adaptations to the paper:
- The base is a disc of radius BASE_RADIUS + margin centred on the wheel axle, so
  the swept area is an annulus sector between |R| - rho and |R| + rho about the
  turning centre, closed by a half disc beyond the end pose. The paper's polygon
  templates use its four corner points instead.
- A sample outside the lidar's 240 degrees is hidden. A forward tube skips
  hidden samples within NEAR of the base's edge, where the base is now or was a
  moment ago. Every other hidden sample needs a ScanMemory to clear it, so a
  reversing tube is free only through the memory.
- A held camera point outside the 240 degrees vetoes a tube that brings the disc
  within rho + D_AUG of it, nearer than it is now. A swept disc, since camera
  points carry no rays and a tabletop edge could pass between hidden samples
  (docs/specs/2026-10-09-p1.3d-camera-behind.md).
- A sample within the 240 degrees is checked on its beam at any distance, also
  nearer than the minimum range, where the scan itself reads inf. The caller's
  ranges must cover that ring: isfr.envs.local fills such beams from the hits
  of the last few scans.
- The target is chosen over sequences: a forward tube, then from its end a
  SEQUEL tube, fixed in the base frame like the tubes. A second tube's samples
  the scan does not see do not count, since it only ranks the first
  (docs/specs/2026-10-09-p1.3d-tube-sequences.md).
- |w| T is capped at TURN_CAP so the swept area stays roughly star-shaped from the
  lidar, which the triangle argument of the paper's proposition 1 needs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from isfr.envs.base import LIDAR_OFFSET, Pose

BASE_RADIUS = 0.27
D_SAMPLE = 0.10  # the table's legs are 0.1 m square, the smallest obstacle
D_AUG = D_SAMPLE / 2
NEAR = 0.12
TURN_CAP = math.pi / 2
# (T in s, v in m/s). FORWARD is the paper's set plus the 0.5 s horizon the
# 2026-10-03 probe added; REVERSE reaches isfr.envs.goto.LINEAR's floor.
FORWARD = ((0.5, 0.1), (1.0, 0.2), (2.0, 0.3), (3.0, 0.4))
REVERSE = ((1.0, -0.1), (1.0, -0.2))
N_RATES = 17
# Only the longest tubes continue a sequence: short ones brought the target back
# onto the base in R4's replay.
SEQUEL = 3.0
MAX_RATE = 0.8


@dataclass(frozen=True)
class ScanGeometry:
    angle_min: float
    angle_increment: float
    n_beams: int

    @classmethod
    def of(cls, scan: dict) -> ScanGeometry:
        return cls(scan["angle_min"], scan["angle_increment"], len(scan["ranges"]))


@dataclass
class Tube:
    v: float
    w: float
    T: float
    beams: np.ndarray  # beam index per sample the scan sees
    need: np.ndarray  # range each of those beams must exceed, metres
    hidden: np.ndarray  # (n, 2) samples the scan cannot see, base frame
    path: np.ndarray  # (n, 2) axle positions after the start, D_SAMPLE apart

    def pose_at(self, t: float) -> tuple[float, float, float]:
        if abs(self.w) < 1e-9:
            return self.v * t, 0.0, 0.0
        psi = self.w * t
        R = self.v / self.w
        return R * math.sin(psi), R * (1.0 - math.cos(psi)), psi


def boundary(v: float, w: float, T: float, rho: float) -> np.ndarray:
    """The swept area's boundary pushed out by D_AUG, sampled every D_SAMPLE."""
    r = rho + D_AUG
    pts = []
    if abs(w) < 1e-9:
        L = v * T
        n = max(2, math.ceil(abs(L) / D_SAMPLE) + 1)
        x = np.linspace(0.0, L, n)
        pts += [np.stack([x, np.full(n, r)], 1), np.stack([x, np.full(n, -r)], 1)]
        ex, ey, eyaw = L, 0.0, 0.0
    else:
        R = v / w
        psi_end = w * T
        sR = math.copysign(1.0, R)
        # A point at distance rr from the turning centre (0, R), on the ray through
        # the base's centre, after the base has turned by psi.
        for rr in (abs(R) + r, abs(R) - r):
            if rr <= 0:
                continue
            n = max(2, math.ceil(abs(psi_end) * rr / D_SAMPLE) + 1)
            psi = np.linspace(0.0, psi_end, n)
            pts.append(np.stack([rr * sR * np.sin(psi), R - rr * sR * np.cos(psi)], 1))
        ex, ey, eyaw = R * math.sin(psi_end), R * (1.0 - math.cos(psi_end)), psi_end
    n = max(3, math.ceil(math.pi * r / D_SAMPLE) + 1)
    ahead = eyaw + (math.pi if v < 0 else 0.0)
    a = np.linspace(-math.pi / 2, math.pi / 2, n) + ahead
    pts.append(np.stack([ex + r * np.cos(a), ey + r * np.sin(a)], 1))
    return np.concatenate(pts)


def path(v: float, w: float, T: float) -> np.ndarray:
    t = np.linspace(0.0, T, max(1, math.ceil(abs(v) * T / D_SAMPLE)) + 1)[1:]
    if abs(w) < 1e-9:
        return np.stack([v * t, np.zeros_like(t)], 1)
    R = v / w
    return np.stack([R * np.sin(w * t), R * (1.0 - np.cos(w * t))], 1)


def _beam(p: np.ndarray, geometry: ScanGeometry) -> tuple[np.ndarray, np.ndarray]:
    """Per point (n, 2) in the base frame, its beam index and whether the scan
    sees it."""
    lx, ly = p[:, 0] - LIDAR_OFFSET[0], p[:, 1]
    k = np.round((np.arctan2(ly, lx) - geometry.angle_min) / geometry.angle_increment)
    k = k.astype(int)
    return k, (k >= 0) & (k < geometry.n_beams)


def make_tube(v: float, w: float, T: float, geometry: ScanGeometry, rho: float) -> Tube:
    p = boundary(v, w, T, rho)
    dist = np.hypot(p[:, 0] - LIDAR_OFFSET[0], p[:, 1])
    k, seen = _beam(p, geometry)
    hidden = ~seen
    if v > 0:
        hidden &= np.hypot(p[:, 0], p[:, 1]) > rho + D_AUG + NEAR
    return Tube(v, w, T, k[seen], dist[seen], p[hidden], path(v, w, T))


def _segments_ok(bad: np.ndarray, sizes) -> np.ndarray:
    """True per segment of `bad` with no True in it; empty segments are True."""
    ends = np.cumsum(sizes)
    c = np.concatenate([[0], np.cumsum(bad)])
    return c[ends] == c[ends - np.asarray(sizes)]


def _approached(poses: np.ndarray, points: np.ndarray, r: float) -> np.ndarray:
    """Per pose, whether the disc of radius r there holds a point it is nearer to
    than the current pose, the origin, is."""
    d = np.hypot(
        poses[:, None, 0] - points[None, :, 0], poses[:, None, 1] - points[None, :, 1]
    )
    return ((d < r) & (d < np.hypot(points[:, 0], points[:, 1]))).any(1)


class TubeSet:
    """The templates for one scan geometry, flattened for one vectorised check."""

    def __init__(self, scan: dict, margin: float = 0.0) -> None:
        self.geometry = ScanGeometry.of(scan)
        self.rho = BASE_RADIUS + margin
        self.tubes = []
        for T, v in FORWARD + REVERSE:
            wmax = min(MAX_RATE, TURN_CAP / T)
            for w in np.linspace(-wmax, wmax, N_RATES):
                self.tubes.append(make_tube(v, float(w), T, self.geometry, self.rho))
        self._beams = np.concatenate([t.beams for t in self.tubes])
        self._need = np.concatenate([t.need for t in self.tubes])
        self._sizes = np.array([len(t.beams) for t in self.tubes])
        self._hidden = np.array([len(t.hidden) > 0 for t in self.tubes])
        self.samples = int(self._sizes.sum())
        self.commands = np.array([(t.v, t.w) for t in self.tubes])
        self.ends = np.array([t.pose_at(t.T)[:2] for t in self.tubes])
        self.lengths = np.array([t.v * t.T for t in self.tubes])
        self.reach = (
            float(np.hypot(self.ends[:, 0], self.ends[:, 1]).max()) + self.rho + D_AUG
        )
        self._sequences()

    def _sequences(self) -> None:
        firsts = [i for i, t in enumerate(self.tubes) if t.v > 0]
        sequels = [j for j, t in enumerate(self.tubes) if t.v > 0 and t.T == SEQUEL]
        walls = {
            j: boundary(self.tubes[j].v, self.tubes[j].w, SEQUEL, self.rho)
            for j in sequels
        }
        first, second, beams, need, ends = [], [], [], [], []
        for i in firsts:
            at = Pose(*self.tubes[i].pose_at(self.tubes[i].T))
            c, s = np.cos(at.yaw), np.sin(at.yaw)
            for j in sequels:
                b = walls[j]
                p = np.stack(
                    [
                        at.x + c * b[:, 0] - s * b[:, 1],
                        at.y + s * b[:, 0] + c * b[:, 1],
                    ],
                    1,
                )
                k, seen = _beam(p, self.geometry)
                first.append(i)
                second.append(j)
                beams.append(k[seen])
                need.append(np.hypot(p[seen, 0] - LIDAR_OFFSET[0], p[seen, 1]))
                end = at.compose(Pose(*self.tubes[j].pose_at(SEQUEL)))
                ends.append((end.x, end.y))
        self.seq_first = np.array(first)
        self.seq_second = np.array(second)
        self.seq_ends = np.array(ends)
        self._seq_beams = np.concatenate(beams)
        self._seq_need = np.concatenate(need)
        self._seq_sizes = np.array([len(b) for b in beams])

    def sequences_free(self, ranges: np.ndarray, free: np.ndarray) -> np.ndarray:
        """One boolean per sequence: its first tube is in `free`, and every sample
        of its second that the scan sees reads beyond it in `ranges`."""
        ok = _segments_ok(~(ranges[self._seq_beams] > self._seq_need), self._seq_sizes)
        return ok & free[self.seq_first]

    def along(self, k: int, length: float) -> Pose:
        """The pose `length` metres along sequence `k`, in the base frame."""
        t1, t2 = self.tubes[self.seq_first[k]], self.tubes[self.seq_second[k]]
        first = abs(t1.v) * t1.T
        if length <= first:
            return Pose(*t1.pose_at(length / abs(t1.v)))
        rest = Pose(*t2.pose_at((length - first) / abs(t2.v)))
        return Pose(*t1.pose_at(t1.T)).compose(rest)

    def unseen(self, points: np.ndarray) -> np.ndarray:
        """The points (n, 2), base frame, outside the scan's view and within reach
        of the longest tube: those `free` and `check` take as `camera`."""
        p = np.asarray(points, dtype=float).reshape(-1, 2)
        _, seen = _beam(p, self.geometry)
        return p[~seen & (np.hypot(p[:, 0], p[:, 1]) <= self.reach)]

    def free(
        self, ranges: np.ndarray, memory=None, pose=None, camera=None
    ) -> np.ndarray:
        """ranges: raw, inf for no return. One boolean per tube. A tube with hidden
        samples is free only when `memory` clears them; `pose` is the robot's pose
        in the memory's frame. `camera`, from `unseen`, vetoes the tubes that
        approach its points."""
        ok = _segments_ok(~(ranges[self._beams] > self._need), self._sizes)
        cand = np.flatnonzero(ok & self._hidden)
        if len(cand):
            if memory is None:
                ok[cand] = False
            else:
                pts = np.concatenate([self.tubes[i].hidden for i in cand])
                sizes = [len(self.tubes[i].hidden) for i in cand]
                ok[cand] = _segments_ok(~memory.free_points(pts, pose), sizes)
        cand = np.flatnonzero(ok)
        if camera is not None and len(camera) and len(cand):
            poses = np.concatenate([self.tubes[i].path for i in cand])
            sizes = [len(self.tubes[i].path) for i in cand]
            ok[cand] = _segments_ok(_approached(poses, camera, self.rho + D_AUG), sizes)
        return ok

    def arc(self, v: float, w: float, T: float) -> Tube:
        return make_tube(v, w, T, self.geometry, self.rho)

    def check(
        self, tube: Tube, ranges: np.ndarray, memory=None, pose=None, camera=None
    ) -> bool:
        if not np.all(ranges[tube.beams] > tube.need):
            return False
        if len(tube.hidden) and not (
            memory is not None and memory.free_points(tube.hidden, pose).all()
        ):
            return False
        if camera is not None and len(camera):
            return not _approached(tube.path, camera, self.rho + D_AUG).any()
        return True
