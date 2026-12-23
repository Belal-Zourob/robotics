"""One control step of go-to among obstacles (P1.3d).

Tubes choose a point LOOKAHEAD along the free path, a long tube or a two-tube
sequence, whose end lies nearest the goal; the policy drives to it, a shield
checks the command's arc while the goal is beyond HANDOVER, and a monitor judges
the edge. Simulator-free: the
MuJoCo benchmark and the Webots skill share it, as they share isfr.envs.goto.
Design: docs/specs/2026-10-04-p1.3d-go-to-obstacles.md, sections 5.2 to 5.5.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from isfr.envs import tubes as tubes_module
from isfr.envs.base import LIDAR_OFFSET, Pose, _ranges, wrap
from isfr.envs.camera_memory import CameraMemory, beam_ranges, depth_to_points
from isfr.envs.goto import (
    ANGULAR,
    GENERAL,
    LINEAR,
    Tolerance,
    action_to_velocity,
    arrived,
    observe,
    relative_goal,
)
from isfr.envs.scan_memory import HitMemory, ScanMemory

HANDOVER = 0.5
LOOKAHEAD = 0.5
SHIELD_HORIZON = 1.0
STILL = 1e-3
ARRIVED = "arrived"
# Beams that read inf take the nearest held hit (scan_memory.HitMemory). A hit
# further than this from the lidar cannot reach the ring the scan cannot read
# within the memory's window at the top speed.
HIT_REACH = 1.5
# A turn in place sweeps this circle about the axle: the tucked arm reaches
# 0.29 m, and the base's shell is not round, 0.23 m to 0.27 m.
SWEEP = 0.30
# With no tube free, the shield turns in place at this rate to bring the unseen
# side into the lidar's view (DECISIONS.md, 2026-10-05).
ESCAPE_RATE = 0.5
# Steps of pose kept to place a depth frame at the pose of its time: 0.77 s at
# the control period, against frames at most 0.128 s old.
POSE_HISTORY = 8


def velocity_to_action(v: float, w: float) -> np.ndarray:
    """The inverse of isfr.envs.goto.action_to_velocity."""
    a0 = 2.0 * (v - LINEAR[0]) / (LINEAR[1] - LINEAR[0]) - 1.0
    return np.clip(np.array([a0, w / ANGULAR]), -1.0, 1.0)


def choose(ts, ranges: np.ndarray, free: np.ndarray, goal: Pose) -> Pose | None:
    """The point LOOKAHEAD along the free path whose end lies nearest `goal`, both
    in the robot frame: a forward tube at least LOOKAHEAD long, or a two-tube
    sequence (docs/specs/2026-10-09-p1.3d-tube-sequences.md). None when no path
    is free."""
    single = np.flatnonzero(free & (ts.lengths >= LOOKAHEAD))
    seq = np.flatnonzero(ts.sequences_free(ranges, free))
    ends = np.concatenate([ts.ends[single], ts.seq_ends[seq]])
    if not len(ends):
        return None
    k = int(np.argmin(np.hypot(ends[:, 0] - goal.x, ends[:, 1] - goal.y)))
    if k < len(single):
        t = ts.tubes[single[k]]
        return Pose(*t.pose_at(LOOKAHEAD / t.v))
    return ts.along(seq[k - len(single)], LOOKAHEAD)


class Shield:
    def __init__(self, tubes, horizon: float = SHIELD_HORIZON) -> None:
        self.tubes = tubes
        self.horizon = horizon
        self.side = 0.0

    def filter(
        self, v, w, ranges, free, memory=None, pose=None, turn_clear=True, camera=None
    ):
        """(v, w, False) when the arc (v, w) sweeps over the horizon is free; else
        the free tube command nearest (v, w), scaled by the limits, and whether it
        differs from (v, w); else a turn in place to the side with the larger
        clearance in `ranges`, kept until a tube is free, and True. A turn in place
        passes only when `turn_clear`, the SWEEP circle about the axle being clear;
        otherwise the base stops."""
        if free.any():
            self.side = 0.0
        if abs(v) < STILL:
            if abs(w) < STILL or turn_clear:
                return v, w, False
            return 0.0, 0.0, True
        T = min(self.horizon, tubes_module.TURN_CAP / max(abs(w), 1e-9))
        if self.tubes.check(self.tubes.arc(v, w, T), ranges, memory, pose, camera):
            return v, w, False
        idx = np.flatnonzero(free)
        if not len(idx):
            if not turn_clear:
                return 0.0, 0.0, True
            if not self.side:
                half = len(ranges) // 2
                self.side = 1.0 if ranges[half:].min() >= ranges[:half].min() else -1.0
            return 0.0, self.side * ESCAPE_RATE, True
        c = self.tubes.commands[idx]
        cost = ((c[:, 0] - v) / (LINEAR[1] - LINEAR[0])) ** 2 + (
            (c[:, 1] - w) / ANGULAR
        ) ** 2
        best = c[np.argmin(cost)]
        # A reverse tube lasts 1.0 s, so at a longer horizon the arc can fail while
        # the tube of the same command is free; keeping it is not a substitution.
        return float(best[0]), float(best[1]), not np.allclose(best, (v, w))


@dataclass(frozen=True)
class Limits:
    """Section 5.5 of the spec: metres and seconds of simulation time. The
    progress window opens `grace` seconds after the first update, the first
    driving step: the policy turns in arcs, and the distance to the goal stays
    flat for the first few seconds. The timeout runs from the reset."""

    progress: float = 0.3
    window: float = 6.0
    no_tube: float = 2.0
    settle: float = 20.0
    timeout: float = 60.0
    grace: float = 5.0


DEFAULT_LIMITS = Limits()


class ProgressMonitor:
    def __init__(self, limits: Limits = DEFAULT_LIMITS) -> None:
        self.limits = limits
        self.reset(0.0)

    def reset(self, t: float) -> None:
        self._start = t
        self._first: float | None = None
        self._best = math.inf
        self._best_t = t
        self._no_tube_since: float | None = None
        self._near_since: float | None = None

    def update(self, t: float, distance: float, any_free: bool) -> str | None:
        lim = self.limits
        if self._first is None:
            self._first = t
        if distance > HANDOVER:
            self._near_since = None
            if t - self._first >= lim.grace:
                if distance <= self._best - lim.progress:
                    self._best, self._best_t = distance, t
                if t - self._best_t >= lim.window:
                    return "edge blocked"
            if any_free:
                self._no_tube_since = None
            else:
                if self._no_tube_since is None:
                    self._no_tube_since = t
                if t - self._no_tube_since >= lim.no_tube:
                    return "edge blocked"
        else:
            self._no_tube_since = None
            if self._near_since is None:
                self._near_since = t
            if t - self._near_since >= lim.settle:
                return "did not settle"
        if t - self._start >= lim.timeout:
            return "timeout"
        return None


class EdgeDriver:
    """`policy` has stable-baselines3's predict(obs, deterministic=True)."""

    def __init__(
        self,
        policy,
        margin: float = 0.0,
        horizon: float = SHIELD_HORIZON,
        limits: Limits = DEFAULT_LIMITS,
    ) -> None:
        self.policy = policy
        self.margin = margin
        self.horizon = horizon
        self.memory = ScanMemory()
        self.camera = CameraMemory()
        self.hits = HitMemory(HIT_REACH)
        self.monitor = ProgressMonitor(limits)
        self._tubes = None
        self._shield = None
        self.reset(0.0)

    def reset(self, t: float) -> None:
        self.memory.reset()
        self.camera.reset()
        self.hits.reset()
        self.monitor.reset(t)
        self._poses: deque = deque(maxlen=POSE_HISTORY)
        self._frame_time = -math.inf
        self._prev = np.zeros(2)
        self.any_free = True
        self.steps = 0
        self.substitutions = 0
        self.replaced = False
        if self._shield is not None:
            self._shield.side = 0.0

    def act(
        self,
        scan: dict,
        pose: Pose,
        goal: Pose,
        t: float,
        odometry=None,
        depth=None,
        depth_time: float | None = None,
    ):
        """`pose` and `goal` share a frame. The memories register on `odometry`
        when given, else on `pose`: the MuJoCo benchmark judges the goal on the
        true pose while the memories see what Webots would. `depth` is the
        newest camera_memory grid, or None for no frame, and `depth_time` the
        time it was taken, `t` when None. The frame goes in at the pose
        interpolated to that time."""
        obs = self.observe(scan, pose, goal, t, odometry, depth, depth_time)
        action, _ = self.policy.predict(obs, deterministic=True)
        return self.command(action)

    def observe(
        self,
        scan: dict,
        pose: Pose,
        goal: Pose,
        t: float,
        odometry=None,
        depth=None,
        depth_time: float | None = None,
    ) -> np.ndarray:
        """The first half of `act`: update the memories and tubes, and return the
        policy's observation. Training calls it and `command` around its own
        policy."""
        if self._tubes is None:
            self._tubes = tubes_module.TubeSet(scan, self.margin)
            self._shield = Shield(self._tubes, self.horizon)
        mem_pose = pose if odometry is None else odometry
        self._poses.append((t, mem_pose))
        self.memory.add(scan, mem_pose, t)
        self.hits.add(scan, mem_pose, t)
        taken = t if depth_time is None else depth_time
        # The robot returns its last frame until a new one arrives: a frame goes in
        # once, and only while its time lies within the pose history.
        if (
            depth is not None
            and self._frame_time < taken
            and self._poses[0][0] <= taken
        ):
            self.camera.add(depth_to_points(depth), self._pose_at(taken), t)
            self._frame_time = taken
        geometry = self._tubes.geometry
        ranges = _ranges(scan)
        blind = ~np.isfinite(ranges)
        ranges[blind] = self.hits.virtual_ranges(mem_pose, geometry)[blind]
        held = self.camera.points(mem_pose)
        ranges = np.minimum(ranges, beam_ranges(held, geometry))
        behind = self._tubes.unseen(held)
        free = self._tubes.free(ranges, self.memory, mem_pose, behind)
        self.any_free = bool(free.any())
        rel = relative_goal(pose, goal)
        far = math.hypot(rel.x, rel.y) > HANDOVER
        target = rel
        if far:
            target = choose(self._tubes, ranges, free, rel) or rel
        self._step = (ranges, free, far, mem_pose, behind)
        return observe(scan, target, self._prev)

    def _pose_at(self, t: float) -> Pose:
        """The registered pose at `t`, interpolated between steps, clamped to
        the oldest and newest held."""
        times = [h[0] for h in self._poses]
        i = int(np.searchsorted(times, t))
        if i == 0:
            return self._poses[0][1]
        if i == len(times):
            return self._poses[-1][1]
        (t0, a), (t1, b) = self._poses[i - 1], self._poses[i]
        s = (t - t0) / (t1 - t0)
        return Pose(
            a.x + s * (b.x - a.x),
            a.y + s * (b.y - a.y),
            a.yaw + s * wrap(b.yaw - a.yaw),
        )

    def command(self, action) -> tuple[float, float]:
        """The second half of `act`: the policy's action through the shield."""
        ranges, free, far, mem_pose, behind = self._step
        v, w = action_to_velocity(action)
        self.replaced = False
        if far:
            v, w, self.replaced = self._shield.filter(
                v,
                w,
                ranges,
                free,
                self.memory,
                mem_pose,
                self.turn_clear(ranges, mem_pose),
                behind,
            )
        self._prev = velocity_to_action(v, w)
        self.steps += 1
        self.substitutions += int(self.replaced)
        return v, w

    def turn_clear(self, ranges: np.ndarray, pose: Pose) -> bool:
        """Whether nothing in `ranges`, the held hits or the camera's points lies
        within SWEEP of the axle."""
        g = self._tubes.geometry
        a = g.angle_min + g.angle_increment * np.arange(len(ranges))
        ok = np.isfinite(ranges)
        x = LIDAR_OFFSET[0] + ranges[ok] * np.cos(a[ok])
        held = np.concatenate(
            [
                self.hits.points(pose),
                self.camera.points(pose),
                np.stack([x, ranges[ok] * np.sin(a[ok])], 1),
            ]
        )
        return not (np.hypot(held[:, 0], held[:, 1]) < SWEEP).any()

    def verdict(
        self,
        pose: Pose,
        goal: Pose,
        t: float,
        speed: float,
        tolerance: Tolerance = GENERAL,
    ) -> str | None:
        rel = relative_goal(pose, goal)
        if arrived(rel, speed, tolerance):
            return ARRIVED
        return self.monitor.update(t, math.hypot(rel.x, rel.y), self.any_free)
