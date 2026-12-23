"""Base placement, independent of any simulator (P1.3a).

What both backends must agree on lives here: the action mapping, the scan
resampling, the Backend protocol, and the one Gymnasium env. The observation
and the reward are the caller's, passed to PlacementEnv, so that a policy
trained on the MuJoCo backend runs on the Webots backend with the same
observation. Imports numpy and gymnasium only.

Frames: every pose and point handed across the Backend protocol is in the
robot's start frame for the current scene (x forward, y left, yaw
counter-clockwise).
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import ClassVar, Protocol

import gymnasium as gym
import numpy as np

N_BEAMS = 64
SCAN_FOV = 4.18879  # Hokuyo URG-04LX-UG01, 240 degrees
RANGE_MIN = 0.2
RANGE_CLIP = 3.0
# TIAGo's lidar sees its own body at 0.23-0.27 m, only at +-108 to 117
# degrees; the MuJoCo scan never does. Nearer returns are dropped only beyond
# SELF_HIT_SECTOR, since a close return ahead is an obstacle (DECISIONS.md,
# 2026-09-29).
SELF_HIT_RANGE = 0.3
SELF_HIT_SECTOR = math.radians(100)
# Webots TiagoBase: the lidar slot at x = 0.202 m, 0.091 m above the floor.
LIDAR_OFFSET = (0.202, 0.0, 0.091)

# The arm and torso pose every base-moving skill drives in (camera spec, C7).
TUCK = {
    "torso_lift_joint": 0.15,
    "arm_1_joint": 0.2,
    "arm_2_joint": -1.34,
    "arm_3_joint": -0.2,
    "arm_4_joint": 1.94,
    "arm_5_joint": -1.57,
    "arm_6_joint": 1.37,
    "arm_7_joint": 0.0,
}

STANDOFF = (0.3, 1.2)
HEADING_ERROR = math.pi / 4
CLEARANCE_CAP = 0.3
# A placement pose should keep this clear of every obstacle: in Webots the
# base stops 3-10 cm from where it was sent (DECISIONS.md, 2026-10-04).
CLEARANCE_MARGIN = 0.10


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def compose(self, other: Pose) -> Pose:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose(
            self.x + c * other.x - s * other.y,
            self.y + s * other.x + c * other.y,
            wrap(self.yaw + other.yaw),
        )

    def inverse(self) -> Pose:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose(-c * self.x - s * self.y, s * self.x - c * self.y, wrap(-self.yaw))

    def apply(self, point) -> np.ndarray:
        p = np.array(point, dtype=float)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = p[0], p[1]
        p[0] = self.x + c * x - s * y
        p[1] = self.y + s * x + c * y
        return p


@dataclass(frozen=True)
class TableBox:
    """A table's footprint centre, heading and size. `length` runs along the
    table's own x axis, `height` is the tabletop above the floor."""

    x: float
    y: float
    yaw: float
    length: float
    width: float
    height: float


@dataclass(frozen=True)
class SceneInfo:
    obj: np.ndarray
    table: TableBox


@dataclass(frozen=True)
class Verdict:
    success: bool
    base_collision: bool
    residual: float
    achieved: Pose
    q: dict[str, float] | None = None
    timed_out: bool = False
    # From the achieved pose: the horizontal distance from the base to the
    # object, and the nearest distance from the robot, arm tucked, to any
    # obstacle, capped at CLEARANCE_CAP.
    standoff: float = math.nan
    clearance: float = math.inf


class Backend(Protocol):
    def new_scene(self) -> SceneInfo: ...

    def scan(self) -> dict: ...

    def execute(self, pose: Pose) -> Verdict: ...

    def check(self, pose: Pose) -> Verdict:
        """Score `pose` as execute would, without moving the robot."""
        ...


def _raw_ranges(scan: dict) -> np.ndarray:
    # isfr_bridge serialises a no-return beam (inf) as JSON null.
    r = np.array([math.inf if v is None else v for v in scan["ranges"]], dtype=float)
    r[~np.isfinite(r)] = math.inf
    return r


def _self_hits(scan: dict, r: np.ndarray) -> np.ndarray:
    """The beams of `r`, raw ranges, that met the base itself."""
    angles = scan["angle_min"] + scan["angle_increment"] * np.arange(len(r))
    return (r < SELF_HIT_RANGE) & (np.abs(angles) >= SELF_HIT_SECTOR)


def _ranges(scan: dict) -> np.ndarray:
    r = _raw_ranges(scan)
    r[_self_hits(scan, r)] = math.inf
    return r


def resample_scan(
    scan: dict, n_beams: int = N_BEAMS, fov: float = SCAN_FOV
) -> np.ndarray:
    """Nearest return per angular bin, over `fov` centred ahead. The minimum,
    not the nearest beam, so a thin table leg between two samples survives."""
    span = scan["angle_max"] - scan["angle_min"]
    if span < fov - 1e-3:
        raise ValueError(f"scan covers {span:.3f} rad, observation needs {fov:.3f}")
    ranges = _ranges(scan)
    angles = scan["angle_min"] + scan["angle_increment"] * np.arange(len(ranges))
    inside = np.abs(angles) <= fov / 2 + 1e-9
    bins = np.clip(
        np.floor((angles[inside] + fov / 2) / fov * n_beams).astype(int), 0, n_beams - 1
    )
    out = np.full(n_beams, math.inf)
    np.minimum.at(out, bins, ranges[inside])
    return out


def action_to_pose(action, obj) -> Pose:
    """[-1, 1]^3 to a base pose around the object: stand-off distance,
    approach bearing (the direction from the object to the base), and a
    heading error from facing the object."""
    a = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
    distance = STANDOFF[0] + (a[0] + 1.0) / 2.0 * (STANDOFF[1] - STANDOFF[0])
    bearing = math.pi * a[1]
    x = obj[0] + distance * math.cos(bearing)
    y = obj[1] + distance * math.sin(bearing)
    return Pose(float(x), float(y), wrap(bearing + math.pi + HEADING_ERROR * a[2]))


def standoff(pose: Pose, obj) -> float:
    return math.hypot(pose.x - obj[0], pose.y - obj[1])


def slide_in(
    backend: Backend,
    pose: Pose,
    obj,
    step: float = 0.05,
    margin: float = CLEARANCE_MARGIN,
    inner: float = 0.10,
) -> tuple[Pose, int]:
    """A classical refinement of a proposed pose. Keep its approach bearing
    and heading error, and try stand-offs from STANDOFF[0] outwards, `step`
    apart, up to the proposed one. A stand-off passes when inverse kinematics
    accepts it with `margin` clearance, checked without moving. Return the
    first that passes with every stand-off up to `inner` nearer passing too,
    or `pose` if none does, with the number of checks made.

    The nearest passing stand-off lies on the edge of what the arm reaches:
    a 5 cm arrival error kept IK's verdict at 64% of such poses, against 86%
    with 10 cm inside them passing (DECISIONS.md, 2026-10-04)."""
    d0 = standoff(pose, obj)
    bearing = math.atan2(pose.y - obj[1], pose.x - obj[0])
    heading = wrap(pose.yaw - bearing - math.pi)
    needed = round(inner / step) + 1
    run = checks = 0
    d = STANDOFF[0]
    while d < d0 - 1e-9:
        candidate = Pose(
            float(obj[0] + d * math.cos(bearing)),
            float(obj[1] + d * math.sin(bearing)),
            wrap(bearing + math.pi + heading),
        )
        checks += 1
        verdict = backend.check(candidate)
        run = run + 1 if verdict.success and verdict.clearance >= margin else 0
        if run == needed:
            return candidate, checks
        d += step
    return pose, checks


def travel(pose: Pose) -> tuple[float, float]:
    """What driving from the start frame's origin to `pose` costs: metres in
    a straight line, and radians turned, first to face the pose, then onto
    its heading. isfr.envs.drive.drive_to drives this way, though it takes a
    turn of more than 90 degrees along an arc."""
    metres = math.hypot(pose.x, pose.y)
    face = math.atan2(pose.y, pose.x) if metres > 0.0 else 0.0
    return metres, abs(face) + abs(wrap(pose.yaw - face))


def sample_placement(
    backend: Backend,
    obj,
    rng: np.random.Generator,
    n: int = 64,
    nearest: bool = False,
) -> tuple[Pose | None, int]:
    """The classical baseline: sample object-relative poses and keep the
    first one IK accepts. With `nearest`, try all `n` and keep the accepted
    pose with the least travel, metres plus radians. Returns the pose, or
    None, and the samples used."""
    best, cost = None, math.inf
    for i in range(n):
        pose = action_to_pose(rng.uniform(-1.0, 1.0, 3), obj)
        if not backend.execute(pose).success:
            continue
        if not nearest:
            return pose, i + 1
        if sum(travel(pose)) < cost:
            best, cost = pose, sum(travel(pose))
    return best, n


Observe = Callable[[dict, SceneInfo], np.ndarray]
Reward = Callable[[Verdict], float]


class PlacementEnv(gym.Env):
    """One step per episode: observe the scene, propose a base pose, score it.

    The action is three values in [-1, 1] (`action_to_pose`) and is fixed.
    The observation and the reward are the caller's: `observe(scan, scene)`
    gets a scan in isfr.robot.Robot.scan()'s format and a SceneInfo in the
    robot frame, and must return an array inside `observation_space`;
    `reward(verdict)` scores the backend's Verdict.

    `obj_noise` and `range_noise` are Gaussian standard deviations in metres,
    for training only. The pose is computed from the noisy object position,
    as the robot would, while the backend scores it against the true one."""

    metadata: ClassVar = {"render_modes": []}

    def __init__(
        self,
        backend: Backend,
        observe: Observe,
        reward: Reward,
        observation_space: gym.spaces.Box,
        obj_noise: float = 0.0,
        range_noise: float = 0.0,
    ) -> None:
        self.backend = backend
        self.observe = observe
        self.reward = reward
        self.obj_noise = obj_noise
        self.range_noise = range_noise
        self.observation_space = observation_space
        self.action_space = gym.spaces.Box(-1.0, 1.0, (3,), np.float32)
        self._obj = np.zeros(3)
        self._obs = np.zeros(observation_space.shape, observation_space.dtype)

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        if seed is not None and hasattr(self.backend, "seed"):
            self.backend.seed(seed)
        info = self.backend.new_scene()
        scan = self.backend.scan()
        obj = np.asarray(info.obj, dtype=float)
        if self.obj_noise:
            obj = obj + self.np_random.normal(0.0, self.obj_noise, 3)
        if self.range_noise:
            r = _ranges(scan)
            finite = np.isfinite(r)
            r[finite] += self.np_random.normal(0.0, self.range_noise, int(finite.sum()))
            scan = {**scan, "ranges": r.tolist()}
        self._obj = obj
        obs = self.observe(scan, SceneInfo(obj, info.table))
        self._obs = np.asarray(obs, dtype=self.observation_space.dtype)
        return self._obs, {}

    def step(self, action):
        verdict = self.backend.execute(action_to_pose(action, self._obj))
        info = {"verdict": verdict, "is_success": verdict.success}
        return self._obs, float(self.reward(verdict)), True, False, info
