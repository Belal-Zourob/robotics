"""Navigation to a goal pose, independent of any simulator (P1.3c).

The observation, the action mapping, the reward and the one Gymnasium env,
shared by the MuJoCo backend that trains and the Webots loop that deploys,
as isfr.envs.base does for placement. Imports numpy and gymnasium only.

Frames: the goal is held in the odometry frame of the episode's start, and
re-expressed in the robot frame at every step from the odometry pose.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from typing import ClassVar, Protocol

import gymnasium as gym
import numpy as np

from isfr.envs.base import (
    N_BEAMS,
    RANGE_CLIP,
    RANGE_MIN,
    Pose,
    TableBox,
    _ranges,
    resample_scan,
    wrap,
)
from isfr.envs.landmarks import TableGoal, table_pose

# Three Webots ticks of 32 ms in isfr_placement.wbt.
CONTROL_PERIOD = 0.096
# A Webots clock read this close to a control period's end counts as at it.
CLOCK_SLACK = 1e-6
LINEAR = (-0.2, 0.4)
ANGULAR = 0.8
GOAL_CLIP = 4.0
OBS_SIZE = N_BEAMS + 4 + 2
EPISODE_SECONDS = 30.0
MAX_STEPS = round(EPISODE_SECONDS / CONTROL_PERIOD)
STOPPED = 0.02


@dataclass(frozen=True)
class Tolerance:
    position: float
    yaw: float


# How far the table's known pose may be off at the start of an episode,
# before the first fit: position in metres and heading in radians.
LANDMARK_PRIOR_NOISE = (0.10, math.radians(5))

GENERAL = Tolerance(0.10, math.radians(10))
PLACEMENT = Tolerance(0.05, math.radians(5))


@dataclass(frozen=True)
class StepResult:
    """One control period's outcome: the odometry pose in the start frame,
    the measured forward speed, and whether the base touched an obstacle."""

    pose: Pose
    speed: float
    collided: bool
    unstable: bool = False
    # The simulator's own pose and speed, in the same frame, when it has
    # them. Success is judged on these; the policy never sees them.
    true_pose: Pose | None = None
    true_speed: float | None = None


class Backend(Protocol):
    """`landmark()`, where a backend has it, returns the table the goal is
    anchored to, in the start frame, or None."""

    def new_episode(self) -> Pose: ...

    def scan(self) -> dict: ...

    def apply(self, linear: float, angular: float) -> StepResult: ...


def action_to_velocity(action) -> tuple[float, float]:
    """[-1, 1]^2 to (linear m/s, angular rad/s)."""
    a = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
    linear = LINEAR[0] + (a[0] + 1.0) / 2.0 * (LINEAR[1] - LINEAR[0])
    return float(linear), float(ANGULAR * a[1])


def relative_goal(pose: Pose, goal: Pose) -> Pose:
    """The goal in the robot frame."""
    return pose.inverse().compose(goal)


def observe(scan: dict, rel: Pose, previous_action) -> np.ndarray:
    beams = np.clip(resample_scan(scan), RANGE_MIN, RANGE_CLIP)
    beams = (beams - RANGE_MIN) / (RANGE_CLIP - RANGE_MIN)
    goal = np.clip([rel.x, rel.y], -GOAL_CLIP, GOAL_CLIP) / GOAL_CLIP
    heading = [math.cos(rel.yaw), math.sin(rel.yaw)]
    prev = np.asarray(previous_action, dtype=float)[:2]
    return np.concatenate([beams, goal, heading, prev]).astype(np.float32)


def arrived(rel: Pose, speed: float, tolerance: Tolerance) -> bool:
    return (
        math.hypot(rel.x, rel.y) <= tolerance.position
        and abs(wrap(rel.yaw)) <= tolerance.yaw
        and abs(speed) < STOPPED
    )


@dataclass(frozen=True)
class Transition:
    """What one step did, for a reward function. `before` and `after` are the
    goal in the robot frame either side of the step, as the robot sees it.
    `nearest` is the nearest lidar return after the step, in metres (inf if
    none). `timed_out` is set on the last step of an episode that ran out of
    time without success or a collision."""

    before: Pose
    after: Pose
    action: np.ndarray
    speed: float
    nearest: float
    success: bool
    collided: bool
    timed_out: bool


Reward = Callable[[Transition], float]


class GoToEnv(gym.Env):
    """Drive to a goal pose, one control period per step.

    The observation is `observe`'s and the action two values in [-1, 1]
    (`action_to_velocity`); both are fixed. The reward is the caller's:
    `reward(transition)` for each step. `range_noise` is a Gaussian
    standard deviation in metres, for training only. Success needs the pose
    within `tolerance` and the base stopped."""

    metadata: ClassVar = {"render_modes": []}

    def __init__(
        self,
        backend: Backend,
        reward: Reward,
        tolerance: Tolerance = GENERAL,
        range_noise: float = 0.0,
        max_steps: int = MAX_STEPS,
        landmark_goals: bool = False,
        landmark_noise: tuple[float, float] = LANDMARK_PRIOR_NOISE,
    ) -> None:
        self.backend = backend
        self.reward = reward
        self.landmark_goals = landmark_goals
        self.landmark_noise = landmark_noise
        self._tracker: TableGoal | None = None
        self.tolerance = tolerance
        self.range_noise = range_noise
        self.max_steps = max_steps
        self.observation_space = gym.spaces.Box(
            -np.inf, np.inf, (OBS_SIZE,), np.float32
        )
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)
        self._goal = Pose(0.0, 0.0, 0.0)
        self._rel = self._goal
        self._prev = np.zeros(2)
        self._steps = 0

    def _scan(self) -> dict:
        scan = self.backend.scan()
        if not self.range_noise:
            return scan
        r = _ranges(scan)
        finite = np.isfinite(r)
        r[finite] += self.np_random.normal(0.0, self.range_noise, int(finite.sum()))
        return {**scan, "ranges": r.tolist()}

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        if seed is not None and hasattr(self.backend, "seed"):
            self.backend.seed(seed)
        self._goal = self.backend.new_episode()
        self._prev = np.zeros(2)
        self._steps = 0
        scan = self._scan()
        self._tracker = None
        table = getattr(self.backend, "landmark", lambda: None)()
        if self.landmark_goals and table is not None:
            shift, turn = self.landmark_noise
            a = self.np_random.uniform(-math.pi, math.pi)
            r = self.np_random.uniform(0.0, shift)
            known = TableBox(
                table.x + r * math.cos(a),
                table.y + r * math.sin(a),
                wrap(table.yaw + self.np_random.uniform(-turn, turn)),
                table.length,
                table.width,
                table.height,
            )
            # The goal is fixed relative to the real table; only the table's
            # starting estimate is off.
            local = table_pose(table).inverse().compose(self._goal)
            self._tracker = TableGoal(known, local)
        origin = Pose(0.0, 0.0, 0.0)
        self._rel = relative_goal(origin, self._observed_goal(scan, origin))
        return observe(scan, self._rel, self._prev), {}

    def _observed_goal(self, scan: dict, pose: Pose) -> Pose:
        if self._tracker is None:
            return self._goal
        return self._tracker.update(scan, pose)

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        result = self.backend.apply(*action_to_velocity(action))
        self._steps += 1
        scan = self._scan()
        rel = relative_goal(result.pose, self._observed_goal(scan, result.pose))
        if result.true_pose is not None:
            true_rel = relative_goal(result.true_pose, self._goal)
            success = arrived(true_rel, result.true_speed, self.tolerance)
        else:
            true_rel = rel
            success = arrived(rel, result.speed, self.tolerance)
        terminated = success or result.collided
        truncated = not terminated and (
            result.unstable or self._steps >= self.max_steps
        )
        transition = Transition(
            before=self._rel,
            after=rel,
            action=action,
            speed=result.speed,
            nearest=float(np.min(resample_scan(scan))),
            success=success,
            collided=result.collided,
            timed_out=truncated and not result.unstable,
        )
        # An unstable step says nothing about the policy.
        reward = 0.0 if result.unstable else float(self.reward(transition))
        self._rel = rel
        self._prev = action
        info = {
            "is_success": success,
            "collided": result.collided,
            "unstable": result.unstable,
            "distance": math.hypot(true_rel.x, true_rel.y),
            "yaw_error": wrap(true_rel.yaw),
            "goal_error": math.hypot(rel.x - true_rel.x, rel.y - true_rel.y),
        }
        return observe(scan, rel, action), reward, terminated, truncated, info
