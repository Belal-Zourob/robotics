"""Your design: what the robot observes and what it is rewarded for.

Placement is one decision per episode. The robot observes the scene once,
proposes a base pose, and is scored on whether its arm can reach the can
from there. You choose the observation and the reward. The action is
fixed: three numbers in [-1, 1] that isfr.envs.base.action_to_pose turns
into a stand-off distance, an approach bearing and a heading.

Docking is many decisions per episode, one every 96 ms, over the last metre
to the placement pose. The observation and the action are fixed by
isfr.envs.goto, because training starts from goto_empty.zip, a policy that
already drives to a goal on an empty floor. You choose the reward.

Build observations only from what the robot can sense. The same functions
run in Webots, where there is no simulator to ask.
"""

from __future__ import annotations

import math

import gymnasium as gym
import numpy as np

from isfr.envs.base import (
    CLEARANCE_MARGIN,
    SceneInfo,
    Verdict,
    resample_scan,
    travel,
    wrap,
)
from isfr.envs.goto import Transition

# The shape and bounds of what observe() returns.
OBSERVATION_SPACE: gym.spaces.Box = gym.spaces.Box(-1.0, 1.0, (74,), np.float32)


def observe(scan: dict, scene: SceneInfo) -> np.ndarray:
    """What the placement policy sees.

    `scan` is a lidar scan in isfr.robot.Robot.scan()'s format: `ranges`
    in metres from `angle_min` to `angle_max`, counter-clockwise from
    straight ahead, with None or inf where nothing returned.
    isfr.envs.base.resample_scan turns it into a fixed number of beams.
    `scene.obj` is the can's position and `scene.table` the table's box,
    both in the robot's frame (x forward, y left).
    """
    beams = np.clip(resample_scan(scan), 0.0, 3.0) / 3.0
    table = scene.table
    geometry = np.array(
        [
            *np.asarray(scene.obj)[:3] / 3.0,
            table.x / 3.0,
            table.y / 3.0,
            math.cos(table.yaw),
            math.sin(table.yaw),
            table.length / 3.0,
            table.width / 3.0,
            table.height / 3.0,
        ]
    )
    return np.clip(np.concatenate([beams, geometry]), -1, 1).astype(np.float32)


def reward(verdict: Verdict) -> float:
    """The placement reward. `verdict` says whether the pose collided
    (`base_collision`), whether the arm reaches the can from it
    (`success`), by how far inverse kinematics missed (`residual`), where
    the base ended (`achieved`, in the start frame), how far it stands from
    the can (`standoff`), and how near the robot, arm tucked, comes to an
    obstacle (`clearance`, capped at 0.3 m)."""
    if verdict.base_collision:
        return -5.0
    if not verdict.success:
        return -1.0 - 2.0 * min(max(verdict.residual, 0.0), 1.0)
    distance, turning = travel(verdict.achieved)
    margin_deficit = max(0.0, CLEARANCE_MARGIN - verdict.clearance) / CLEARANCE_MARGIN
    return float(
        3.0
        - 2.0 * abs(verdict.standoff - 0.75)
        - 0.2 * distance
        - 0.05 * turning
        - 4.0 * margin_deficit
    )


def docking_reward(t: Transition) -> float:
    """The docking reward for one step. `t.before` and `t.after` are the goal
    in the robot's frame either side of the step. `t.nearest` is the nearest
    lidar return in metres. `t.success`, `t.collided` and `t.timed_out` say
    how the step ended the episode, if it did."""
    if t.collided:
        return -20.0
    if t.success:
        return 20.0
    progress = math.hypot(t.before.x, t.before.y) - math.hypot(t.after.x, t.after.y)
    alignment = abs(wrap(t.before.yaw)) - abs(wrap(t.after.yaw))
    # No special timeout bonus/penalty: PPO bootstraps truncations.
    return -0.05 + 6.0 * progress + 0.5 * alignment
