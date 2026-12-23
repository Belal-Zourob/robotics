"""Run a trained navigation policy on the robot over isfr.robot (P1.3c).

`policy_drive(policy)` returns a drive with drive_to's signature, so
isfr.envs.webots_env.WebotsBackend executes a placement through either the
classical drive or the learned one and scores both with the same verdict.
The observation is built by isfr.envs.goto, as in training.
"""

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np

from isfr.envs.base import Pose, TableBox
from isfr.envs.drive import DriveResult, odometry_pose
from isfr.envs.goto import (
    CLOCK_SLACK,
    CONTROL_PERIOD,
    EPISODE_SECONDS,
    OBS_SIZE,
    PLACEMENT,
    Tolerance,
    action_to_velocity,
    arrived,
    observe,
    relative_goal,
)
from isfr.envs.landmarks import TableGoal

# Webots publishes no contacts (D6). A raw return nearer than this within
# NEAR_SECTOR of straight ahead stops the drive instead. The forward sector
# holds no self-hits; those sit at +-108 to 117 degrees.
NEAR_RANGE = 0.2
NEAR_SECTOR = math.radians(60)

Drive = Callable[..., DriveResult]


def _blocked(scan: dict) -> bool:
    ranges = np.array([math.inf if r is None else r for r in scan["ranges"]], float)
    angles = scan["angle_min"] + scan["angle_increment"] * np.arange(len(ranges))
    ahead = np.abs(angles) <= NEAR_SECTOR
    return bool(np.any(ranges[ahead] < NEAR_RANGE))


def policy_drive(
    policy, tolerance: Tolerance = PLACEMENT, table: TableBox | None = None
) -> Drive:
    """`policy` has stable-baselines3's predict(obs, deterministic=True).

    With `table`, the table's pose in the odometry frame as far as it is
    known, the goal is re-anchored to the table's legs in each scan
    (isfr.envs.landmarks.TableGoal) and carried by odometry in between.
    Without it, the goal is dead-reckoned."""
    shape = getattr(getattr(policy, "observation_space", None), "shape", None)
    if shape is not None and tuple(shape) != (OBS_SIZE,):
        raise ValueError(
            f"policy observes {tuple(shape)}, isfr.envs.goto builds ({OBS_SIZE},)"
        )

    def drive(robot, goal: Pose, timeout: float = EPISODE_SECONDS) -> DriveResult:
        start = robot.time()
        previous = np.zeros(2)
        pose = odometry_pose(robot)
        last, last_time = pose, start
        speed = 0.0
        tracker = None if table is None else TableGoal.from_goal(table, goal)
        scan = robot.scan()
        try:
            while True:
                if tracker is not None:
                    goal = tracker.update(scan, pose)
                rel = relative_goal(pose, goal)
                if arrived(rel, speed, tolerance):
                    return DriveResult(pose, False)
                if robot.time() - start > timeout:
                    return DriveResult(pose, True)
                if _blocked(scan):
                    return DriveResult(pose, False, blocked=True)
                action, _ = policy.predict(
                    observe(scan, rel, previous), deterministic=True
                )
                action = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
                robot.drive(*action_to_velocity(action))
                while robot.time() < last_time + CONTROL_PERIOD - CLOCK_SLACK:
                    robot.wait_for_sample()
                previous = action
                pose, now = odometry_pose(robot), robot.time()
                scan = robot.scan()
                elapsed = max(now - last_time, 1e-6)
                speed = (
                    (pose.x - last.x) * math.cos(pose.yaw)
                    + (pose.y - last.y) * math.sin(pose.yaw)
                ) / elapsed
                last, last_time = pose, now
        finally:
            robot.drive(0.0, 0.0)

    drive.control_period = CONTROL_PERIOD
    return drive


# The pre-dock pose sits this far behind the goal along its heading, inside
# the docking scenes' start distance of 0.5-1.5 m.
PRE_DOCK = 0.8
# The docking policy trains from 0.5 to 1.5 m out at any heading
# (isfr.envs.goto_mujoco.DOCK_DISTANCE). Nearer than this it docks from where
# it stands: a pre-dock pose that close can lie behind the robot or on an
# obstacle, and reaching it costs two turns in place (2026-10-04).
DOCK_RANGE = 1.5


def chain_drive(
    dock: Drive,
    approach: Drive,
    pre_dock: float = PRE_DOCK,
    pose: Callable = odometry_pose,
) -> Drive:
    """Within DOCK_RANGE of the goal, `dock` alone. Further out, `approach`
    (drive_to) to a pose `pre_dock` metres behind the goal, then `dock` for
    the last stretch. The result is the dock's, flagged as timed out if
    either stage timed out."""

    def drive(robot, goal: Pose, timeout: float = EPISODE_SECONDS) -> DriveResult:
        here = pose(robot)
        if math.hypot(goal.x - here.x, goal.y - here.y) <= DOCK_RANGE:
            return dock(robot, goal, timeout)
        first = approach(robot, goal.compose(Pose(-pre_dock, 0.0, 0.0)), timeout)
        if first.blocked:
            return first
        second = dock(robot, goal, timeout)
        return DriveResult(
            second.pose, first.timed_out or second.timed_out, second.blocked
        )

    return drive
