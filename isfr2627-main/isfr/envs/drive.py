"""Drive TIAGo's base to a pose (P1.3a): how the Webots backend executes a
placement, and the W3 lecture's classical navigation baseline.

Heading for the goal point, a goal more than 90 degrees off the heading is
turned towards along a tight forward arc, never by spinning in place: after
a spin the casters trail sideways and the next straight leg is dragged
through tens of degrees (DECISIONS.md, "W1's square needs an arc turn").
The final turn onto the goal heading is in place, since nothing follows it."""

from __future__ import annotations

import math
from dataclasses import dataclass

from isfr.envs.base import Pose, wrap

POS_TOL = 0.05
YAW_TOL = math.radians(5)
MAX_LINEAR = 0.3
ARC_LINEAR = 0.05
MAX_ANGULAR = 0.8
K_YAW = 1.5
MIN_TURN = 0.1


@dataclass(frozen=True)
class DriveResult:
    """`blocked` is set by a drive that stopped short of an obstacle."""

    pose: Pose
    timed_out: bool
    blocked: bool = False


def odometry_pose(robot) -> Pose:
    p = robot.pose()
    return Pose(p["x"], p["y"], p["yaw"])


def _clip(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def drive_to(robot, goal: Pose, timeout: float = 30.0) -> DriveResult:
    """Drive to `goal`, in the odometry frame, within POS_TOL and YAW_TOL.
    `timeout` is simulation time in seconds."""
    start = robot.time()
    pose = odometry_pose(robot)
    at_point = False
    try:
        while True:
            if robot.time() - start > timeout:
                return DriveResult(pose, True)
            dx, dy = goal.x - pose.x, goal.y - pose.y
            dist = math.hypot(dx, dy)
            if not at_point and dist <= POS_TOL:
                at_point = True
            if at_point:
                error = wrap(goal.yaw - pose.yaw)
                if abs(error) <= YAW_TOL:
                    return DriveResult(pose, False)
                turn = _clip(K_YAW * error, MAX_ANGULAR)
                robot.drive(0.0, math.copysign(max(abs(turn), MIN_TURN), turn))
            else:
                alpha = wrap(math.atan2(dy, dx) - pose.yaw)
                if abs(alpha) > math.pi / 2:
                    robot.drive(ARC_LINEAR, math.copysign(MAX_ANGULAR, alpha))
                else:
                    v = max(ARC_LINEAR, min(MAX_LINEAR, dist) * math.cos(alpha))
                    robot.drive(v, _clip(2.0 * v * math.sin(alpha) / dist, MAX_ANGULAR))
            robot.wait_for_sample()
            pose = odometry_pose(robot)
    finally:
        robot.drive(0.0, 0.0)
