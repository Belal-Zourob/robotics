"""drive_to reaches a commanded pose on the fake bridge (P1.3a, R10).

FakeBridge integrates the wheels with no slip and no casters, so these tests
bound the code path only; see DECISIONS.md, "W1's square needs an arc turn"."""

import math

import pytest

from isfr.envs.base import Pose, wrap
from isfr.envs.drive import POS_TOL, YAW_TOL, drive_to
from isfr.robot import BridgeError
from isfr.testing import headless_robot


@pytest.mark.parametrize(
    "goal",
    [
        Pose(1.0, 0.5, math.radians(90)),
        Pose(-1.0, 0.2, 0.0),
        Pose(0.3, -0.8, math.radians(-150)),
    ],
)
def test_drive_reaches_pose(goal):
    with headless_robot() as (_, robot):
        robot.sync(True)
        result = drive_to(robot, goal)
    assert not result.timed_out
    assert math.hypot(result.pose.x - goal.x, result.pose.y - goal.y) <= POS_TOL
    assert abs(wrap(result.pose.yaw - goal.yaw)) <= YAW_TOL


def test_drive_times_out_on_sim_time():
    with headless_robot() as (_, robot):
        robot.sync(True)
        result = drive_to(robot, Pose(20.0, 0.0, 0.0), timeout=0.5)
    assert result.timed_out
    assert result.pose.x < 1.0


class _StubRobot:
    """A minimal robot double, no FakeBridge or ZeroMQ involved: fixed pose,
    a clock that advances one tick per wait_for_sample(), and an optional
    BridgeError sprung from wait_for_sample() after a set number of calls —
    for exercising drive_to's failure path directly."""

    def __init__(self, pose: Pose, raise_after: int | None = None):
        self._pose = pose
        self._clock = 0.0
        self._wait_calls = 0
        self._raise_after = raise_after
        self.drive_calls: list[tuple[float, float]] = []

    def pose(self):
        return {"x": self._pose.x, "y": self._pose.y, "yaw": self._pose.yaw}

    def time(self):
        return self._clock

    def drive(self, linear, angular):
        self.drive_calls.append((linear, angular))

    def wait_for_sample(self):
        self._wait_calls += 1
        if self._raise_after is not None and self._wait_calls > self._raise_after:
            raise BridgeError("stub bridge failure")
        self._clock += 0.032


def test_drive_to_propagates_bridge_error_and_stops():
    robot = _StubRobot(Pose(0.0, 0.0, 0.0), raise_after=3)
    with pytest.raises(BridgeError):
        drive_to(robot, Pose(5.0, 0.0, 0.0))
    assert robot.drive_calls[-1] == (0.0, 0.0)


def test_drive_to_stops_robot_on_normal_return():
    goal = Pose(0.0, 0.0, 0.0)
    robot = _StubRobot(goal)
    result = drive_to(robot, goal)
    assert not result.timed_out
    assert robot.drive_calls[-1] == (0.0, 0.0)
