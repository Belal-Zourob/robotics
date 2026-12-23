"""One placement trial end to end over the bridge protocol, on FakeBridge
(P1.3a). Real transfer is checked by hand in Webots (task 9)."""

import math

import numpy as np
import pytest

from isfr.envs import webots_env
from isfr.envs.base import CLEARANCE_CAP, Pose, TableBox
from isfr.envs.drive import DriveResult
from isfr.envs.ik import TUCK, WEBOTS_LIMITS
from isfr.envs.webots_env import WebotsBackend
from isfr.testing import JOINT_LIMITS, headless_robot
from tests.env_fixtures import placement_env

TABLE = TableBox(1.9, 0.0, 0.0, 0.6, 0.8, 0.74)
CAN = (1.66, 0.0, 0.801)


def test_one_trial_drives_then_scores_the_achieved_pose():
    with headless_robot(lidar_resolution=667) as (_, robot):
        robot.sync(True)
        backend = WebotsBackend(
            robot, obj=(1.66, 0.0, 0.801), table=TableBox(1.9, 0.0, 0.0, 0.6, 0.8, 0.74)
        )
        env = placement_env(backend)
        obs, _ = env.reset()
        assert obs.shape == (3,)
        # Stand-off 0.6 m on the robot's side of the can: the pose (1.06, 0, 0).
        action = np.array([(0.6 - 0.3) / 0.9 * 2.0 - 1.0, 1.0, 0.0], np.float32)
        _, r, terminated, _, info = env.step(action)
    verdict = info["verdict"]
    assert terminated
    assert math.hypot(verdict.achieved.x - 1.06, verdict.achieved.y) <= 0.05
    assert not verdict.base_collision and not verdict.timed_out
    assert verdict.success and r == 1.0
    assert set(verdict.q) >= {"torso_lift_joint", "arm_1_joint", "arm_7_joint"}
    assert verdict.standoff == pytest.approx(
        math.hypot(verdict.achieved.x - 1.66, verdict.achieved.y)
    )
    assert 0.0 < verdict.clearance <= CLEARANCE_CAP


def test_verdict_scores_where_the_robot_stopped_not_where_it_was_sent(monkeypatch):
    # The commanded pose is (1.06, 0, 0) (see the comment above); stop 1.0 m
    # short of it, in the odometry frame, so scoring the achieved pose and
    # scoring the commanded pose disagree on both the pose and the verdict.
    stub_pose = Pose(0.06, 0.0, 0.0)

    def stub_drive_to(robot, goal, timeout=30.0):
        return DriveResult(stub_pose, False)

    monkeypatch.setattr(webots_env, "drive_to", stub_drive_to)
    with headless_robot(lidar_resolution=667) as (_, robot):
        robot.sync(True)
        backend = WebotsBackend(
            robot, obj=(1.66, 0.0, 0.801), table=TableBox(1.9, 0.0, 0.0, 0.6, 0.8, 0.74)
        )
        env = placement_env(backend)
        env.reset()
        action = np.array([(0.6 - 0.3) / 0.9 * 2.0 - 1.0, 1.0, 0.0], np.float32)
        _, _, terminated, _, info = env.step(action)
    verdict = info["verdict"]
    assert terminated
    # The fake bridge starts at odometry (0, 0, 0), so new_scene()'s origin is
    # the identity pose and the achieved pose should equal the stub's exactly.
    assert math.isclose(verdict.achieved.x, stub_pose.x, abs_tol=1e-9)
    assert math.isclose(verdict.achieved.y, stub_pose.y, abs_tol=1e-9)
    assert math.isclose(verdict.achieved.yaw, stub_pose.yaw, abs_tol=1e-9)
    assert not verdict.success  # the can is 1.6 m away, out of IK reach from here


def test_backend_refuses_a_step_before_a_scene():
    with headless_robot() as (_, robot):
        backend = WebotsBackend(
            robot, obj=(1.66, 0.0, 0.801), table=TableBox(1.9, 0.0, 0.0, 0.6, 0.8, 0.74)
        )
        with pytest.raises(RuntimeError):
            backend.execute(Pose(1.0, 0.0, 0.0))


def test_fake_bridge_arm_limits_are_the_webots_limits():
    for i in range(1, 8):
        name = f"arm_{i}_joint"
        assert JOINT_LIMITS[name] == WEBOTS_LIMITS[name]


def test_new_scene_tucks_the_arm_before_fixing_the_start_frame():
    # The training collision model assumes a tucked arm (base_collides), so
    # the Webots robot must drive with one too.
    with headless_robot() as (_, robot):
        robot.set_joints({"arm_1_joint": 1.5, "arm_4_joint": 0.0})
        backend = WebotsBackend(robot, obj=CAN, table=TABLE)
        start = robot.time()
        backend.new_scene()
        elapsed = robot.time() - start
        positions = robot.joints()["positions"]
    for name, value in TUCK.items():
        assert positions[name] == pytest.approx(value), name
    assert elapsed >= webots_env.TUCK_SETTLE


def test_a_commanded_pose_inside_the_table_is_refused_without_driving(monkeypatch):
    def no_drive(robot, goal, timeout=30.0):
        raise AssertionError("drove to a pose that collides")

    monkeypatch.setattr(webots_env, "drive_to", no_drive)
    with headless_robot() as (_, robot):
        backend = WebotsBackend(robot, obj=CAN, table=TABLE)
        backend.new_scene()
        verdict = backend.execute(Pose(1.9, 0.0, 0.0))
    assert not verdict.success and verdict.base_collision
    assert verdict.residual == math.inf and verdict.q is None
    assert not verdict.timed_out
    # Nothing moved, so the robot is still at the start frame's origin.
    assert math.hypot(verdict.achieved.x, verdict.achieved.y) <= 1e-9
    assert verdict.achieved.yaw == pytest.approx(0.0, abs=1e-9)


def test_check_scores_a_pose_without_driving(monkeypatch):
    def no_drive(robot, goal, timeout=30.0):
        raise AssertionError("check() drove the base")

    monkeypatch.setattr(webots_env, "drive_to", no_drive)
    with headless_robot() as (_, robot):
        backend = WebotsBackend(robot, obj=CAN, table=TABLE)
        backend.new_scene()
        verdict = backend.check(Pose(1.06, 0.0, 0.0))
        inside = backend.check(Pose(1.9, 0.0, 0.0))
    assert verdict.success and not verdict.base_collision
    assert verdict.standoff == pytest.approx(0.6)
    assert verdict.achieved == Pose(1.06, 0.0, 0.0)
    assert inside.base_collision and inside.clearance == 0.0
