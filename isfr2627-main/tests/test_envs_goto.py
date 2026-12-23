"""Navigation to a goal pose (P1.3c, R1-R5)."""

import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

import isfr
from isfr.diffdrive import (
    AXLE_LENGTH,
    WHEEL_MAX_VELOCITY,
    WHEEL_RADIUS,
    wheel_velocities,
)
from isfr.envs.base import N_BEAMS, SCAN_FOV, Pose
from isfr.envs.goto import (
    ANGULAR,
    CONTROL_PERIOD,
    GENERAL,
    LINEAR,
    OBS_SIZE,
    GoToEnv,
    StepResult,
    action_to_velocity,
    arrived,
    observe,
    relative_goal,
)
from isfr.odometry import WheelOdometry


def empty_scan(n=667):
    return {
        "ranges": [math.inf] * n,
        "angle_min": -SCAN_FOV / 2,
        "angle_max": SCAN_FOV / 2,
        "angle_increment": SCAN_FOV / (n - 1),
    }


def test_import_goto_is_light():
    code = (
        "import sys, isfr.envs.goto, isfr.diffdrive, isfr.envs.tubes, "
        "isfr.envs.scan_memory, isfr.envs.camera_memory, isfr.envs.local;"
        "print(sorted(m for m in ('mujoco', 'torch', 'zmq') if m in sys.modules))"
    )
    cwd = Path(isfr.__file__).resolve().parents[1]
    out = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        check=True,
        cwd=cwd,
    )
    assert out.stdout.strip() == "[]"


def test_goto_observe_shape_and_goal_frame():
    ahead = observe(
        empty_scan(), relative_goal(Pose(0, 0, 0), Pose(1, 0, math.pi / 2)), [0.5, -0.5]
    )
    assert ahead.shape == (OBS_SIZE,) == (70,)
    assert ahead.dtype == np.float32
    np.testing.assert_allclose(ahead[N_BEAMS:], [0.25, 0, 0, 1, 0.5, -0.5], atol=1e-6)

    # The robot at (1, 1) facing +y: a goal at the origin lies behind-right.
    rel = relative_goal(Pose(1, 1, math.pi / 2), Pose(0, 0, 0))
    assert rel.x == pytest.approx(-1) and rel.y == pytest.approx(1)
    assert rel.yaw == pytest.approx(-math.pi / 2)

    far = observe(empty_scan(), Pose(10, -10, 0), [0, 0])
    np.testing.assert_allclose(far[N_BEAMS : N_BEAMS + 2], [1, -1])


def test_goto_action_to_wheels():
    assert action_to_velocity([-1, -1]) == pytest.approx((LINEAR[0], -ANGULAR))
    assert action_to_velocity([1, 1]) == pytest.approx((LINEAR[1], ANGULAR))
    assert action_to_velocity([5, 0]) == pytest.approx((LINEAR[1], 0))
    left, right = wheel_velocities(0.4, 0.8)
    assert left == pytest.approx((0.4 - 0.8 * AXLE_LENGTH / 2) / WHEEL_RADIUS)
    left, right = wheel_velocities(5.0, 0.0)
    assert left == right == pytest.approx(WHEEL_MAX_VELOCITY)
    left, right = wheel_velocities(2.0, 4.0)
    assert max(abs(left), abs(right)) == pytest.approx(WHEEL_MAX_VELOCITY)


def test_arrived_needs_pose_and_stop():
    assert arrived(Pose(0.05, 0.05, 0.1), 0.0, GENERAL)
    assert not arrived(Pose(0.05, 0.05, 0.1), 0.1, GENERAL)
    assert not arrived(Pose(0.2, 0.0, 0.0), 0.0, GENERAL)
    assert not arrived(Pose(0.0, 0.0, 0.3), 0.0, GENERAL)


class ScriptedBackend:
    """Moves exactly as commanded, for the env's bookkeeping."""

    def __init__(self, goal, collide_at=None):
        self.goal = goal
        self.collide_at = collide_at
        self.pose = Pose(0, 0, 0)
        self.steps = 0

    def new_episode(self):
        self.pose = Pose(0, 0, 0)
        self.steps = 0
        return self.goal

    def scan(self):
        return empty_scan()

    def apply(self, linear, angular):
        self.steps += 1
        self.pose = self.pose.compose(Pose(linear * 0.096, 0, angular * 0.096))
        return StepResult(self.pose, linear, self.steps == self.collide_at)


class Recorder:
    def __init__(self):
        self.seen = []

    def __call__(self, transition):
        self.seen.append(transition)
        return 1.5


def test_env_passes_each_transition_to_the_reward_and_terminates():
    reward = Recorder()
    env = GoToEnv(ScriptedBackend(Pose(1, 0, 0)), reward)
    env.reset(seed=0)
    _, r, terminated, truncated, _ = env.step([1, 0])
    t = reward.seen[-1]
    assert r == 1.5 and not terminated and not truncated
    assert t.before.x == pytest.approx(1.0)
    assert t.after.x == pytest.approx(1.0 - 0.4 * 0.096)
    assert t.speed == pytest.approx(0.4) and math.isinf(t.nearest)
    assert not (t.success or t.collided or t.timed_out)

    env = GoToEnv(ScriptedBackend(Pose(1, 0, 0), collide_at=2), reward)
    env.reset(seed=0)
    env.step([1, 0])
    _, _, terminated, _, info = env.step([1, 0])
    assert terminated and info["collided"] and reward.seen[-1].collided

    env = GoToEnv(ScriptedBackend(Pose(0, 0, 0)), reward, max_steps=3)
    env.reset(seed=0)
    _, _, terminated, _, info = env.step([-1 / 3, 0])
    assert terminated and info["is_success"] and reward.seen[-1].success


def test_env_marks_the_timeout_on_the_last_step_only():
    reward = Recorder()
    env = GoToEnv(ScriptedBackend(Pose(5, 0, 0)), reward, max_steps=2)
    env.reset(seed=0)
    _, _, _, truncated, _ = env.step([-1 / 3, 0.0])
    assert not truncated and not reward.seen[-1].timed_out
    _, _, _, truncated, _ = env.step([-1 / 3, 0.0])
    assert truncated and reward.seen[-1].timed_out


@pytest.mark.parametrize("seed", [0, 1])
def test_goto_odometry_matches(seed):
    """The MuJoCo backend's odometry is isfr.odometry fed with wheel angles and
    the true heading, as isfr.robot feeds it in Webots."""
    pytest.importorskip("mujoco")
    from isfr.envs.goto_mujoco import GoToMujocoBackend

    b = GoToMujocoBackend(seed=seed, encoder_noise=0.0)
    b.new_episode()
    ref = WheelOdometry(WHEEL_RADIUS, AXLE_LENGTH)
    ref.update(*b._wheels(), heading=0.0)
    for v, w in [(0.3, 0.0)] * 10 + [(0.1, 0.6)] * 10:
        result = b.apply(v, w)
        ref.update(*b._wheels(), heading=b._true_pose().yaw)
    assert (result.pose.x, result.pose.y, result.pose.yaw) == pytest.approx(
        (ref.x, ref.y, ref.yaw)
    )
    true = b._true_pose()
    assert math.hypot(true.x - ref.x, true.y - ref.y) < 0.05


def test_a_command_reaches_the_wheels_after_the_latency():
    from isfr.envs.goto_mujoco import GoToMujocoBackend

    b = GoToMujocoBackend(
        randomise=False, encoder_noise=0.0, latency=(CONTROL_PERIOD,) * 2
    )
    b.new_episode()
    start = b._wheels()
    b.apply(0.3, 0.0)
    assert np.allclose(b._wheels(), start, atol=1e-3)
    b.apply(0.0, 0.0)
    # The ramp at 5.08 rad/s^2 turns each wheel about 0.02 rad in one period.
    assert (b._wheels() - start).min() > 0.01


def test_an_episode_does_not_depend_on_the_one_before():
    from isfr.envs.goto_mujoco import GoToMujocoBackend

    def drive(b):
        b.seed(7)
        b.new_episode()
        for v, w in [(0.3, 0.0)] * 10 + [(0.1, 0.6)] * 10:
            b.apply(v, w)
        return b._true_pose()

    fresh = GoToMujocoBackend(randomise=False, encoder_noise=0.0)
    used = GoToMujocoBackend(randomise=False, encoder_noise=0.0)
    used.new_episode()
    for _ in range(20):
        used.apply(0.4, -0.8)
    assert drive(used) == drive(fresh)


class ScriptedPolicy:
    def __init__(self, action):
        self.action = np.asarray(action, dtype=np.float32)
        self.calls = 0

    def predict(self, obs, deterministic=True):
        assert obs.shape == (OBS_SIZE,)
        self.calls += 1
        return self.action, None


STOP = [-1 / 3, 0.0]


def test_policy_drive_terminates():
    from isfr.envs.goto_webots import policy_drive
    from isfr.testing import headless_robot

    with headless_robot() as (_, robot):
        robot.sync(True)
        here = Pose(robot.pose()["x"], robot.pose()["y"], robot.pose()["yaw"])
        result = policy_drive(ScriptedPolicy(STOP))(robot, here)
        assert not result.timed_out and not result.blocked
        robot.wait_for_sample()
        assert robot.pose()["commanded_linear_velocity"] == 0.0

        policy = ScriptedPolicy([1.0, 0.0])
        result = policy_drive(policy)(robot, Pose(20.0, 0.0, 0.0), timeout=1.0)
        assert result.timed_out and policy.calls >= 5
        assert result.pose.x > here.x + 0.2
        robot.wait_for_sample()
        assert robot.pose()["commanded_linear_velocity"] == 0.0

        near = {**robot.scan(), "ranges": [0.1] * 8}
        robot.scan = lambda *a, **k: near
        result = policy_drive(ScriptedPolicy([1.0, 0.0]))(robot, Pose(20.0, 0.0, 0.0))
        assert result.blocked and not result.timed_out
        robot.wait_for_sample()
        assert robot.pose()["commanded_linear_velocity"] == 0.0


def test_policy_drive_steps_once_per_control_period_however_long_a_step_takes():
    from isfr.envs.goto_webots import policy_drive
    from isfr.testing import headless_robot

    times = []
    with headless_robot() as (_, robot):
        robot.sync(True)
        drive = robot.drive

        def slow(linear, angular):
            times.append(robot.time())
            drive(linear, angular)
            robot.wait_for_sample()
            robot.wait_for_sample()

        robot.drive = slow
        policy_drive(ScriptedPolicy([1.0, 0.0]))(
            robot, Pose(20.0, 0.0, 0.0), timeout=1.0
        )
    assert len(times) > 5
    assert np.allclose(np.diff(times[:-1]), CONTROL_PERIOD)


def test_policy_drive_rejects_wrong_observation_size():
    from gymnasium.spaces import Box

    from isfr.envs.goto_webots import policy_drive

    policy = ScriptedPolicy(STOP)
    policy.observation_space = Box(-1, 1, (67,))
    with pytest.raises(ValueError):
        policy_drive(policy)


def test_chain_drive_approaches_then_docks():
    from isfr.envs.drive import DriveResult
    from isfr.envs.goto_webots import PRE_DOCK, chain_drive

    calls = []

    def approach(robot, goal, timeout=30.0):
        calls.append(("approach", goal))
        return DriveResult(goal, False)

    def dock(robot, goal, timeout=30.0):
        calls.append(("dock", goal))
        return DriveResult(goal, True)

    goal = Pose(2.0, 1.0, math.pi / 2)
    result = chain_drive(dock, approach, pose=lambda robot: Pose(0.0, 0.0, 0.0))(
        None, goal
    )
    assert [c[0] for c in calls] == ["approach", "dock"]
    pre = calls[0][1]
    assert (pre.x, pre.y, pre.yaw) == pytest.approx((2.0, 1.0 - PRE_DOCK, math.pi / 2))
    assert calls[1][1] == goal and result.timed_out


def test_chain_drive_docks_directly_within_dock_range():
    """The docking policy trained from 0.5 to 1.5 m at any heading, so a goal
    that close needs no approach and no turn onto a pre-dock pose."""
    from isfr.envs.drive import DriveResult
    from isfr.envs.goto_webots import DOCK_RANGE, chain_drive

    calls = []

    def approach(robot, goal, timeout=30.0):
        calls.append("approach")
        return DriveResult(goal, False)

    def dock(robot, goal, timeout=30.0):
        calls.append("dock")
        return DriveResult(goal, False)

    here = Pose(0.5, 0.5, 2.0)
    goal = Pose(0.5 + DOCK_RANGE - 0.01, 0.5, 0.0)
    chain_drive(dock, approach, pose=lambda robot: here)(None, goal)
    assert calls == ["dock"]
