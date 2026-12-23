"""The go-to skill (P1.3d) against the fake bridge, with stand-in policies."""

import hashlib
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

import isfr
from isfr.envs.base import N_BEAMS, Pose
from isfr.envs.goto import CONTROL_PERIOD, GOAL_CLIP
from isfr.envs.local import DEFAULT_LIMITS, Limits, velocity_to_action
from isfr.skills.base import Outcome
from isfr.skills.catalogue import default_registry
from isfr.skills.go_to import DEFAULT_POLICY, GoTo
from isfr.testing import headless_robot

ROOT = Path(isfr.__file__).resolve().parents[1]
POLICY_SHA256 = "eefdb1a807eb57165c5a8b688ed338fb4ed85e70303806030261b5673258a46e"


class Still:
    def predict(self, obs, deterministic=True):
        return velocity_to_action(0.0, 0.0), None


class Approach:
    """Drives straight at the goal it is shown and slows to a stop on it."""

    def predict(self, obs, deterministic=True):
        x = float(obs[N_BEAMS]) * GOAL_CLIP
        return velocity_to_action(float(np.clip(0.8 * x, 0.0, 0.2)), 0.0), None


def _run(goal, policy, limits=DEFAULT_LIMITS):
    # 667 beams, the Hokuyo's count; the fake's default of 8 is too coarse for tubes.
    with headless_robot(lidar_resolution=667) as (_, robot):
        # The fake bridge's depth frame is a constant 2.5 m, which would read as a
        # wall; test_go_to_feeds_the_camera covers the camera path.
        skill = GoTo(robot, goal, policy, limits=limits, camera=False)
        verdict = skill.run_to_completion(max_ticks=skill.max_ticks)
        robot.wait_for_sample()
        commanded = robot.pose()["commanded_linear_velocity"]
    return verdict, commanded


def test_go_to_arrives():
    verdict, _ = _run(Pose(0.3, 0.0, 0.0), Approach())
    assert verdict.outcome is Outcome.SUCCESS


def test_go_to_reports_a_blocked_edge_when_progress_stalls():
    verdict, _ = _run(Pose(2.0, 0.0, 0.0), Still(), Limits(window=0.5, grace=0.0))
    assert verdict.outcome is Outcome.FAILURE and verdict.reason == "edge blocked"


def test_go_to_reports_a_stall_near_the_goal():
    verdict, _ = _run(Pose(0.3, 0.0, 0.0), Still(), Limits(settle=0.5))
    assert verdict.reason == "did not settle"


def test_go_to_times_out():
    verdict, _ = _run(Pose(2.0, 0.0, 0.0), Still(), Limits(window=100.0, timeout=0.5))
    assert verdict.reason == "timeout"


def test_go_to_stops_the_base_on_every_exit():
    _, commanded = _run(Pose(2.0, 0.0, 0.0), Approach(), Limits(timeout=0.5))
    assert commanded == 0.0


def test_go_to_tucks_the_arm():
    from isfr.envs.base import TUCK

    with headless_robot(lidar_resolution=667) as (_, robot):
        skill = GoTo(
            robot,
            Pose(2.0, 0.0, 0.0),
            Still(),
            limits=Limits(timeout=0.5),
            camera=False,
        )
        skill.run_to_completion(max_ticks=skill.max_ticks)
        robot.wait_for_sample()
        positions = robot.joints()["positions"]
    for name, value in TUCK.items():
        assert math.isclose(positions[name], value, abs_tol=1e-6), name


def _slow_drive(robot):
    """drive() that costs two ticks, as policy time and the command's round trip
    do in Webots run in real time."""
    drive = robot.drive

    def slow(linear, angular):
        drive(linear, angular)
        robot.wait_for_sample()
        robot.wait_for_sample()

    robot.drive = slow


def test_go_to_steps_once_per_control_period_however_long_a_step_takes():
    times = []
    with headless_robot(lidar_resolution=667) as (_, robot):
        robot.sync(True)
        _slow_drive(robot)
        skill = GoTo(
            robot,
            Pose(2.0, 0.0, 0.0),
            Still(),
            limits=Limits(window=100.0, timeout=1.0),
            camera=False,
        )
        sense = skill.sense

        def timed():
            obs = sense()
            times.append(obs["time"])
            return obs

        skill.sense = timed
        skill.run_to_completion(max_ticks=skill.max_ticks)
    # The first sense is can_start's, on the same sample as the loop's first.
    assert len(times) > 5
    assert np.allclose(np.diff(times[1:]), CONTROL_PERIOD)


def test_go_to_holds_the_base_while_the_arm_is_untucked():
    with headless_robot(lidar_resolution=667) as (_, robot):
        real = robot.joints

        def untucked(timeout_ms=None):
            reading = real()
            return {
                **reading,
                "positions": {**reading["positions"], "arm_4_joint": 0.0},
            }

        robot.joints = untucked
        skill = GoTo(
            robot,
            Pose(2.0, 0.0, 0.0),
            Approach(),
            limits=Limits(timeout=1.0),
            camera=False,
        )
        verdict = skill.run_to_completion(max_ticks=skill.max_ticks)
        moved = robot.pose()["x"]
    assert verdict.reason == "timeout"
    assert abs(moved) < 1e-3


def test_go_to_feeds_the_camera():
    from isfr.skills.go_to import HEAD_SETTLE

    with headless_robot(lidar_resolution=667) as (_, robot):
        skill = GoTo(
            robot,
            Pose(2.0, 0.0, 0.0),
            Still(),
            limits=Limits(timeout=HEAD_SETTLE + 1.0),
        )
        skill.run_to_completion(max_ticks=skill.max_ticks)
    assert (
        skill.driver.camera.virtual_ranges(
            Pose(0.0, 0.0, 0.0), skill.driver._tubes.geometry
        ).min()
        < 8.0
    )


def test_go_to_drops_a_frame_taken_before_the_head_settled():
    # The newest frame can be 0.128 s older than the step that reads it.
    with headless_robot(lidar_resolution=667) as (_, robot):
        skill = GoTo(robot, Pose(2.0, 0.0, 0.0), Still())
        skill.reset()
        frame = np.full((480, 640), 1.0, dtype=np.float32)
        robot.time = lambda: skill._camera_from
        robot.depth_stamped = lambda: (skill._camera_from - 0.05, frame)
        assert skill.sense()["depth"] is None
        robot.depth_stamped = lambda: (skill._camera_from, frame)
        assert skill.sense()["depth"] is not None


def test_the_catalogue_loads_go_to():
    assert default_registry().load("go-to") is GoTo


def test_importing_go_to_does_not_import_torch():
    code = "import sys, isfr.skills.go_to\nassert 'torch' not in sys.modules"
    subprocess.run([sys.executable, "-c", code], cwd=ROOT, check=True)


def test_the_shipped_policy_is_the_recorded_one():
    """R7: the policy is used unchanged."""
    digest = hashlib.sha256(Path(DEFAULT_POLICY).read_bytes()).hexdigest()
    assert digest == POLICY_SHA256
