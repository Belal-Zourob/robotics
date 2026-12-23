"""`go-to`: the learned skill that crosses one edge of the topological map
(P1.3d, D3).

The frozen navigation policy drives; motion tubes choose the point it drives to
and a shield replaces any command whose arc is not free (isfr.envs.local). The
goal is relative to the robot where the skill starts, as an edge's hint is, and
is carried by odometry from there. The verdict is `succeeded`, or `failed` with
"edge blocked", "did not settle" or "timeout"; `navigate-to` treats every
failure alike (D3), and the reasons are for the trace.

Pass `max_ticks=skill.max_ticks` to `run_to_completion`: its default of 500
ticks is 48 s, shorter than the 60 s timeout.
Design: docs/specs/2026-10-04-p1.3d-go-to-obstacles.md.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import TYPE_CHECKING

import isfr
from isfr.envs.base import TUCK, Pose
from isfr.envs.camera_memory import TILT, sample
from isfr.envs.drive import odometry_pose
from isfr.envs.goto import CLOCK_SLACK, CONTROL_PERIOD, GENERAL, Tolerance
from isfr.envs.local import ARRIVED, DEFAULT_LIMITS, EdgeDriver, Limits
from isfr.skills.base import Skill, Termination

if TYPE_CHECKING:
    from isfr.robot import Robot

DEFAULT_POLICY = (
    Path(isfr.__file__).resolve().parents[1] / "data" / "policies" / "go-to.zip"
)
# Depth frames are ignored this long after the head is told to tilt, so none
# is registered with the head still moving. Proposed; C3 measures the hold.
HEAD_SETTLE = 1.0
# Camera spec C7: the base stays still while a joint reads farther than this
# from TUCK, in radians, or metres for the torso.
TUCKED = 0.1
TUCKED_TORSO = 0.02


def tucked(positions: dict) -> bool:
    """Whether every joint of TUCK reads within tolerance. Position sensors are
    named after their joint, with a suffix in Webots, so a key is matched by its
    prefix; a joint with no reading is not tucked."""
    for name, target in TUCK.items():
        value = next((v for k, v in positions.items() if k.startswith(name)), None)
        limit = TUCKED_TORSO if name == "torso_lift_joint" else TUCKED
        if value is None or abs(value - target) > limit:
            return False
    return True


def load_policy(path: Path = DEFAULT_POLICY):
    from stable_baselines3 import PPO

    return PPO.load(str(path), device="cpu")


class GoTo(Skill):
    name = "go-to"

    def __init__(
        self,
        robot: "Robot",
        goal: Pose,
        policy=None,
        *,
        limits: Limits = DEFAULT_LIMITS,
        tolerance: Tolerance = GENERAL,
        camera: bool = True,
    ) -> None:
        self.robot = robot
        self.goal = goal
        self.tolerance = tolerance
        self.camera = camera
        self.driver = EdgeDriver(
            policy if policy is not None else load_policy(), limits=limits
        )
        self.max_ticks = math.ceil(limits.timeout / CONTROL_PERIOD) + 2

    def reset(self) -> None:
        origin = odometry_pose(self.robot)
        self._target = origin.compose(self.goal)
        t = self.robot.time()
        self.driver.reset(t)
        self._last = (origin, t)
        self._speed = 0.0
        self._start = t
        self.robot.set_joints(TUCK)
        if self.camera:
            self.robot.set_joints({"head_2_joint": -TILT})
        self._camera_from = t + HEAD_SETTLE

    def sense(self) -> dict:
        pose = odometry_pose(self.robot)
        t = self.robot.time()
        self._sensed = t
        last, last_t = self._last
        if t > last_t:
            self._speed = (
                (pose.x - last.x) * math.cos(pose.yaw)
                + (pose.y - last.y) * math.sin(pose.yaw)
            ) / (t - last_t)
            self._last = (pose, t)
        depth = depth_time = None
        if self.camera and t >= self._camera_from:
            # The newest frame can be up to 0.128 s older than this step.
            taken, frame = self.robot.depth_stamped()
            if taken >= self._camera_from:
                depth_time, depth = taken, sample(frame)
        return {
            "pose": pose,
            "time": t,
            "scan": self.robot.scan(),
            "depth": depth,
            "depth_time": depth_time,
            "speed": self._speed,
            "tucked": tucked(self.robot.joints()["positions"]),
        }

    def can_start(self, state: dict) -> bool:
        return True

    def step(self, obs: dict) -> None:
        if not obs["tucked"]:
            self.robot.drive(0.0, 0.0)
            return
        v, w = self.driver.act(
            obs["scan"],
            obs["pose"],
            self._target,
            obs["time"],
            depth=obs["depth"],
            depth_time=obs["depth_time"],
        )
        self.robot.drive(v, w)

    def wait(self) -> None:
        # Timed from the sample the command was computed on, so the time the
        # policy and the command take is part of the period, not added to it.
        end = self._sensed + CONTROL_PERIOD - CLOCK_SLACK
        while self.robot.time() < end:
            self.robot.wait_for_sample()

    def is_done(self, state: dict) -> Termination:
        # The monitor is not updated while the base waits for the tuck, so the
        # wait cannot read as a stalled edge; it counts towards the timeout.
        if not state["tucked"]:
            if state["time"] - self._start >= self.driver.monitor.limits.timeout:
                return Termination.failed("timeout")
            return Termination.RUNNING
        verdict = self.driver.verdict(
            state["pose"], self._target, state["time"], state["speed"], self.tolerance
        )
        if verdict is None:
            return Termination.RUNNING
        if verdict == ARRIVED:
            return Termination.succeeded()
        return Termination.failed(verdict)

    def on_terminate(self, verdict: Termination) -> None:
        self.robot.drive(0.0, 0.0)
