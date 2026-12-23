"""Base placement on the Webots TIAGo over isfr.robot (P1.3a).

The object's position and the table's box come from the caller, in the
robot's start frame: for W3 they are read from the world file, and later
from the knowledge graph and perception. The verdict is IK at the pose the
robot reached by odometry, on the same MuJoCo kinematics the training
backend scores with. Moving the real arm is a demonstration, not the
verdict, because a straight joint-space move measures reach (P1.3b). A
commanded pose that collides, arm tucked, is refused before the base moves."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import replace

import numpy as np

from isfr.envs.base import Pose, SceneInfo, TableBox, Verdict, standoff
from isfr.envs.drive import DriveResult, drive_to, odometry_pose
from isfr.envs.ik import TUCK
from isfr.envs.mujoco_env import KinematicScene
from isfr.envs.scenes import Layout

# Simulated seconds for the tuck to finish. The torso moves at 0.07 m/s in
# Webots, so its 0.15 m move takes about 2-3 s.
TUCK_SETTLE = 4.0


class WebotsBackend:
    """`drive` takes (robot, goal) and returns a DriveResult: drive_to, the
    classical baseline, when None, or isfr.envs.goto_webots.policy_drive
    (P1.3c)."""

    def __init__(
        self,
        robot,
        obj,
        table: TableBox,
        drive: Callable[..., DriveResult] | None = None,
    ) -> None:
        self.robot = robot
        self.drive = drive
        self.obj = np.asarray(obj, dtype=float)
        self.table = table
        self.scene = KinematicScene()
        self.scene.set_layout(Layout(table=table, obj=self.obj))
        self._origin: Pose | None = None

    def new_scene(self) -> SceneInfo:
        """Tuck the arm, since base_collides() and training assume it, then
        fix the start frame where the robot stands."""
        self.robot.set_joints(TUCK)
        self.robot.sleep(TUCK_SETTLE)
        self._origin = odometry_pose(self.robot)
        return SceneInfo(self.obj.copy(), self.table)

    def scan(self) -> dict:
        return self.robot.scan()

    def execute(self, pose: Pose) -> Verdict:
        if self._origin is None:
            raise RuntimeError(
                "execute() before new_scene(): the start frame is not fixed yet"
            )
        self.scene.set_base(pose)
        if self.scene.base_collides():
            here = self._origin.inverse().compose(odometry_pose(self.robot))
            return Verdict(
                False,
                True,
                math.inf,
                here,
                None,
                False,
                standoff(here, self.obj),
                self.scene.clearance(),
            )
        drive = self.drive if self.drive is not None else drive_to
        result = drive(self.robot, self._origin.compose(pose))
        achieved = self._origin.inverse().compose(result.pose)
        return replace(self.check(achieved), timed_out=result.timed_out)

    def check(self, pose: Pose) -> Verdict:
        """Score `pose` on the kinematic model, without moving the robot."""
        self.scene.set_base(pose)
        d = standoff(pose, self.obj)
        if self.scene.base_collides():
            return Verdict(False, True, math.inf, pose, None, False, d, 0.0)
        clearance = self.scene.clearance()
        ik = self.scene.reach(self.obj)
        return Verdict(
            ik.q is not None, False, ik.residual, pose, ik.q, False, d, clearance
        )


def show_arm(robot, q: dict[str, float], settle: float = 6.0) -> None:
    """Demonstration only: tuck, then straight to `q` in joint space. The
    torso moves at 0.07 m/s in Webots, so `settle` is simulated seconds."""
    robot.set_joints(TUCK)
    robot.sleep(settle)
    robot.set_joints(q)
    robot.sleep(settle)
