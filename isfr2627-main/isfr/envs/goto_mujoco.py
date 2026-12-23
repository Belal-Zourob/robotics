"""Navigation in MuJoCo with wheel dynamics (P1.3c).

The base is driven through velocity actuators on its two wheels and rolls on
the model's four passive casters, so a turn in place leaves them trailing as
it does in Webots (DECISIONS.md, "W1's square needs an arc turn"). The arm,
torso and head are held at the tuck by position actuators. The pose the
policy sees is wheel odometry with the true heading, as isfr.robot gives it
in Webots with an exact inertial unit.
"""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np

from isfr.diffdrive import (
    AXLE_LENGTH,
    WHEEL_ACCELERATION,
    WHEEL_RADIUS,
    wheel_velocities,
)
from isfr.envs.base import TUCK, Pose, TableBox, action_to_pose, wrap
from isfr.envs.goto import CONTROL_PERIOD, StepResult
from isfr.envs.mujoco_env import KinematicScene
from isfr.envs.scenes import (
    MAX_ATTEMPTS,
    Layout,
    sample_doorway_layout,
    sample_goto_layout,
    sample_layout,
)
from isfr.odometry import WheelOdometry

NAV_XML = (
    Path(__file__).resolve().parent / "models" / "pal_tiago" / "isfr_nav_scene.xml"
)
SETTLE_SECONDS = 0.5
HELD = ("head_1_joint", "head_2_joint")
CASTERS = ("front_right", "front_left", "back_right", "back_left")
# Calibrated against Webots with scripts/instructor/base_replay.py
# (DECISIONS.md, 2026-10-08; first 2026-09-29). Lowering the casters shifts
# load onto them, as the stiff caster suspension in Webots' TiagoBase does;
# above about 0.9 mm the drive wheels leave the floor. Swivel damping is in
# N m s/rad. The caster wheels take friction only, as Webots' cylinders do:
# the Menagerie's torsional and rolling friction (condim 6) held the casters
# against swivelling.
CASTER_DROP = 0.0004
CASTER_DAMPING = 2.0
CASTER_CONDIM = 3
# Per-episode ranges drawn when randomising: drop in metres, and a scale on
# the swivel damping.
CASTER_DROP_RANGE = (0.00025, 0.00055)
CASTER_DAMPING_SCALE = (0.5, 2.0)
ENCODER_NOISE = 0.02
SCENES = ("empty", "general", "placement", "docking", "doorway", "doorway-plugged")
# Docking starts this far from the placement goal, at any bearing and heading.
DOCK_DISTANCE = (0.5, 1.5)
# General scenes keep this much lidar range clear at the start. The casters
# make the base turn in arcs of about 0.7 m radius, so a nearer obstacle
# ahead is mostly unavoidable (DECISIONS.md, 2026-09-29).
START_CLEARANCE = 0.8
# Object-relative poses the classical placement sampler tries per scene.
PLACEMENT_SAMPLES = 64
# The wheel command is ramped in this many slices per control period, at
# Webots' motor acceleration limit.
RAMP_SLICES = 4
GOAL_DISTANCE = (0.5, 3.0)


def load_nav_model() -> mujoco.MjModel:
    model = mujoco.MjModel.from_xml_path(str(NAV_XML))
    # Scene geoms are resized at runtime, as in isfr.envs.ik.load_model().
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_MIDPHASE
    return model


def _hold_actuator(joint: str) -> str:
    return (
        "hold_torso" if joint.startswith("torso") else "hold_" + joint[: -len("_joint")]
    )


class GoToMujocoBackend:
    """Implements isfr.envs.goto.Backend. `scenes` is "empty" (open floor),
    "general" (sample_goto_layout) or "placement": P1.3a's scenes, with the
    goal the first pose the classical placement sampler accepts. "doorway" and
    "doorway-plugged" are two rooms joined by one doorway, open or plugged by a
    box (sample_doorway_layout, P1.3d)."""

    def __init__(
        self,
        scenes: str = "empty",
        seed: int | None = None,
        randomise: bool = True,
        encoder_noise: float = ENCODER_NOISE,
        pose_source: str = "odometry",
        latency: tuple[float, float] = (0.0, 0.0),
    ) -> None:
        """`pose_source` "true" gives the policy and the success check the
        simulator's pose instead of wheel odometry, for experiments only.
        `latency` is the range, in seconds, drawn per episode when
        randomising, for which each period keeps the previous command, as
        Webots in real time does while the policy runs (DECISIONS.md,
        2026-10-08). Without randomising, its lower end."""
        if pose_source not in ("odometry", "true"):
            raise ValueError(f"unknown pose source {pose_source!r}")
        self.pose_source = pose_source
        if scenes not in SCENES:
            raise ValueError(f"unknown scene family {scenes!r}")
        self.scenes = scenes
        self.randomise = randomise
        self.encoder_noise = encoder_noise
        self.latency_range = latency
        self.latency = latency[0]
        self.scene = KinematicScene(load_nav_model())
        self.m, self.d = self.scene.m, self.scene.d
        self.substeps = round(CONTROL_PERIOD / self.m.opt.timestep)
        self.base_qadr = self.scene.base_qadr
        self.wheel_act = (
            self.m.actuator("wheel_left").id,
            self.m.actuator("wheel_right").id,
        )
        self.wheel_qadr = (
            self.m.joint("wheel_left_joint").qposadr[0],
            self.m.joint("wheel_right_joint").qposadr[0],
        )
        self.caster_dofs = [
            self.m.joint(f"caster_{c}_1_joint").dofadr[0] for c in CASTERS
        ]
        self.caster_geoms = [
            g
            for c in CASTERS
            for g in range(self.m.ngeom)
            if self.m.geom_bodyid[g] == self.m.body(f"caster_{c}_2_link").id
        ]
        self.m.geom_condim[self.caster_geoms] = CASTER_CONDIM
        self.caster_bodies = [self.m.body(f"caster_{c}_1_link").id for c in CASTERS]
        self.caster_z = self.m.body_pos[self.caster_bodies, 2].copy()
        self.obstacles = self.scene.scene_ids
        self.robot_geoms = self.scene.robot_geoms
        self.seed(seed)
        self.set_casters(CASTER_DROP, CASTER_DAMPING)
        self._odometry = WheelOdometry(WHEEL_RADIUS, AXLE_LENGTH)
        self._encoders = np.zeros(2)
        self._last_wheels = np.zeros(2)
        self._held = np.zeros(2)
        self._start_yaw = 0.0
        self._start = Pose(0.0, 0.0, 0.0)
        self._layout = Layout(table=None)

    def seed(self, seed: int | None) -> None:
        self.rng = np.random.default_rng(seed)

    def _settle(self) -> None:
        mujoco.mj_resetData(self.m, self.d)
        for name, value in TUCK.items():
            self.d.qpos[self.m.joint(name).qposadr[0]] = value
            self.d.ctrl[self.m.actuator(_hold_actuator(name)).id] = value
        for name in HELD:
            self.d.ctrl[self.m.actuator(_hold_actuator(name)).id] = self.d.qpos[
                self.m.joint(name).qposadr[0]
            ]
        mujoco.mj_step(
            self.m, self.d, nstep=round(SETTLE_SECONDS / self.m.opt.timestep)
        )
        self.d.qvel[:] = 0.0
        self._rest_qpos = self.d.qpos.copy()
        self._rest_ctrl = self.d.ctrl.copy()

    def _true_pose(self) -> Pose:
        return self.scene.base_pose()

    def _wheels(self) -> np.ndarray:
        return np.array([self.d.qpos[a] for a in self.wheel_qadr])

    def _place_robot(self, start: Pose) -> None:
        self.d.qpos[:] = self._rest_qpos
        self.d.qvel[:] = 0.0
        self.d.act[:] = 0.0
        # The solver warm-starts from the last step's accelerations, which
        # would carry the previous episode into this one.
        self.d.qacc_warmstart[:] = 0.0
        self.d.ctrl[:] = self._rest_ctrl
        a = self.base_qadr
        self.d.qpos[a] = start.x
        self.d.qpos[a + 1] = start.y
        self.d.qpos[a + 3 : a + 7] = (
            math.cos(start.yaw / 2),
            0.0,
            0.0,
            math.sin(start.yaw / 2),
        )
        self.d.time = 0.0
        mujoco.mj_forward(self.m, self.d)

    def set_casters(self, drop: float, damping: float) -> None:
        """Lower the casters by `drop` metres and set their swivel damping,
        then let the robot settle on them."""
        self.m.body_pos[self.caster_bodies, 2] = self.caster_z - drop
        self.m.dof_damping[self.caster_dofs] = damping
        self._settle()

    def _randomise_casters(self) -> None:
        if not self.randomise:
            return
        self.set_casters(
            self.rng.uniform(*CASTER_DROP_RANGE),
            CASTER_DAMPING * self.rng.uniform(*CASTER_DAMPING_SCALE),
        )

    def _empty_episode(self) -> tuple[Layout, Pose, Pose]:
        start = Pose(0.0, 0.0, 0.0)
        r = self.rng.uniform(*GOAL_DISTANCE)
        bearing = self.rng.uniform(-math.pi, math.pi)
        goal = Pose(
            r * math.cos(bearing),
            r * math.sin(bearing),
            self.rng.uniform(-math.pi, math.pi),
        )
        return Layout(table=None), start, goal

    def _footprints_clear(self, layout: Layout, *poses: Pose) -> bool:
        self.scene.set_layout(layout)
        for pose in poses:
            self.scene.set_base(pose)
            if self.scene.base_collides():
                return False
        return True

    def _start_clear(self, layout: Layout, start: Pose, goal: Pose) -> bool:
        if not self._footprints_clear(layout, start, goal):
            return False
        self.scene.set_base(start)
        return min(self.scene.scan()["ranges"]) >= START_CLEARANCE

    def _general_episode(self) -> tuple[Layout, Pose, Pose]:
        layout, goal = sample_goto_layout(self.rng, self._start_clear)
        return layout, Pose(0.0, 0.0, 0.0), goal

    def _doorway_episode(self, plugged: bool) -> tuple[Layout, Pose, Pose]:
        layout, goal = sample_doorway_layout(self.rng, plugged, self._start_clear)
        return layout, Pose(0.0, 0.0, 0.0), goal

    def _placement_episode(self) -> tuple[Layout, Pose, Pose]:
        for _ in range(MAX_ATTEMPTS):
            layout, start = sample_layout(
                self.rng, lambda lay, start: self._footprints_clear(lay, start)
            )
            obj = start.inverse().apply(layout.obj)
            self.scene.set_layout(layout)
            for _ in range(PLACEMENT_SAMPLES):
                pose = action_to_pose(self.rng.uniform(-1.0, 1.0, 3), obj)
                self.scene.set_base(start.compose(pose))
                if self.scene.base_collides():
                    continue
                if self.scene.reach(layout.obj).q is not None:
                    return layout, start, pose
        raise RuntimeError("no placement scene with a reachable pose in 100 layouts")

    def _docking_episode(self) -> tuple[Layout, Pose, Pose]:
        """The last metre of a placement: the placement scene and goal, with
        the start drawn near the goal."""
        layout, start, pose = self._placement_episode()
        goal = start.compose(pose)
        for _ in range(MAX_ATTEMPTS):
            r = self.rng.uniform(*DOCK_DISTANCE)
            theta = self.rng.uniform(-math.pi, math.pi)
            dock = Pose(
                goal.x + r * math.cos(theta),
                goal.y + r * math.sin(theta),
                self.rng.uniform(-math.pi, math.pi),
            )
            if self._footprints_clear(layout, dock):
                return layout, dock, dock.inverse().compose(goal)
        return self._docking_episode()

    def new_episode(self) -> Pose:
        """Draw a scene, put the robot at rest at its start, and return the
        goal in the start frame."""
        layout, start, goal = {
            "empty": self._empty_episode,
            "general": self._general_episode,
            "placement": self._placement_episode,
            "docking": self._docking_episode,
            "doorway": lambda: self._doorway_episode(False),
            "doorway-plugged": lambda: self._doorway_episode(True),
        }[self.scenes]()
        self.scene.set_layout(layout)
        self._randomise_casters()
        lo, hi = self.latency_range
        self.latency = self.rng.uniform(lo, hi) if self.randomise and hi > lo else lo
        self._held = np.zeros(2)
        self._place_robot(start)
        self._start_yaw = start.yaw
        self._start = start
        self._layout = layout
        self._odometry = WheelOdometry(WHEEL_RADIUS, AXLE_LENGTH)
        self._last_wheels = self._wheels()
        self._encoders = self._last_wheels.copy()
        self._odometry.update(*self._encoders, heading=0.0)
        self._warnings = self.d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number
        self._last_true = Pose(0.0, 0.0, 0.0)
        return goal

    def scan(self) -> dict:
        return self.scene.scan()

    def landmark(self) -> TableBox | None:
        """The episode's table in the start frame, or None."""
        t = self._layout.table
        if t is None:
            return None
        p = self._start.inverse().compose(Pose(t.x, t.y, t.yaw))
        return TableBox(p.x, p.y, p.yaw, t.length, t.width, t.height)

    def odometry_pose(self) -> Pose:
        o = self._odometry
        return Pose(o.x, o.y, o.yaw)

    def _collided(self) -> bool:
        for c in self.d.contact[: self.d.ncon]:
            g1, g2 = c.geom1, c.geom2
            if (g1 in self.obstacles and g2 in self.robot_geoms) or (
                g2 in self.obstacles and g1 in self.robot_geoms
            ):
                return True
        return False

    def _step(self, n: int) -> None:
        """`n` physics steps of a control period. A subclass that samples
        a sensor within the period overrides this."""
        mujoco.mj_step(self.m, self.d, nstep=n)

    def apply(self, linear: float, angular: float) -> StepResult:
        target = np.array(wheel_velocities(linear, angular))
        before = self.odometry_pose()
        slice_steps = self.substeps // RAMP_SLICES
        held = min(round(self.latency / self.m.opt.timestep), self.substeps)
        done = 0
        while done < self.substeps:
            goal, end = (self._held, held) if done < held else (target, self.substeps)
            n = min(slice_steps, end - done)
            max_change = WHEEL_ACCELERATION * n * self.m.opt.timestep
            ctrl = self.d.ctrl[list(self.wheel_act)]
            ctrl = ctrl + np.clip(goal - ctrl, -max_change, max_change)
            self.d.ctrl[list(self.wheel_act)] = ctrl
            self._step(n)
            done += n
        self._held = target
        wheels = self._wheels()
        delta = wheels - self._last_wheels
        self._last_wheels = wheels
        if self.encoder_noise:
            delta = delta * (1.0 + self.rng.normal(0.0, self.encoder_noise, 2))
        self._encoders += delta
        heading = wrap(self._true_pose().yaw - self._start_yaw)
        self._odometry.update(*self._encoders, heading=heading)
        after = self.odometry_pose()
        speed = (
            (after.x - before.x) * math.cos(after.yaw)
            + (after.y - before.y) * math.sin(after.yaw)
        ) / CONTROL_PERIOD
        warnings = self.d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number
        unstable = warnings != self._warnings
        self._warnings = warnings
        true = self._start.inverse().compose(self._true_pose())
        true_speed = (
            (true.x - self._last_true.x) * math.cos(true.yaw)
            + (true.y - self._last_true.y) * math.sin(true.yaw)
        ) / CONTROL_PERIOD
        self._last_true = true
        if self.pose_source == "true":
            after, speed = true, true_speed
        return StepResult(after, speed, self._collided(), unstable, true, true_speed)
