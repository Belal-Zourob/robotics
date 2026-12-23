"""Inverse kinematics for TIAGo's torso and arm on the vendored MuJoCo model
(P1.3a). This is the provided `ik-solve` computation. The Webots backend uses
it too, so both simulators give one verdict for one pose."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from isfr.envs.base import TUCK

SCENE_XML = Path(__file__).resolve().parent / "models" / "pal_tiago" / "isfr_scene.xml"

ARM_JOINTS = ("torso_lift_joint", *(f"arm_{i}_joint" for i in range(1, 8)))

# Webots R2025a limits, from the Tiago PROTOs. Menagerie's are 0.03-0.08 rad
# wider on every arm joint; a solution must be one Webots can execute.
WEBOTS_LIMITS = {
    "torso_lift_joint": (0.0, 0.35),
    "arm_1_joint": (0.07, 2.68),
    "arm_2_joint": (-1.5, 1.02),
    "arm_3_joint": (-3.46, 1.5),
    "arm_4_joint": (-0.32, 2.29),
    "arm_5_joint": (-2.07, 2.07),
    "arm_6_joint": (-1.39, 1.39),
    "arm_7_joint": (-2.07, 2.07),
}

TOOL_SITE = "isfr_tcp"


def load_model() -> mujoco.MjModel:
    model = mujoco.MjModel.from_xml_path(str(SCENE_XML))
    # Scene geoms are resized at runtime; midphase would keep the world
    # body's stale bounding-volume tree and miss their contacts.
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_MIDPHASE
    return model


POS_TOL = 0.01
ANGLE_TOL = math.radians(5)
# Orientation rows are in radians, position rows in metres; 0.3 trades 1 cm
# of position error against about 2 degrees of approach-axis error.
ORIENT_WEIGHT = 0.3


@dataclass(frozen=True)
class IKResult:
    q: dict[str, float] | None
    residual: float


class ArmIK:
    """Damped least squares over the torso and the seven arm joints, from
    several seeds, clamped to the Webots limits. The first seed is the tuck."""

    def __init__(
        self,
        model: mujoco.MjModel,
        seeds: int = 4,
        iterations: int = 150,
        damping: float = 0.05,
        rng: np.random.Generator | None = None,
    ) -> None:
        self.m = model
        self.qadr = np.array([model.joint(n).qposadr[0] for n in ARM_JOINTS])
        self.dadr = np.array([model.joint(n).dofadr[0] for n in ARM_JOINTS])
        self.lo = np.array([WEBOTS_LIMITS[n][0] for n in ARM_JOINTS])
        self.hi = np.array([WEBOTS_LIMITS[n][1] for n in ARM_JOINTS])
        self.site = model.site(TOOL_SITE).id
        self.seeds = seeds
        self.iterations = iterations
        self.damping = damping
        self.rng = rng if rng is not None else np.random.default_rng(0)
        self._jacp = np.zeros((3, model.nv))
        self._jacr = np.zeros((3, model.nv))
        self._tuck = np.array([TUCK[n] for n in ARM_JOINTS])

    def tool(self, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
        return (
            data.site_xpos[self.site].copy(),
            data.site_xmat[self.site].reshape(3, 3)[:, 2].copy(),
        )

    def _load(self, data: mujoco.MjData, q: np.ndarray) -> None:
        data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, data)

    def _descend(self, data, q, target, approach) -> np.ndarray:
        for _ in range(self.iterations):
            self._load(data, q)
            p, a = self.tool(data)
            ep = target - p
            er = np.cross(a, approach)
            if np.linalg.norm(ep) < POS_TOL / 2 and a @ approach > math.cos(
                ANGLE_TOL / 2
            ):
                break
            mujoco.mj_comPos(self.m, data)
            mujoco.mj_jacSite(self.m, data, self._jacp, self._jacr, self.site)
            jac = np.vstack(
                [self._jacp[:, self.dadr], ORIENT_WEIGHT * self._jacr[:, self.dadr]]
            )
            err = np.concatenate([ep, ORIENT_WEIGHT * er])
            dq = jac.T @ np.linalg.solve(jac @ jac.T + self.damping**2 * np.eye(6), err)
            q = np.clip(q + dq, self.lo, self.hi)
        self._load(data, q)
        return q

    def solve(
        self,
        data: mujoco.MjData,
        target: np.ndarray,
        approach: np.ndarray,
        collides: Callable[[], bool] | None = None,
    ) -> IKResult:
        target = np.asarray(target, dtype=float)
        approach = np.asarray(approach, dtype=float)
        approach = approach / np.linalg.norm(approach)
        seeds = [self._tuck] + [
            self.rng.uniform(self.lo, self.hi) for _ in range(self.seeds - 1)
        ]
        best = math.inf
        for q0 in seeds:
            q = self._descend(data, q0.copy(), target, approach)
            p, a = self.tool(data)
            pos_err = float(np.linalg.norm(target - p))
            best = min(best, pos_err)
            aligned = math.acos(float(np.clip(a @ approach, -1.0, 1.0))) <= ANGLE_TOL
            if (
                pos_err <= POS_TOL
                and aligned
                and not (collides is not None and collides())
            ):
                return IKResult(dict(zip(ARM_JOINTS, map(float, q))), pos_err)
        return IKResult(None, best)
