"""ik_solve reaches what it claims to and stays inside Webots' limits (P1.3a, R5)."""

import math

import mujoco
import numpy as np

from isfr.envs.ik import (
    ANGLE_TOL,
    ARM_JOINTS,
    POS_TOL,
    WEBOTS_LIMITS,
    ArmIK,
    load_model,
)


def fk(model, data, ik, q):
    for name, value in q.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    mujoco.mj_kinematics(model, data)
    return ik.tool(data)


def test_ik_round_trip_on_reachable_targets():
    model = load_model()
    data = mujoco.MjData(model)
    ik = ArmIK(model, rng=np.random.default_rng(1))
    rng = np.random.default_rng(0)
    lo = np.array([WEBOTS_LIMITS[n][0] for n in ARM_JOINTS])
    hi = np.array([WEBOTS_LIMITS[n][1] for n in ARM_JOINTS])
    solved = 0
    for _ in range(50):
        q_true = dict(zip(ARM_JOINTS, rng.uniform(lo, hi)))
        target, approach = fk(model, data, ik, q_true)
        result = ik.solve(data, target, approach)
        if result.q is None:
            continue
        solved += 1
        for name, value in result.q.items():
            wlo, whi = WEBOTS_LIMITS[name]
            assert wlo - 1e-9 <= value <= whi + 1e-9
        p, a = fk(model, data, ik, result.q)
        assert np.linalg.norm(p - target) <= POS_TOL
        assert math.acos(np.clip(a @ approach, -1.0, 1.0)) <= ANGLE_TOL
    assert solved >= 45


def test_ik_unreachable_returns_none_with_its_residual():
    model = load_model()
    data = mujoco.MjData(model)
    result = ArmIK(model).solve(
        data, np.array([3.0, 0.0, 0.8]), np.array([1.0, 0.0, 0.0])
    )
    assert result.q is None
    assert result.residual > 1.5


def test_ik_rejects_solutions_the_caller_says_collide():
    model = load_model()
    data = mujoco.MjData(model)
    ik = ArmIK(model)
    target, approach = np.array([0.6, 0.0, 0.8]), np.array([1.0, 0.0, 0.0])
    assert ik.solve(data, target, approach).q is not None
    assert ik.solve(data, target, approach, collides=lambda: True).q is None
