"""The vendored TIAGo model loads and carries what isfr.envs relies on (P1.3a)."""

import mujoco
import numpy as np

from isfr.envs.ik import ARM_JOINTS, TUCK, WEBOTS_LIMITS, load_model

SCENE_GEOMS = (
    "table_top",
    *(f"table_leg_{i}" for i in range(4)),
    "wall_0",
    "wall_1",
    *(f"clutter_{i}" for i in range(3)),
    "can",
)


def test_model_loads_with_midphase_disabled():
    model = load_model()
    assert model.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_MIDPHASE


def test_tool_site_and_scene_pool_exist():
    model = load_model()
    assert model.site("isfr_tcp").id >= 0
    for name in SCENE_GEOMS:
        assert model.geom_group[model.geom(name).id] == 3


def test_webots_limits_lie_inside_the_model_limits():
    model = load_model()
    for name in ARM_JOINTS:
        lo, hi = model.jnt_range[model.joint(name).id]
        wlo, whi = WEBOTS_LIMITS[name]
        assert lo <= wlo < whi <= hi


def test_tuck_at_the_origin_touches_only_the_floor():
    model = load_model()
    data = mujoco.MjData(model)
    for name, value in TUCK.items():
        data.qpos[model.joint(name).qposadr[0]] = value
    mujoco.mj_kinematics(model, data)
    mujoco.mj_collision(model, data)
    floor = model.geom("floor").id
    others = [c for c in data.contact[: data.ncon] if floor not in (c.geom1, c.geom2)]
    assert others == []
    assert np.isfinite(data.site_xpos[model.site("isfr_tcp").id]).all()
