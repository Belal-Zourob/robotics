"""A deliberately minimal observation and reward for tests that need an env
but test something else. They are not a design anyone should train with."""

import gymnasium as gym
import numpy as np

OBJECT_ONLY_SPACE = gym.spaces.Box(-np.inf, np.inf, (3,), np.float32)


def object_only(scan, scene):
    return np.asarray(scene.obj, dtype=np.float32)[:3]


def success_only(verdict):
    return float(verdict.success)


def placement_env(backend, **noise):
    from isfr.envs.base import PlacementEnv

    return PlacementEnv(backend, object_only, success_only, OBJECT_ONLY_SPACE, **noise)
