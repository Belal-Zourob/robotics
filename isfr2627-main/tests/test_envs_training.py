"""The training pipeline runs end to end and a saved policy reloads (P1.3a, R8 smoke)."""

import numpy as np
from stable_baselines3 import SAC

from isfr.envs.mujoco_env import MujocoBackend
from tests.env_fixtures import placement_env


def test_training_smoke(tmp_path):
    env = placement_env(MujocoBackend(seed=0), obj_noise=0.02, range_noise=0.01)
    model = SAC("MlpPolicy", env, learning_starts=100, verbose=0, seed=0)
    model.learn(500)
    path = tmp_path / "policy.zip"
    model.save(path)
    loaded = SAC.load(path)
    obs, _ = env.reset(seed=1)
    action, _ = loaded.predict(obs, deterministic=True)
    assert action.shape == (3,) and np.all(np.abs(action) <= 1.0)
