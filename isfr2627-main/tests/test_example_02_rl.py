"""examples/02-rl-fundamentals/view.py, exercised with stand-in policies.

The example directory is not a package, so the module is loaded by path.
Nothing is trained here.
"""

import importlib.util
from pathlib import Path

import matplotlib
import pytest

import isfr

VIEW = (
    Path(isfr.__file__).resolve().parent.parent
    / "examples"
    / "02-rl-fundamentals"
    / "view.py"
)


@pytest.fixture(scope="module")
def view():
    matplotlib.use("Agg")
    spec = importlib.util.spec_from_file_location("w2_cartpole_view", VIEW)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Always:
    """Pushes the cart one way every step, which drops the pole quickly."""

    def __init__(self, action):
        self.action = action

    def predict(self, obs, deterministic=False):
        return self.action, None


class Balance:
    """Pushes towards the side the pole leans, which holds it for the full episode."""

    def predict(self, obs, deterministic=False):
        return int(obs[2] + 0.5 * obs[3] > 0), None


def test_a_constant_push_drops_the_pole(view):
    episode = view.rollout(Always(1))
    assert episode.ending.startswith("pole fell at step")
    assert len(episode.x) < 100


def test_a_balancing_policy_lasts_the_episode(view):
    episode = view.rollout(Balance())
    assert episode.ending == "balanced all 500 steps"
    assert len(episode.x) == 501


def test_rollout_is_repeatable(view):
    first, second = view.rollout(Always(0)), view.rollout(Always(0))
    assert (first.x == second.x).all()


def test_animate_writes_a_gif(view, tmp_path):
    episodes = [view.rollout(Always(1)), view.rollout(Always(0))]
    view.animate(episodes, ["push right", "push left"], tmp_path / "cartpole.gif")
    assert (tmp_path / "cartpole.gif").stat().st_size > 0
