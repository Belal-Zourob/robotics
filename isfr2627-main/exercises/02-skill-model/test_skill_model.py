"""Check termination semantics separately from the quality of a learned policy."""

import importlib.util
import sys
from pathlib import Path

import gymnasium as gym
import numpy as np
import pytest

from isfr.skills.base import Atom, Outcome
from isfr.skills.registry import Registry

module_spec = importlib.util.spec_from_file_location(
    "pendulum_exercise", Path(__file__).with_name("main.py")
)
exercise = importlib.util.module_from_spec(module_spec)
sys.modules[module_spec.name] = exercise
module_spec.loader.exec_module(exercise)


class SequenceEnv:
    """Scripted observations isolate the success criterion from control."""

    action_space = gym.spaces.Box(-2.0, 2.0, shape=(1,), dtype=np.float32)

    def __init__(self, observations, truncate_at=200):
        self.observations = observations
        self.truncate_at = truncate_at

    def reset(self, seed=None):
        self.index = 0
        return np.array([1.0, 0.0, 0.0]), {}

    def step(self, action):
        obs = self.observations[min(self.index, len(self.observations) - 1)]
        self.index += 1
        return np.array(obs), 0.0, False, self.index >= self.truncate_at, {}


def skill_for(observations, **kwargs):
    return exercise.SwingUpSkill(
        lambda obs: np.zeros(1), env=SequenceEnv(observations), **kwargs
    )


def test_initially_upright_still_requires_hold_and_changes_symbolic_state():
    registry = Registry()
    registry.register(exercise.spec(module_spec.name))
    assert registry.load("swing-up") is exercise.SwingUpSkill
    skill = skill_for([[1, 0, 0]])
    skill.reset()
    before = skill.sense()
    assert skill.can_start(before)
    assert set(registry.spec("swing-up").preconditions) <= before["facts"]
    assert not set(registry.spec("swing-up").effects) & before["facts"]
    for _ in range(exercise.HOLD_TICKS - 1):
        skill.step(skill.sense())
    for _ in range(50):
        assert skill.is_done(skill.sense()).outcome is Outcome.RUNNING
    skill.step(skill.sense())
    assert skill.is_done(skill.sense()).outcome is Outcome.SUCCESS
    assert Atom("balanced") in skill.sense()["facts"]


@pytest.mark.parametrize("observation", [[1, 0, 3], [0, 1, 0]])
def test_fast_pass_or_large_angle_is_not_balance(observation):
    skill = skill_for([observation], budget=30)
    result = skill.run_to_completion()
    assert result.outcome is Outcome.FAILURE
    assert "tick budget" in result.reason
    assert skill.ticks == 30


def test_hold_must_be_consecutive_and_reset_clears_history():
    skill = skill_for([[1, 0, 0]] * 19 + [[0, 1, 0]] + [[1, 0, 0]] * 20)
    result = skill.run_to_completion()
    assert result.outcome is Outcome.SUCCESS
    assert skill.ticks == 40
    skill.reset()
    assert skill.held_ticks == skill.ticks == 0
    assert Atom("balanced") not in skill.sense()["facts"]


def test_truncation_is_failure_not_automatic_success():
    skill = skill_for([[0, 1, 0]], budget=300)
    result = skill.run_to_completion()
    assert result.outcome is Outcome.FAILURE
    assert skill.ticks == 200
    assert "tick budget" in result.reason


def test_success_on_final_tick_counts():
    skill = skill_for([[1, 0, 0]], budget=exercise.HOLD_TICKS)
    assert skill.run_to_completion().outcome is Outcome.SUCCESS


def test_repeatable_start_states_without_rejecting_upright_samples():
    skills = [exercise.SwingUpSkill(lambda obs: np.zeros(1)) for _ in range(2)]
    try:
        for _ in range(3):
            for skill in skills:
                skill.reset()
            np.testing.assert_array_equal(skills[0].obs, skills[1].obs)
    finally:
        for skill in skills:
            skill.env.close()
