import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

from isfr.envs.base import Pose, SceneInfo, TableBox, Verdict
from isfr.envs.goto import Transition


def load(name, filename):
    spec = importlib.util.spec_from_file_location(
        name, Path(__file__).with_name(filename)
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


design = load("placement_design", "design.py")
exercise = load("placement_exercise", "main.py")


def test_observation_preserves_obstacles_and_encodes_periodic_heading():
    scan = {
        "ranges": [None] * 65,
        "angle_min": -2.094395,
        "angle_max": 2.094395,
        "angle_increment": 4.18879 / 64,
    }
    scene = SceneInfo(np.array([1, 0, 0.8]), TableBox(1.5, 0, math.pi, 1, 1, 0.7))
    empty = design.observe(scan, scene)
    scan["ranges"][32] = 0.15
    obstacle = design.observe(scan, scene)
    assert design.OBSERVATION_SPACE.contains(empty)
    assert design.OBSERVATION_SPACE.contains(obstacle)
    assert np.min(obstacle[:64]) < np.min(empty[:64])
    wrapped = SceneInfo(scene.obj, TableBox(1.5, 0, -math.pi, 1, 1, 0.7))
    np.testing.assert_allclose(obstacle, design.observe(scan, wrapped), atol=1e-6)


def test_unreachable_infinite_residual_has_finite_penalty():
    verdict = Verdict(False, False, math.inf, Pose(0, 0, 0))
    assert math.isfinite(design.reward(verdict))
    safe = Verdict(True, False, 0, Pose(0, 0, 0), standoff=0.75, clearance=0.2)
    unsafe = Verdict(True, False, 0, Pose(0, 0, 0), standoff=0.75, clearance=0)
    assert design.reward(safe) > design.reward(unsafe)


def transition(**kwargs):
    values = {
        "before": Pose(1, 0, 0),
        "after": Pose(1, 0, 0),
        "action": np.zeros(2),
        "speed": 0,
        "nearest": math.inf,
        "success": False,
        "collided": False,
        "timed_out": False,
    }
    return Transition(**(values | kwargs))


def test_timeout_is_not_terminal_reward_and_collision_is_worse_than_waiting():
    idle = design.docking_reward(transition())
    assert design.docking_reward(transition(timed_out=True)) == idle
    assert design.docking_reward(transition(collided=True)) < idle / (1 - 0.99)
    assert design.docking_reward(transition(success=True)) > 0
    assert design.docking_reward(transition(after=Pose(0.9, 0, 0))) > idle


def test_wilson_boundaries_and_known_baseline():
    assert exercise.wilson(0, 200)[0] == 0
    assert exercise.wilson(200, 200)[1] == 100
    assert exercise.wilson(161, 200) == pytest.approx((74.4559, 85.3945), abs=0.02)
    with pytest.raises(ValueError):
        exercise.wilson(0, 0)


def test_sampler_trace_retains_selected_verdict_without_extra_ik_call():
    class Backend:
        calls = 0

        def execute(self, pose):
            self.calls += 1
            return Verdict(self.calls == 1, False, 0, pose, standoff=0.8, clearance=0.2)

    backend = Backend()
    trace = exercise.SamplerTrace(backend)
    pose = Pose(1, 0, 0)
    trace.execute(pose)
    assert trace.verdicts[pose].success
    assert backend.calls == 1
