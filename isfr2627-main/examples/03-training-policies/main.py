"""Base placement end to end, with a deliberately naive design.

The week 3 example. It shows how the pieces of `isfr.envs` fit together:
a backend, an observation, a reward, the environment, a training run and
an evaluation. The design choices in it are the weakest that still run.
The observation is the object's position and nothing else, so the policy
cannot see the table's edges, the walls or the clutter. The reward is 1
for a reachable pose and 0 otherwise, so a near miss teaches nothing.
Designing better ones is the micro-project.

Run from the repository root:

    PYTHONPATH=. python3 examples/03-training-policies/main.py
    PYTHONPATH=. python3 examples/03-training-policies/main.py --webots

The first trains SAC for 10 000 steps, about two minutes, on the MuJoCo backend and scores it
on 100 fresh scenes next to the classical sampler. The second needs
webots/worlds/isfr_placement.wbt open and running: the classical sampler
chooses a pose, checking candidates on the kinematic model without moving
the robot, and drive_to takes the real base there.
"""

import argparse
import math
import time

import gymnasium as gym
import numpy as np

from isfr.envs.base import (
    PlacementEnv,
    Pose,
    TableBox,
    action_to_pose,
    sample_placement,
)
from isfr.envs.mujoco_env import MujocoBackend

STEPS = 10_000
EVAL_SCENES = 100
EVAL_SEED = 10_000

# The naive design. Both are what the micro-project replaces.
OBSERVATION_SPACE = gym.spaces.Box(-np.inf, np.inf, (3,), np.float32)


def observe(scan, scene):
    return np.asarray(scene.obj, dtype=np.float32)[:3]


def reward(verdict):
    return 1.0 if verdict.success else 0.0


def make_env(seed):
    return PlacementEnv(MujocoBackend(seed=seed), observe, reward, OBSERVATION_SPACE)


def train(steps):
    from stable_baselines3 import SAC

    env = make_env(seed=0)
    model = SAC("MlpPolicy", env, learning_starts=500, verbose=0, seed=0)
    start = time.monotonic()
    model.learn(steps)
    print(f"trained {steps} steps in {time.monotonic() - start:.0f} s")
    return model


def evaluate(model):
    """The policy and the classical sampler on the same fresh scenes."""
    env = make_env(seed=EVAL_SEED)
    rng = np.random.default_rng(0)
    learned, classical, times = 0, 0, []
    for i in range(EVAL_SCENES):
        obs, _ = env.reset(seed=EVAL_SEED + i)
        action, _ = model.predict(obs, deterministic=True)
        learned += env.step(action)[4]["is_success"]
        # The same scene for the sampler: the object in the start frame.
        backend = env.backend
        obj = backend.start.inverse().apply(backend.layout.obj)
        t = time.perf_counter()
        pose, _ = sample_placement(backend, obj, rng)
        times.append(time.perf_counter() - t)
        classical += pose is not None
    print(f"learned:   {learned}/{EVAL_SCENES} scenes")
    print(
        f"classical: {classical}/{EVAL_SCENES} scenes, "
        f"median {1000 * float(np.median(times)):.0f} ms per decision"
    )


# isfr_placement.wbt, start A: the can and the table, in the robot's frame.
WORLD_CAN = (1.66, 0.0, 0.801)
WORLD_TABLE = TableBox(1.9, 0.0, 0.0, 0.6, 0.8, 0.74)


def webots():
    from isfr.envs.webots_env import WebotsBackend
    from isfr.robot import Robot

    rng = np.random.default_rng(0)
    with Robot() as robot:
        backend = WebotsBackend(robot, WORLD_CAN, WORLD_TABLE)
        backend.new_scene()
        scene = backend.scene
        # drive_to drives straight at the pose and cannot go round the
        # table, so approach from the robot's side: bearings within 60
        # degrees of the robot's own, seen from the can.
        robot_bearing = math.atan2(-WORLD_CAN[1], -WORLD_CAN[0])
        for tries in range(1, 65):
            a = rng.uniform(-1.0, 1.0, 3)
            a[1] = (robot_bearing + rng.uniform(-1.0, 1.0) * math.radians(60)) / math.pi
            pose = action_to_pose(a, np.array(WORLD_CAN))
            scene.set_base(pose)
            if not scene.base_collides() and scene.reach(WORLD_CAN).q is not None:
                break
        else:
            print("the sampler found no pose in 64 tries")
            return
        print(f"sampler: pose {pose} after {tries} tries, checked without moving")
        verdict = backend.execute(pose)
        a = verdict.achieved
        print(
            f"drive_to reached {Pose(a.x, a.y, a.yaw)} by odometry, "
            f"{math.hypot(a.x - pose.x, a.y - pose.y):.3f} m from the pose"
        )
        print(f"verdict at the pose reached: success {verdict.success}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--webots", action="store_true", help="run in Webots")
    parser.add_argument("--steps", type=int, default=STEPS)
    args = parser.parse_args()
    if args.webots:
        webots()
    else:
        evaluate(train(args.steps))


if __name__ == "__main__":
    main()
