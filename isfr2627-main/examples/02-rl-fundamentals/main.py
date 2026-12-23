"""Train CartPole with PPO, and watch it happen.

This is the script run live in the week 2 lecture. It trains a policy from
nothing to a perfect score in a few seconds, printing what it can do at
checkpoints along the way.

Every checkpoint is scored by sampling the policy, which is what
`deterministic=False` means below. An untrained network still has a
preferred action in every state, and taking it always can balance the pole
for a surprisingly long time: scored deterministically, this policy reads
377 before it has learned anything. Sampled, it reads 25, close to the 19
of coin flips, which is what an untrained policy is worth.

There is no robot here on purpose. Week 2 is about the method; week 3 puts
it on a robot.

Run from the repository root:

    PYTHONPATH=. python3 examples/02-rl-fundamentals/main.py
    PYTHONPATH=. python3 examples/02-rl-fundamentals/main.py --watch

--watch then animates the policy as it was at each checkpoint (view.py).
"""

import argparse
import copy
import time

import gymnasium as gym
from stable_baselines3 import PPO
from stable_baselines3.common.evaluation import evaluate_policy
from stable_baselines3.common.monitor import Monitor

CHECKPOINTS = (0, 5_000, 10_000, 25_000)


def score(model, env):
    return evaluate_policy(model, env, n_eval_episodes=20, deterministic=False)


def scoring_env():
    env = Monitor(gym.make("CartPole-v1"))
    # Sampled scoring draws from the torch generator that training uses, so
    # unseeded evaluation episodes would change every checkpoint after them.
    # Seeding them once makes the whole run, table included, repeat exactly.
    env.reset(seed=0)
    return env


def train(env, report=print):
    """Train from nothing, scoring and keeping a copy of the policy at each checkpoint."""
    model = PPO("MlpPolicy", "CartPole-v1", verbose=0, seed=0)
    snapshots = []
    trained = 0
    for target in CHECKPOINTS:
        if target > trained:
            model.learn(total_timesteps=target - trained, reset_num_timesteps=False)
            trained = target
        mean, std = score(model, env)
        report(f"{trained:>8}  {mean:>12.1f}  {std:>6.1f}")
        snapshots.append(copy.deepcopy(model.policy))
    return model, snapshots


def main():
    parser = argparse.ArgumentParser(description="Train CartPole with PPO.")
    parser.add_argument(
        "--watch",
        action="store_true",
        help="after training, animate the policy as it was at each checkpoint",
    )
    args = parser.parse_args()

    env = scoring_env()
    print(f"{'steps':>8}  {'mean reward':>12}  {'std':>6}")
    started = time.perf_counter()
    model, snapshots = train(env)
    print(f"\n{CHECKPOINTS[-1]} steps in {time.perf_counter() - started:.1f}s")

    model.save("cartpole-policy")
    reloaded = PPO.load("cartpole-policy")
    mean, _ = score(reloaded, env)
    print(f"saved, reloaded, still scores {mean:.1f}")

    obs, _ = env.reset(seed=0)
    for _ in range(5):
        action, _ = reloaded.predict(obs, deterministic=True)
        obs, _, terminated, truncated, _ = env.step(action)
        print(f"  cart at {obs[0]:+.3f}, pole at {obs[2]:+.3f} rad")
        if terminated or truncated:
            break

    if args.watch:
        import view

        titles = [f"{steps:,} steps".replace(",", " ") for steps in CHECKPOINTS]
        view.animate([view.rollout(policy) for policy in snapshots], titles)


if __name__ == "__main__":
    main()
