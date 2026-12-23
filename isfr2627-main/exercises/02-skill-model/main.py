"""Week 2 micro-project: wrap a learned policy in the skill contract.

Train a policy on Pendulum-v1, then make it a Skill: an initiation set, a
policy, and a termination that tells success from failure. Declare what it
needs and what it achieves as PDDL-shaped Atoms, and register it beside the
built-in skills so it can be resolved by name.

Run from the repository root:

    PYTHONPATH=. python3 exercises/02-skill-model/main.py --train
    PYTHONPATH=. python3 exercises/02-skill-model/main.py --run
    PYTHONPATH=. python3 exercises/02-skill-model/main.py --run-untrained

Add --plot or --watch to either run to draw its episodes (view.py).

No Webots, no world, no simulator. See README.md.
"""

import argparse
import time
from pathlib import Path

import gymnasium as gym
import numpy as np

from isfr.skills.base import Atom, Skill, Termination
from isfr.skills.catalogue import default_registry
from isfr.skills.registry import SkillSpec

TRAIN_SEED = 0
EVAL_SEED = 1000
ANGLE_LIMIT = np.deg2rad(12)
RATE_LIMIT = 0.8
HOLD_TICKS = 20  # Pendulum steps are 0.05 s: one continuous second.


def angle_of(obs):
    """Radians from vertical. Pendulum-v1 gives (cos, sin, rate), not theta."""
    cos_theta, sin_theta, _ = obs
    return float(np.arctan2(sin_theta, cos_theta))


def train(path):
    """Train a policy on Pendulum-v1 and save it to `path`.

    Use SAC. It reaches a working swing-up in 10 000 steps, about 50 s on
    a laptop. The week 2 notes page explains why PPO is the wrong choice
    for this task.
    """
    import torch
    from stable_baselines3 import SAC

    torch.set_num_threads(1)
    env = gym.make("Pendulum-v1")
    try:
        model = SAC("MlpPolicy", env, seed=TRAIN_SEED, device="cpu", verbose=0)
        print("Training SAC: 10,000 steps, seed 0, CPU...", flush=True)
        model.learn(total_timesteps=10_000)
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        model.save(path)
        print(f"saved policy: {path}")
    finally:
        env.close()


def load_policy(path):
    """Load what train() saved, as a function from an observation to a torque."""
    import torch
    from stable_baselines3 import SAC

    torch.set_num_threads(1)
    model = SAC.load(path, device="cpu")
    return lambda obs: model.predict(obs, deterministic=True)[0]


class SwingUpSkill(Skill):
    """Swing the pendulum up and hold it there.

    Gymnasium never terminates Pendulum-v1. It truncates at 200 steps,
    always, so there is no `terminated` flag to forward. What counts as
    success is yours to define, and so is what counts as failure.
    """

    name = "swing-up"

    def __init__(self, policy, env=None, budget=200, seed=EVAL_SEED):
        if not isinstance(budget, int) or budget <= 0:
            raise ValueError("budget must be a positive integer")
        self.policy = policy
        self.env = env if env is not None else gym.make("Pendulum-v1")
        self.budget = budget
        self.seed = seed
        self.episode = 0

    def reset(self):
        """Draw a start state. Read the README before writing this one."""
        # Keep even initially upright samples: they must still demonstrate
        # one second of balance. Do not bias evaluation by rejecting them.
        self.obs, _ = self.env.reset(seed=self.seed + self.episode)
        self.episode += 1
        self.ticks = 0
        self.held_ticks = 0
        self.terminated = self.truncated = False

    def sense(self):
        """Whatever can_start, step and is_done need to read."""
        facts = {Atom("pendulum-ready")}
        if self.held_ticks >= HOLD_TICKS:
            facts.add(Atom("balanced"))
        return {
            "observation": self.obs.copy(),
            "ticks": self.ticks,
            "held_ticks": self.held_ticks,
            "terminated": self.terminated,
            "truncated": self.truncated,
            "facts": frozenset(facts),
        }

    def can_start(self, state):
        """The initiation set: when may this skill be started at all?"""
        return (
            Atom("pendulum-ready") in state["facts"]
            and np.isfinite(state["observation"]).all()
            and not state["terminated"]
            and not state["truncated"]
        )

    def step(self, obs):
        """One tick of the policy. Issues a command; returns nothing."""
        action = np.asarray(self.policy(obs["observation"]), dtype=np.float32)
        if action.shape != self.env.action_space.shape or not np.isfinite(action).all():
            raise ValueError("Policy must return one finite torque with shape (1,)")
        action = np.clip(action, self.env.action_space.low, self.env.action_space.high)
        self.obs, _, self.terminated, self.truncated, _ = self.env.step(action)
        self.ticks += 1
        balanced = (
            abs(angle_of(self.obs)) <= ANGLE_LIMIT and abs(self.obs[2]) <= RATE_LIMIT
        )
        self.held_ticks = self.held_ticks + 1 if balanced else 0

    def is_done(self, state):
        """Termination.succeeded(...), Termination.failed(...), or RUNNING."""
        # Reading a verdict never advances the hold counter. Repeated reads
        # of the same sensor sample must not manufacture a successful hold.
        if state["held_ticks"] >= HOLD_TICKS:
            return Termination.succeeded(
                f"balanced for {HOLD_TICKS} ticks: angle <= 12 deg, rate <= {RATE_LIMIT} rad/s"
            )
        if state["ticks"] >= self.budget or state["truncated"]:
            return Termination.failed(
                f"tick budget exhausted at {state['ticks']} ticks (limit {self.budget}); "
                f"held {state['held_ticks']}/{HOLD_TICKS} ticks"
            )
        if state["terminated"]:
            return Termination.failed(
                "environment terminated before balance was achieved"
            )
        return Termination.RUNNING


def spec(module=__name__):
    """The symbolic annotation: what this skill needs, and what it achieves.

    `module` is threaded through so `implementation` names a module that can
    actually be imported. Run as a script, this file is `__main__`.
    """
    return SkillSpec(
        name="swing-up",
        preconditions=(Atom("pendulum-ready"),),
        effects=(Atom("balanced"),),
        learned=True,
        implementation=f"{module}:SwingUpSkill",
        summary="swing up and demonstrate a continuous second of balance",
    )


def evaluate(skill, episodes=20, recorder=None):
    successes = 0
    recorded = []
    for episode in range(episodes):
        verdict = skill.run_to_completion(max_ticks=skill.budget + 5)
        print(
            f"  episode {episode + 1:2d}: {verdict.outcome.value:7s}  {verdict.reason}"
        )
        successes += verdict.outcome.value == "success"
        if recorder is not None:
            recorded.append(recorder.take(verdict))
    print(f"{successes}/{episodes} succeeded")
    return recorded


def run(skill_class, policy, name, args):
    """Evaluate, then draw the same episodes if --plot or --watch asked for it."""
    if not (args.plot or args.watch):
        skill = skill_class(policy)
        try:
            evaluate(skill)
        finally:
            skill.env.close()
        return
    import view

    recorder = view.Recorder(gym.make("Pendulum-v1"))
    try:
        episodes = evaluate(skill_class(policy, env=recorder), recorder=recorder)
    finally:
        recorder.close()
    if args.plot:
        view.plot(episodes, f"pendulum-{name}.png")
        print(f"wrote pendulum-{name}.png")
    if args.watch:
        view.animate(episodes[:8])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--train", action="store_true", help="train a policy and save it"
    )
    parser.add_argument(
        "--run", action="store_true", help="run the trained skill, 20 episodes"
    )
    parser.add_argument(
        "--run-untrained", action="store_true", help="run a random policy, 20 episodes"
    )
    parser.add_argument(
        "--plot", action="store_true", help="save the episodes run as a picture"
    )
    parser.add_argument(
        "--watch", action="store_true", help="animate the first eight episodes run"
    )
    parser.add_argument(
        "--policy", default="pendulum-policy", help="where the policy is saved"
    )
    args = parser.parse_args()

    if args.train:
        started = time.perf_counter()
        train(args.policy)
        print(f"trained in {time.perf_counter() - started:.0f}s")

    registry = default_registry()
    registry.register(spec())
    skill_class = registry.load("swing-up")
    print(f"registry.load('swing-up') -> {skill_class.__name__}")

    if args.run:
        run(skill_class, load_policy(args.policy), "run", args)
    if args.run_untrained:
        action_space = gym.spaces.Box(-2.0, 2.0, shape=(1,), dtype=np.float32, seed=0)
        run(skill_class, lambda obs: action_space.sample(), "run-untrained", args)


if __name__ == "__main__":
    main()
