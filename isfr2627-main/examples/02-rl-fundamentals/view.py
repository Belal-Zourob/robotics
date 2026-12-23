"""Watch the CartPole policy as it was at each checkpoint.

main.py --watch keeps a copy of the policy at every checkpoint. Once training
has finished, it runs each copy for one episode from the same start and
animates them side by side. They run afterwards on purpose: sampling an
action draws from the torch generator that training uses, so episodes run
between checkpoints would change the training that follows, and the table
with it.
"""

from typing import NamedTuple

import gymnasium as gym
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from stable_baselines3.common.utils import set_random_seed

TRACK = 2.4  # CartPole-v1 ends the episode when the cart passes this, in m
TILT = 12.0  # ... or when the pole leans further than this, in degrees
POLE = 1.0  # m, twice CartPole-v1's half-length
STRIDE = 2  # draw every second step: 0.04 s a frame, so the GIF plays in real time


class Episode(NamedTuple):
    x: np.ndarray  # cart position, m
    theta: np.ndarray  # pole angle from upright, rad, positive leaning right
    ending: str


def rollout(policy, seed=0):
    """One episode, sampling actions as the table's scores do. Seeded, so repeatable."""
    set_random_seed(seed)
    env = gym.make("CartPole-v1")
    obs, _ = env.reset(seed=seed)
    states = [obs]
    while True:
        action, _ = policy.predict(obs, deterministic=False)
        obs, _, terminated, truncated, _ = env.step(action)
        states.append(obs)
        if terminated or truncated:
            break
    states = np.array(states)
    steps = len(states) - 1
    if truncated:
        ending = f"balanced all {steps} steps"
    elif abs(np.degrees(states[-1, 2])) > TILT:
        ending = f"pole fell at step {steps}"
    else:
        ending = f"cart left the track at step {steps}"
    return Episode(states[:, 0], states[:, 2], ending)


def animate(episodes, titles, path=None):
    """One panel per episode. Opens a window, or saves a GIF to `path`."""
    fig, axes = plt.subplots(1, len(episodes), figsize=(2.6 * len(episodes), 1.9))
    axes = np.atleast_1d(axes)
    wedge = np.radians(np.linspace(-TILT, TILT, 12))
    parts = []
    for ax, title in zip(axes, titles):
        ax.set_xlim(-TRACK - 0.3, TRACK + 0.3)
        ax.set_ylim(-0.25, 1.45)
        ax.set_aspect("equal")
        ax.axis("off")
        ax.set_title(title, fontsize="small")
        ax.plot([-TRACK, TRACK], [0, 0], color="0.6", lw=1)
        ax.plot([-TRACK, -TRACK], [-0.1, 0.1], color="0.6", lw=1)
        ax.plot([TRACK, TRACK], [-0.1, 0.1], color="0.6", lw=1)
        (sector,) = ax.fill([], [], color="0.9")
        cart = plt.Rectangle((0, 0), 0.5, 0.3, color="0.2")
        ax.add_patch(cart)
        (pole,) = ax.plot([], [], lw=3, color="0.2", solid_capstyle="round")
        label = ax.text(0, -0.2, "", ha="center", va="top", fontsize="small")
        parts.append((sector, cart, pole, label))

    def draw(frame):
        for (sector, cart, pole, label), episode in zip(parts, episodes):
            last = len(episode.x) - 1
            step = min(frame * STRIDE, last)
            x, theta = episode.x[step], episode.theta[step]
            pivot = 0.3
            sector.set_xy(
                np.c_[
                    np.r_[x, x + POLE * np.sin(wedge), x],
                    np.r_[pivot, pivot + POLE * np.cos(wedge), pivot],
                ]
            )
            cart.set_x(x - 0.25)
            pole.set_data(
                [x, x + POLE * np.sin(theta)], [pivot, pivot + POLE * np.cos(theta)]
            )
            if step == last:
                colour = "tab:green" if "balanced" in episode.ending else "tab:red"
                pole.set_color(colour)
                label.set_text(episode.ending)
            else:
                label.set_text(f"{step * 0.02:.1f} s")

    # Hold the final frame for a second so every ending can be read.
    frames = -(-max(len(e.x) for e in episodes) // STRIDE) + 25
    animation = FuncAnimation(fig, draw, frames=frames, interval=20 * STRIDE)
    fig.tight_layout()
    if path is None:
        plt.show()
    else:
        animation.save(path, writer=PillowWriter(fps=1000 // (20 * STRIDE)))
    plt.close(fig)
