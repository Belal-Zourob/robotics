"""Draw the episodes main.py runs. Provided, not part of the task.

`Recorder` wraps the environment your skill is given, so it sees only what
the pendulum did and the verdict your skill returned. It never reads your
thresholds. main.py uses it for `--plot` and `--watch`.
"""

from typing import NamedTuple

import gymnasium as gym
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

# Gravity adds up to 15 sin(theta) to the angular acceleration and the motor
# at most 6, so the motor can hold the rod only where sin(theta) < 0.4.
HOLDABLE = float(np.degrees(np.arcsin(0.4)))


class Episode(NamedTuple):
    theta: np.ndarray  # degrees from upright, one per tick
    rate: np.ndarray  # rad/s
    torque: np.ndarray  # the torque that produced each sample; 0 at reset
    verdict: object  # the Termination the skill returned


class Recorder(gym.Wrapper):
    """Keeps every observation and torque since the last reset."""

    def __init__(self, env):
        super().__init__(env)
        self.trace = []

    def reset(self, **kwargs):
        obs, info = self.env.reset(**kwargs)
        self.trace = [(obs, 0.0)]
        return obs, info

    def step(self, action):
        obs, *rest = self.env.step(action)
        self.trace.append((obs, float(np.asarray(action).ravel()[0])))
        return (obs, *rest)

    def take(self, verdict):
        """The episode since the last reset, ending at the verdict."""
        if not self.trace:
            raise RuntimeError(
                "the skill never reset the environment it was given, so there "
                "is nothing to draw; step the env passed to SwingUpSkill.__init__"
            )
        obs = np.array([o for o, _ in self.trace])
        torque = np.array([u for _, u in self.trace])
        self.trace = []
        theta = np.degrees(np.arctan2(obs[:, 1], obs[:, 0]))
        return Episode(theta, obs[:, 2], torque, verdict)


def _colour(verdict):
    return "tab:green" if verdict.outcome.value == "success" else "tab:red"


def _broken_at_wrap(theta):
    """NaN where the angle wraps from +180 to -180, so no line crosses the plot."""
    theta = theta.astype(float)
    theta[1:][np.abs(np.diff(theta)) > 180] = np.nan
    return theta


def plot(episodes, path):
    """Angle and rate against ticks, one line per episode, ending at the verdict."""
    fig, (ax_theta, ax_rate) = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
    ax_theta.axhspan(-HOLDABLE, HOLDABLE, color="0.9")
    ax_theta.text(
        2, HOLDABLE + 4, f"motor can hold within {HOLDABLE:.0f} deg", fontsize="small"
    )
    for episode in episodes:
        ticks = np.arange(len(episode.theta))
        colour = _colour(episode.verdict)
        ax_theta.plot(ticks, _broken_at_wrap(episode.theta), color=colour, lw=1)
        ax_rate.plot(ticks, episode.rate, color=colour, lw=1)
        ax_theta.plot(ticks[-1], episode.theta[-1], "o", color=colour, ms=4)
        ax_rate.plot(ticks[-1], episode.rate[-1], "o", color=colour, ms=4)
    ax_theta.set_ylabel("angle from upright (deg)")
    ax_theta.set_ylim(-185, 185)
    ax_theta.set_yticks([-180, -90, 0, 90, 180])
    ax_rate.set_ylabel("rate (rad/s)")
    ax_rate.set_xlabel("tick (0.05 s)")
    ax_theta.set_title("green: success, red: failure, dot: the tick is_done decided")
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def animate(episodes, path=None, columns=4):
    """The rods themselves, one panel per episode. Opens a window, or saves a GIF."""
    rows = -(-len(episodes) // columns)
    fig, axes = plt.subplots(rows, columns, figsize=(2.2 * columns, 2.4 * rows))
    axes = np.atleast_1d(axes).ravel()
    wedge = np.radians(np.linspace(-HOLDABLE, HOLDABLE, 20))
    rods, labels = [], []
    for ax in axes[: len(episodes)]:
        ax.set_xlim(-1.2, 1.2)
        ax.set_ylim(-1.2, 1.2)
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        ax.fill(np.r_[0, np.sin(wedge), 0], np.r_[0, np.cos(wedge), 0], color="0.9")
        (rod,) = ax.plot([], [], lw=4, color="0.2", solid_capstyle="round")
        ax.plot(0, 0, "o", color="0.2")
        rods.append(rod)
        labels.append(ax.set_title("", fontsize="small"))
    for ax in axes[len(episodes) :]:
        ax.set_visible(False)

    def draw(tick):
        for rod, label, episode in zip(rods, labels, episodes):
            last = len(episode.theta) - 1
            angle = np.radians(episode.theta[min(tick, last)])
            rod.set_data([0, np.sin(angle)], [0, np.cos(angle)])
            if tick >= last:
                rod.set_color(_colour(episode.verdict))
                label.set_text(f"{episode.verdict.outcome.value} at tick {last}")
            else:
                label.set_text(f"tick {tick}  u = {episode.torque[tick]:+.1f}")
        return rods + labels

    # Hold the final frame for a second so the last verdict can be read.
    frames = max(len(e.theta) for e in episodes) + 20
    animation = FuncAnimation(fig, draw, frames=frames, interval=50)
    fig.tight_layout()
    if path is None:
        plt.show()
    else:
        animation.save(path, writer=PillowWriter(fps=20))
    plt.close(fig)
