# Week 2 reference

Published after the week 2 deadline.

Week 2's micro-project produces a trained policy and a twenty-episode run of
the skill wrapped around it. This directory holds the instructor's own.

`pendulum-policy.zip` is a SAC policy for `Pendulum-v1`, trained for 10 000
steps from seed 0 with stable-baselines3's `MlpPolicy` and its default
hyperparameters. Training took 49 s, the figure the week 2 notes carry.

    sha256  04775c4f21c99f2df2202089e5e0ba78da1d6ede97eac138a92023a22a765aec

`verdicts.txt` holds the printed verdict and reason for every episode of
`--run`, `--run-untrained` and `--baseline`, twenty episodes each, run on
2026-10-12 under Python 3.14.7, stable-baselines3 2.9.0 and gymnasium 1.3.0.

The trained policy and the energy-shaping controller each succeed 20 times
out of 20, and the random policy succeeds 0 times out of 20. The classical
controller needs the pendulum's mass, length and gravity, and all three are
known here. Nothing in the apartment comes with such a model, which is the
lecture's argument for learning.

The verdicts also show what the success condition costs. It holds when the
angle stays within 0.2 rad and the rate within 1.0 rad/s for 20 consecutive
ticks. Those three numbers are a modelling choice, and the symbolic effect
`(upright ?pend)` hides them. A policy that looks worse than this one may
only be meeting a stricter condition.

Adopting what is here is a deliberate choice. Nothing in this directory is
required to complete any later week, and no later week reads it.
