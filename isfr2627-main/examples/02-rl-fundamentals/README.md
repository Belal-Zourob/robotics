# 02 — RL fundamentals

Trains a policy on `CartPole-v1` with PPO, scoring it at four checkpoints
along the way, then saves it, reloads it and scores it again. The whole run
takes under ten seconds.

This is the script the week 2 lecture runs live. There is no robot in it.
Week 2 teaches the method, and week 3 puts it on a robot.

## Run it

```
PYTHONPATH=. python3 examples/02-rl-fundamentals/main.py
```

`PYTHONPATH=.` from the repository root is required. `python3 <script>.py`
puts the script's own directory on `sys.path`, not the current one, so the
bare form fails with `ModuleNotFoundError: No module named 'isfr'` no
matter where you start it.

The script writes `cartpole-policy.zip` into the directory you run it from.
That name is in `.gitignore`.

## Expected outcome

```
   steps   mean reward     std
       0          25.1    17.2
    5000          47.2    27.3
   10000         191.3    40.9
   25000         500.0     0.0

25000 steps in 7.7s
saved, reloaded, still scores 500.0
```

Every run prints the same table, because training and the evaluation
episodes are both seeded. Only the time depends on your machine. A
different CPU or library version can change the other figures as well.

## What you should see

The first row is an untrained policy. Its network is random, so it scores
25, close to choosing actions by coin flip, which scores 19.0 ± 7.8 on this
task. The climb from there to 500 is the whole demonstration, and it costs
under ten seconds and 25 000 steps of experience.

500.0 is the maximum. `CartPole-v1` truncates at 500 steps and pays 1.0 per
step, so a policy that never drops the pole scores exactly 500.

The standard deviation matters as much as the mean. At 5 000 steps the
policy averages 47 with a spread of 27, so it balances well sometimes and
fails early often. By 25 000 steps every episode scores 500 and the spread
is zero, which is what a policy that works looks like.

Each checkpoint is scored with `deterministic=False`, meaning the action is
drawn from the policy's distribution. Scored the other way, by always taking
the most likely action, this untrained policy reads 377 rather than 25. An
untrained network still prefers some action in every state, and taking that
action always can hold the pole up for a while by luck. It is worth knowing
that a policy's score depends on how it is evaluated before you trust any
number from one.

## Watch it

```
PYTHONPATH=. python3 examples/02-rl-fundamentals/main.py --watch
```

After the table, a window opens with four carts, one per checkpoint. Each
runs one episode from the same start, sampling its actions as the table's
scores do. Untrained, the pole falls within a second. After 25 000 steps it
stays up for all 500 steps. The grey wedge is 12 degrees either side of
upright. `CartPole-v1` ends the episode when the pole leaves it or the cart
leaves the track.

The episodes run after training has finished, from copies of the policy
kept at each checkpoint. Sampling an action draws from the same random
generator that training uses, so episodes run between checkpoints would
change the training that follows, and the table with it. `view.py` holds
the drawing code.

## Next

`exercises/02-skill-model/` trains a policy on a harder task and then wraps
it in the skill contract, so a planner can dispatch it by name and read what
it achieves.
