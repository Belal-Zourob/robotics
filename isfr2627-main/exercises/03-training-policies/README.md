# 03 — Design two learning problems on TIAGo

## Lokale oplossing en volledige training (Windows)

`design.py` en de drie evaluatiefuncties in `main.py` zijn ingevuld. De lokale
workflow `run_local.py` voert placement-training (200.000 stappen), vergelijking
op 200 scènes, tolerance op 100 scènes, de docking-baseline, docking-training
(1.800.000 stappen) en de docking-evaluatie op 200 episodes uit.

**De volledige run is op 28 november 2026 al gestart, met vier workers.**
Start hem niet nogmaals zolang de status `running` is. Hij draait als een
achtergrondproces op deze computer; Webots is voor deze stappen niet nodig.
Laat de computer aan en wakker zolang je hem wilt laten trainen. Voortgang
bekijken vanuit de repositorymap:

```powershell
Get-Content exercises/03-training-policies/out/training-status.json
Get-Content exercises/03-training-policies/out/train-placement.log -Tail 10 -Wait
```

Ctrl+C stopt hier alleen het bekijken van het log. Wanneer de fase wisselt,
lees je het log van die fase: bijvoorbeeld `train-docking.log`. Er wordt
ongeveer iedere vijf minuten een policy-checkpoint opgeslagen, en nogmaals
aan het einde. PPO maakt volledige rollouts af; daardoor kan het werkelijke
aantal stappen iets boven het gevraagde aantal liggen.

Als een stap faalt, staat `failed` met de fout in `training-status.json`;
lees dan het betreffende log. Een nieuwe volledige run start trainingen van
voren af aan en overschrijft hun uitvoer. Het is geen checkpoint-resume.

De definitieve policies komen in de repositorymap:
`placement-policy.zip` en `docking-policy.zip`. De losse `smoke-...`-policies
in `out/` zijn uitsluitend technische proefruns en horen niet bij de einddemo.
Alle evaluaties bewaren ruwe metingen als JSON in `out/`. Na een volledige
geslaagde lokale run verschijnen de meettabellen onderaan `RESULTS.md`.
De status `complete` slaat op de lokale run, niet op de nog te doen Webots-proeven.

Voor een nieuwe volledige run, pas als de huidige klaar is:

```powershell
.\.venv\Scripts\python exercises/03-training-policies/run_local.py --workers 4
```

### Daarna in Webots testen

Wacht hiervoor op de eindpolicies. Open de wereld voor de gewenste start:

| Start | Wereld |
|---|---|
| A | `webots/worlds/isfr_placement.wbt` |
| B | `webots/worlds/isfr_placement_B.wbt` |
| C | `webots/worlds/isfr_placement_C.wbt` |

TIAGo gebruikt controller `isfr_bridge`. Druk op Play voordat je Python start.
Reset/herlaad de wereld vóór elke proef zodat de opgegeven start weer klopt.

```powershell
$env:PYTHONPATH = (Get-Location).Path
.\.venv\Scripts\python exercises/03-training-policies/main.py webots-placement --start A
# Lees eerst translation en rotation uit de scene tree; herlaad dan de wereld.
.\.venv\Scripts\python exercises/03-training-policies/main.py webots-chain --start A
```

Herhaal met B en C in hun eigen wereld. Placement kiest een plek waar de arm
het blikje kan bereiken; docking rijdt daar nauwkeurig naartoe. Dit is nog
geen volledige ophaalopdracht. De oorspronkelijke opdracht en criteria volgen.

You design the learning problem for two pieces of the fetch system, train
them in MuJoCo, and measure what survives the move to Webots. Placement
chooses where the base should stand so that the arm can reach the can.
Docking drives the last metre to that pose. For each, you decide what the
robot is rewarded for, and for placement also what it observes. The actions
and the training loops are given.

Everything except two commands runs without Webots. Record your results in
`RESULTS.md` as you go. Its tables are the hand-in.

## Task

**Part 1. Placement.** Placement is one decision per episode. The robot
scans once, proposes a base pose, and is scored on whether inverse
kinematics reaches the can from there. In `design.py`, write `observe`,
`OBSERVATION_SPACE` and `reward`. The action is fixed: three numbers in
[-1, 1] that `isfr.envs.base.action_to_pose` turns into a stand-off
distance, an approach bearing, and a heading error from facing the can.
Build the observation only
from what the robot can sense, since the same function runs in Webots.

Choose a pose the arm reaches without stretching, at least 10 cm from
every obstacle (`isfr.envs.base.CLEARANCE_MARGIN`). In Webots the base
stops 3 to 10 cm from the pose it was sent to, so a pose that only just
clears the table can end against it, and a pose at the edge of reach can
end out of it. The verdict reports both for the pose the base reached:
`standoff`, its distance from the can, and `clearance`, the nearest
distance from the robot, arm tucked, to any obstacle. A reward of 1 for
any reachable pose stands the base about 0.97 m from the can, near the
arm's limit.

You may also refine the policy's pose classically.
`isfr.envs.base.slide_in` keeps the pose's approach bearing and heading
and moves it in towards the can, to the nearest stand-off that inverse
kinematics accepts with 10 cm clearance, with every stand-off 10 cm
further in accepted too. It checks each candidate without moving the
robot, at a few milliseconds each. Whether your placement uses it is your
decision. `webots-placement` and `webots-chain` take `--slide-in`.

Then write `evaluate_placement` in `main.py`. It scores the policy on 200
fresh scenes and reports:

- the success rate with its 95% interval (use the Wilson score interval,
  which stays inside 0 to 100% where the normal approximation does not),
- the rate split by the number of walls in the scene,
- the same success rate and the median time per decision with each of
  your policy's proposals passed through `slide_in`,
- the classical sampler's success rate and median time per decision, on
  the same scenes, once as it is and once with `nearest=True`, which tries
  all 64 samples and keeps the accepted pose the base reaches with the
  least driving,
- on the scenes your policy, your policy with `slide_in`, and both
  samplers all solved, the median distance and turning from the start to
  each one's pose, its median
  stand-off from the can, and how many of its poses come within 10 cm of
  an obstacle. `isfr.envs.base.travel` computes the distance and turning
  for one pose. A median over each
  one's own successes would credit your policy with easy scenes and leave
  out the hard ones only the sampler solves.

Reset the scene with the same seed before each sampler runs. An attempt
leaves the arm where inverse kinematics put it, and that changes the next
solve.

Compare your design with the naive one in the week's example, which sees
only the can's position and is rewarded 1 for success and 0 otherwise.
Trained with `train-placement`'s defaults, it solved 161 of 200 scenes
with `--seed 0` and again with `--seed 1` (80.5%, 95% interval 74.5 to
85.4%), with two different policies. A run with the same seed and number
of workers repeats exactly. The same count for two seeds is chance: on
earlier runs two seeds differed by 5 scenes, which is the noise between
runs. Your `RESULTS.md` says whether your design's interval
separates from the naive one's, and why. There is no success threshold for
part 1.

Finally, run your policy in Webots from the three start poses, A, B and C.
Record the pose it proposed, the pose reached by odometry, the pose read
from the scene tree, and the verdict.

**Part 2. Docking.** Docking is many decisions per episode, one every
96 ms. The robot must stop within 5 cm and 5° of the placement pose, next to
the table. Training starts from `goto_empty.zip`, a policy that already
drives to a goal on an empty floor to within 10 cm and 10°. Its
observation and actions are fixed by `isfr.envs.goto`: 64 lidar beams, the
goal in the robot's frame, and the previous action. You write
`docking_reward` in `design.py`.

Write `evaluate_docking` and score `goto_empty.zip` before you train. Then
train with `train-docking` and score your policy on the same 200 episodes.
Report the success, collision and timeout rates for both.

Write `tolerance`. It measures how far the robot can miss a placement pose
before the arm can no longer reach the can: moved by 0, 5, 10 and 20 cm,
and turned by 5 and 10°.

In Webots, `webots-chain` drives from each start with your docking policy. A
goal further than 1.5 m away is first approached with `drive_to` to a pose
0.8 m short of it, but every start here is closer, so the policy drives the
whole way.
The policy's goal is re-anchored at every step to the table, whose pose is
fitted to its legs in the lidar scan. Run it from each start, and compare
it with part 1's trials, where `drive_to` drove all the way.

End part 2 with a paragraph in `RESULTS.md` that works out what your
reward makes optimal. Price the three ways an attempt can end: success, a
collision, and giving up. Running out of time is not an ending in training.
The environment reports it after 312 steps as truncated, and PPO then adds
γ times the critic's value of the last observation, as if the episode went
on. A policy that gives up therefore pays your cost per step c without end,
discounted, which is about L = c/(1 − γ) whatever the episode length. With
γ = 0.99, as in `goto_empty.zip`, L is 100c. A reward you pay on the
truncated step itself still arrives, once, at a step the policy cannot
foresee, since its observation holds no clock. Say which ending your reward
makes cheapest when success looks unlikely, and what a policy that has
learned this would do. Work it out from the reward, not from training. In
1.8 million steps, a reward can hold a trap that has not yet shown.

## How the provided training loop works

Both loops run on several workers. Each worker is a separate process with
its own MuJoCo simulation and its own random scenes, so the policy sees
several episodes at once. By default the loops use half your CPU cores.
`--workers` changes that.

`train-placement` uses SAC. Every placement episode is a single step, so
each transition the workers produce is a complete episode. SAC keeps all of
them in a replay buffer and learns from random batches of 256, one batch
per transition. It starts learning after 1000 transitions and stops after
`--steps` transitions, 200 000 by default. Most of the time goes into
learning, not into the workers, so more workers barely shorten it. On the
instructor's laptop, 4 workers took about 10 minutes. A slower laptop takes
longer and trains the same amount.
During training, the can's position carries 2 cm of noise and each lidar
range 1 cm, because the robot's estimate of where things are is never exact.

`train-docking` uses PPO and continues from `goto_empty.zip`. The network
and its settings come from that file, while the reward is yours. PPO
collects 12 288 steps across the workers, updates the network on them in
ten passes of batches of 512, then discards them and collects again. The
number of steps per update is fixed, so fewer workers collect longer
rollouts each. With 1024 steps per worker, 4 workers made updates a third
of the size `goto_empty.zip` was trained with, and the policy ended worse
than it started. The learning rate is lowered from the 3e-4 stored in
`goto_empty.zip` to 1e-4. At 3e-4, two seeds of the instructor's reward
ended at 69.0% and 56.5% in evaluation; at 1e-4 the same seeds ended at
78.0% and 71.0%, and a third at 80.0%. Most of the difference is
timeouts. Training uses the simulator's exact pose. Evaluation uses
odometry and a goal anchored to the table's legs, as the robot has in
Webots.

`train-docking` stops after `--steps` environment steps, 1.8 million by
default. Here the workers' simulation takes most of the time, so more
workers take less time. On the instructor's laptop, 4 workers took 35
minutes.

Both loops save the policy every five minutes and at the end. After each
chunk of training they print the elapsed time, the steps taken, and how the
last 100 training episodes across all workers ended: the success rate for
placement, and the success, collision and timeout rates for docking.

```
    14 s      12288 steps  last 73 episodes: success  47%, collision  29%, timeout  25%
```

These are training rates, not an evaluation. The policy samples its
actions to explore, training adds sensor noise, and docking trains on the
exact pose, so they read differently from `eval-docking`. Use them to
follow a run, not to judge it. In the instructor's three runs, the
training success rate moved between 54% and 85% after the first 350 000
steps. In evaluation, two runs rose at every checkpoint, from 61.5% and
62.5% at 600 000 steps to 80.0% and 78.0% at the end. The third scored
76.0% at 1.2 million steps and ended at 71.0%.
Evaluate the final file. A
dip is not evidence that your reward is wrong, and a good final score is not
evidence that it is right.

Evaluation is yours to write. Score with `model.predict(obs,
deterministic=True)`, and reset each episode with `seed=EVAL_SEED + i`, so
that two policies, or a policy and the sampler, meet the same scenes.

## Run it

From the repository root:

```
PYTHONPATH=. python3 exercises/03-training-policies/main.py train-placement
PYTHONPATH=. python3 exercises/03-training-policies/main.py eval-placement
PYTHONPATH=. python3 exercises/03-training-policies/main.py eval-docking
PYTHONPATH=. python3 exercises/03-training-policies/main.py train-docking
PYTHONPATH=. python3 exercises/03-training-policies/main.py eval-docking --policy docking-policy.zip
PYTHONPATH=. python3 exercises/03-training-policies/main.py tolerance
```

The policy files, `placement-policy.zip` and `docking-policy.zip`, are
written to the directory you run from.

The two Webots commands need the start's world open and running, from a
shell that has sourced `scripts/webots-env.sh`:
`webots/worlds/isfr_placement.wbt` for start A, `isfr_placement_B.wbt` for
B and `isfr_placement_C.wbt` for C. Pass the same letter to `--start`.

```
PYTHONPATH=. python3 exercises/03-training-policies/main.py webots-placement --start A
PYTHONPATH=. python3 exercises/03-training-policies/main.py webots-chain --start A
```

Each prints the proposed pose and the pose reached by odometry, both in the
world frame. Then read the Tiago node's translation and rotation in the
scene tree, before you reload. The rotation is an axis and an angle. With
the axis `0 0 1` the angle is the yaw, and with `0 0 -1` it is minus the
yaw.

## Expected outcome

`eval-placement` prints your rate with its interval, the rates for 0, 1
and 2 walls, and a rate and time for each sampler, each with its distance
and turning. On the instructor's laptop, both samplers solved all 200
scenes, the first accepted pose in a median of 13 ms and the nearest in
about 220 ms. The instructor's policy solved 168. On the 168 scenes all
three solved, its poses lay a median 1.10 m and 67° of turning away, the
first sampler's 1.72 m and 133°, and the nearest sampler's 1.09 m and 50°.
Yours are measured on your own policy's scenes and will differ.

`eval-docking` on `goto_empty.zip`, with each episode seeded
`EVAL_SEED + i`, gives 39.0% success, 32.0% collision and 29.0% timeout. If
yours differs, check your seeding before anything else. A reward that pays
for progress raises success by at least 10 points after the default 1.8
million steps. The instructor's reward reached 78.0%, 71.0% and 80.0% on
three seeds, with 18.5%, 21.0% and 19.0% collision and 3.5%, 8.0% and 1.0%
timeout. An earlier reward reached 74.0%, with 9.0% timeout. Reaching +10
shows the fine-tune ran. It does not show the
reward is sound: at this budget, a reward with a trap in it can score as
well.

`tolerance` on 100 scenes gives about 90% for the unmoved pose, falling to
about 55% at 20 cm. A turn of 10° costs only a few points.

The Webots trials have no expected values. They vary from run to run, even
with the simulation stepped in lockstep with your script.

## What to notice

Look at what the fixed action already contains. It places the robot
relative to the can, so every pose it can propose stands 0.3 to 1.2 m
from the can and faces it to within 45°. Work out how much of the problem that leaves for
the observation. Then compare the time per decision: one forward pass of
the network, against the sampler's inverse kinematics solves. Compare how
far your policy sends the robot, how far it turns it, and how close to the
can it stands, with the nearest sampler. The sampler keeps the pose with
the least travel, which tends to lie at the far edge of reach. Work out
what your reward trades between travel and standing close.

In part 2, watch all three outcomes, not only success. The training loop
prints them as it runs, and your evaluation reports them after. Compare
what your reward pays for each. If one way to fail is much cheaper than another,
a policy that trains long enough will find the cheaper one, even when 1.8
million steps is not long enough to show it.

The tolerance numbers say how precisely docking has to arrive. Compare them
with the 5 cm and 5° docking is trained to. Notice too that the unmoved
pose does not always succeed, though the sampler accepted it. Find out
why.

## Self Check

These are targets for checking your own work, not pass marks.

- [ ] `train-placement` and `train-docking` each save a policy file and
      print the training time.
- [ ] `eval-placement` prints your rate on 200 scenes with its 95%
      interval, the rate for each wall count, and both samplers' rates and
      median times per decision on the same scenes, and the median
      distance and turning of all three on the scenes all three solved.
- [ ] `RESULTS.md` says whether your placement design's 95% interval
      separates from the naive one's, and why.
- [ ] `eval-docking` gives 39.0% success for `goto_empty.zip`.
- [ ] After the default 1.8 million steps, your docking policy succeeds at
      least 10 points above `goto_empty.zip` on the same 200 episodes. This
      shows the fine-tune ran, not that the reward is sound.
- [ ] `tolerance` prints a rate for each of the six cases.
- [ ] Every table in `RESULTS.md` is filled. The Webots rows have no
      threshold.
- [ ] Your docking paragraph prices success, a collision and giving up
      under your reward, and names the ending it makes cheapest when
      success is unlikely.
- [ ] Nothing needs Webots except `webots-placement` and `webots-chain`.

After the deadline, the instructor's own placement and docking policies
appear in `data/reference/week-03/`, with a note on how they were produced.
Read it once you are done.
