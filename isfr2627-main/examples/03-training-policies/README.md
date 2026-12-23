# 03 — Training a robot policy, end to end

Trains a base placement policy on the MuJoCo backend with a deliberately
naive design, then scores it on 100 fresh scenes next to the classical
sampler. The run takes about two minutes. A second mode runs the classical
sampler and `drive_to` on the real base in Webots.

The script shows how the parts of `isfr.envs` fit together: a backend, an
observation function, a reward function, the environment, training and
evaluation. It does not show good choices for the observation or the
reward. Those are yours to design in the micro-project, and this example
is the floor you start from.

## Run it

```
PYTHONPATH=. python3 examples/03-training-policies/main.py
```

`PYTHONPATH=.` from the repository root is required, as in week 2.

For the Webots mode, open `webots/worlds/isfr_placement.wbt` from a shell
that has sourced `scripts/webots-env.sh`, start the simulation, then run:

```
PYTHONPATH=. python3 examples/03-training-policies/main.py --webots
```

## Expected outcome

```
trained 10000 steps in 121 s
learned:   60/100 scenes
classical: 97/100 scenes, median 13 ms per decision
```

Training and evaluation are seeded, so the two score lines repeat on the
same machine. The time depends on your machine. A different CPU or library
version can change the scores as well.

## What you should see

The naive design places the base successfully in 60 of 100 scenes. It sees
only where the object is. It cannot see the table's edges, a wall or a box
on the floor, so it learns an approach that works around most tables and
fails wherever something is in the way. Its reward pays 1 for a reachable
pose and 0 for everything else, so a pose that misses by 2 cm teaches it as
little as a pose on the wrong side of the room.

The classical sampler solves 97 of the same 100 scenes. It tries random
poses around the object and keeps the first one that inverse kinematics
accepts, which takes a median of 13 ms. That is the bar a learned placement
policy has to be measured against. Where learning pays here is in time per
decision: one forward pass of a network, well under a millisecond,
against one or more inverse kinematics solves of about 14 ms each.
Whether that is worth a policy that fails more often is the question the
week asks.

In the Webots mode, the sampler checks its candidates on the kinematic
model without moving the robot, then `drive_to` drives there once.
`drive_to` drives straight at the pose and cannot go round the table, so
the sampler only tries poses on the robot's side of the can. Watch
the last few seconds. `drive_to` reaches the point, then turns in place
onto the heading, and the base pivots about one wheel as it turns. The
distance it prints is measured by odometry, which is itself off by a few
centimetres after a turn like that.

## What to take into the micro-project

- `PlacementEnv(backend, observe, reward, observation_space)` is the whole
  interface. `observe(scan, scene)` gets the lidar scan and a `SceneInfo`
  holding the object's position and the table's box, in the robot's frame.
  `reward(verdict)` gets the backend's verdict on the pose.
- The action is fixed: three numbers in [-1, 1] that `action_to_pose` turns
  into a stand-off distance, an approach bearing and a heading.
- The same environment runs on `WebotsBackend`, unchanged. That is why the
  observation must be built only from what the robot can sense.
