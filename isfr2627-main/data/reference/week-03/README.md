# Week 3 reference

Published after the week 3 deadline.

Week 3's micro-project trains two policies, one that proposes a base pose for
grasping a can on a table and one that drives the base onto a proposed pose.
This directory holds the instructor's own, the two the week 3 demonstrations
have used since 2026-10-04.

`placement-policy.zip` proposes the pose. Its observation includes the table,
and its reward pays success 1 to 3 by stand-off, charges 0.2 per metre and
radian travelled, and scores a pose inside the margin as a collision. Seed 0,
200 000 steps, four workers. It succeeds 89.0% of the time and stands a median
0.79 m from the can, close enough that the arm still reaches after a 5 cm and
3 degree arrival error.

    sha256  44d39aeb3b2c3025913d73b8c61e4a82edca20036552a95704b114a213618ac5

`docking-policy.zip` drives the base. It is seed 0 at 8 million steps of an
overnight run of three seeds, four workers each, on 2026-10-03. It scores
73.0% on 200 episodes and 70.5% on 999, with a 95% interval of 67.6 to 73.2.
Measured again on 1000 episodes it scores 70.9% from anywhere and 82.4% when
it starts lined up, against 77.7% for the classical law it replaces. In
Webots it docked from two of the three demonstration starts and timed out
from the third. It was chosen over a seed scoring 72.1% on 999 because that
one timed out from all three.

    sha256  7bfe697a87dd5987a5fad6371cb7f8c1e9dbe95b0f3edb2ee98f7e95c7e6c9d0

Docking's published policy is not the best one measured. Its learning rate
changed to 1e-4 on 2026-10-07, after this policy was trained. A candidate at
the new rate, seed 2 at 1.8 million steps, scored 80.0% on 200 episodes
against 73.0% for this one on the same 200. It has not been rescored on 999
episodes and has not run in Webots, so it is not published.

Some week 3 figures predate a fix to the training world and are not repeated
in this directory. MuJoCo marked every geom compiled with an identity
quaternion as sharing its body's frame, then ignored the rotation the scene
asked for, so each wall, clutter box, table top and table leg sat at heading
0 in physics and in the lidar alike. Both policies here were trained after
that fix. Earlier ones were not, and are not published. The lecture's
evidence on when to give up, 29 million steps and a collapse from 43% to 0%
under an eight-hour timeout, was measured in the faulty world and has not
been repeated.

Load `placement-policy.zip` with `SAC.load` and `docking-policy.zip` with `PPO.load`.
The two were trained with different algorithms, and loading either with the other class
raises an `AttributeError` rather than a clear message.

The navigation policy is not in this directory, because you already have it. `go-to` ships
its policy at `data/policies/go-to.zip`, and the skill loads that file itself. It is PPO,
fine-tuned among obstacles from the empty-floor policy and then trained for 90 more minutes
on the base model recalibrated against Webots. The week 3 notes carry its scores and name the
clutter scene where it fails.

    sha256  eefdb1a807eb57165c5a8b688ed338fb4ed85e70303806030261b5673258a46e

Adopting what is here is a deliberate choice. Nothing in this directory
loads automatically. If your own training did not converge, point your later
work at these files yourself.
