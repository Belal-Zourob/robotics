# 02 — The grasp skill

Resolves the `grasp` and `release` skills through the skill registry, prints
their preconditions and effects, then runs each one to termination against
TIAGo in `isfr_devices.wbt`. This is the P1.2 done-condition: a skill runs
to termination in Webots, and the caller can tell success from failure.

The skills come from `default_registry().load(name)` — resolved by name,
never imported — because that is what the knowledge graph and the planner
will do. Their preconditions and effects are read straight off the spec
with no robot constructed.

## The contract in this run

This example opens the week 2 lecture. It runs the skill contract from the
[week 2 notes](../../site/lectures/02-skill-model.html) on a real robot.
`grasp` has the three parts of an option.

- The initiation set is `can_start`. The finger must be near its open
  limit.
- The policy is `step`. It commands the finger closed once, then records
  the finger position on every tick.
- The termination is `is_done`. It waits until the finger stops moving,
  then reads where it stopped. Short of the stop means an object is held.
  At the stop means the gripper closed on nothing.

The preconditions and effects the script prints are read from the
`SkillSpec` in the registry. The `Grasp` class does not carry them. The
registry names the class by a `"module:attr"` string, so a planner can read
a skill's preconditions and effects without importing it or connecting to a
robot.

## What you should see

`isfr_devices.wbt` has nothing between the gripper's jaws, so:

- **`grasp` terminates in failure** — `gripper closed on nothing`. That is
  the real failure termination (the finger ran to its stop), not an error.
  A failed termination is what triggers replanning later (D2).
- **`release` then terminates in success** — `gripper open`. It runs from
  the closed gripper `grasp` left behind and returns the finger to its open
  limit.

To see `grasp` itself *succeed* you need an object between the jaws. Placing
one there is P1.3's reaching skill — or drop a small solid into the world by
hand in the Webots scene tree, positioned in the open jaws. The success
termination is otherwise exercised in `tests/test_skills.py` against the
fake bridge.

## Run it

Two processes: Webots running the world, and this script talking to it over
the network. They do not share an environment.

1. Start Webots on the development world (needs `WEBOTS_HOME`, so source
   `scripts/webots-env.sh` first — or launch Webots normally and open the
   world from the GUI):

   ```
   source scripts/webots-env.sh
   webots webots/worlds/isfr_devices.wbt
   ```

   The world's TIAGo runs `isfr_bridge` as its controller automatically.

2. In a **different** shell — plain `venv`, `webots-env.sh` never sourced,
   `WEBOTS_HOME` unset — run the example:

   ```
   PYTHONPATH=. python3 examples/02-grasp-skill/main.py
   ```

   `PYTHONPATH=.` (run from the repository root) is needed because
   `python3 <script>.py` puts the script's own directory on `sys.path`, not
   the current one — so plain `python3 examples/02-grasp-skill/main.py` fails
   with `ModuleNotFoundError: No module named 'isfr'` even from the
   repository root.

## Sync mode

`PYTHONPATH=. python3 examples/02-grasp-skill/main.py --sync` runs the same
script with `robot.sync(True)` added. The skill code does not change: a
skill's per-tick wait is `robot.wait_for_sample()`, which blocks for the
next published sample free-running and calls `robot.step()` in sync mode.
The skill never advances the simulator itself — it only waits for the next
control tick.

In sync mode the run is reproducible tick for tick, which is the mode
evaluation and the tests use. The default free-running mode is closer to
how a deployed controller sees the robot.

## Self Check

- Prints `grasp` and `release` with their preconditions and effects before
  connecting to the robot.
- `grasp` runs and prints `FAILURE: gripper closed on nothing`.
- `release` runs and prints `SUCCESS: gripper open`.
- The final line reports the two terminations as `distinguishable`.
- The gripper visibly closes, then opens, in the Webots window.
- Runs to completion with no `BridgeError`, in both default and `--sync`
  mode.

This is a provided skill, written by hand because closing a gripper is a
solved problem. `exercises/02-skill-model/` builds a learned one behind the
same interface.
