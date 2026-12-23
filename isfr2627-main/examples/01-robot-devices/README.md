# 01 — Robot devices

Everything the platform gives you, in one script: drive the base, read a
camera frame, move the arm to a commanded configuration, close the gripper.
All of it through `isfr.robot`, with no Webots import anywhere.

This is what week 1's lecture demonstrates live. Read it before the lab —
the micro-project in `exercises/01-introduction/` composes these same calls
into a task.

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

   The world's TIAGo runs `isfr_bridge` as its controller automatically; no
   separate step is needed to start it.

   The first open needs network: Webots R2025a ships no PROTO files and fetches
   the world's `EXTERNPROTO` dependencies from GitHub, caching them under
   `~/Library/Caches/Cyberbotics/Webots`. Later opens work offline.

2. In a **different** shell — plain `venv`, `webots-env.sh` never sourced,
   `WEBOTS_HOME` unset — run the example:

   ```
   python3 -m venv .venv && source .venv/bin/activate
   pip install -r requirements.txt
   PYTHONPATH=. python3 examples/01-robot-devices/main.py
   ```

   `PYTHONPATH=.` (run from the repository root) is needed because
   `python3 <script>.py` puts the script's own directory on `sys.path`, not
   the current directory — so plain `python3 examples/01-robot-devices/main.py`
   fails with `ModuleNotFoundError: No module named 'isfr'` even from the
   repository root. Sourcing `scripts/webots-env.sh` is not an alternative
   fix here: it requires a working `WEBOTS_HOME`, which is exactly what this
   example exists to show is unnecessary for student Python.

Running it exactly this way — a plain venv, `scripts/webots-env.sh` never
sourced, `WEBOTS_HOME` unset — is also how the platform's own P1.1
done-condition is checked. Student Python never needs a Webots install.

## Sync mode

`python3 examples/01-robot-devices/main.py --sync` runs the *same* script —
only `robot.sync(True)` is added at the top. `robot.sleep()` waits in
simulation time regardless of mode: free-running it blocks for fresh
samples, in sync mode it calls `robot.step()` until the sim clock has
advanced far enough. In sync mode the simulator advances one basic time step
per `step()` and nothing else, so a command sequence and the sensor readings
it produces are reproducible run to run — this is the mode evaluation and
tests use. Every sensor read after a `step()` is pinned to that tick: it
returns that tick's sample, and reading the same topic twice in one tick
returns the same value rather than blocking. The default free-running mode
is closer to how a deployed controller sees the robot.

Simulation time is the only clock either mode schedules against. Run the
world faster or slower than realtime and the script still drives the robot
the same distance and holds the gripper closed for the same one second of
*simulated* time.

## Self Check

- Prints a device count and the world's basic time step in milliseconds.
- The robot visibly drives forward in the Webots window for about a second.
- Prints a camera frame shape of `(480, 640, 4)` and dtype `uint8`.
- The arm visibly moves; every entry in the printed joint results is `"ok"`.
- The gripper visibly closes, stops, prints a finger position, then opens.
- Runs to completion with no `BridgeError`.
- Running it twice from the same world state prints the same pose under
  `--sync`; changing the Webots simulation speed does not change the pose.

## Where this goes

`pose()` here is wheel odometry, not ground truth. The week 1 micro-project
drives a closed path and asks you to compare what odometry claims with where
the robot visibly is. That gap is what weeks 4 and 8 exist to close.
