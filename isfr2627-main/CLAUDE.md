# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this
repository.

## What this repository is

Student-facing materials for **Intelligent Systems for Robotics** (ISFR), a postgraduate module.
It holds the `isfr` Python package, the Webots project, runnable examples, and one micro-project
per teaching week. Lectures, slides and notes are on the course website, not here.

This repository is generated. Do not expect to find the course's planning documents, the lecture
sources, or exercise solutions in it.

## Commands

```bash
# Python environment (venv + requirements.txt; not uv, not poetry)
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Webots environment -- needed to run Webots itself or build isfr_bridge (the
# C++ controller). NOT needed to run your own Python: isfr.robot talks to
# isfr_bridge over ZeroMQ and never imports `controller`.
source scripts/webots-env.sh

# Build isfr_bridge, the C++ controller every world runs. `webots <world>` from
# a sourced shell does this automatically.
./scripts/build-bridge.sh

# Tests and lint
pytest
ruff check .
```

## Webots

Webots **R2025a**. On macOS it installs at `/Applications/Webots.app`.

- `webots` and `webots-controller` are **not on `PATH`** by default. `scripts/webots-env.sh` adds
  the install directory and defines a `webots` shell function that builds `isfr_bridge` before
  launching. On macOS it calls the GUI binary by absolute path, because Webots derives its install
  directory from `argv[0]`: a bare `webots some.wbt` makes it fall back to `$HOME` and Qt aborts
  with `Could not find the Qt platform plugin "cocoa" in ""`.
- **Webots does not compile a controller on world open.** The "Try to compile the C/C++ source
  code" line it prints is advice, not an action. A world opened with no bridge runs the
  `<generic>` controller, and every `isfr.robot` call then times out with nothing pointing at the
  cause. Build it with `./scripts/build-bridge.sh`, or launch through the `webots` function, which
  refuses to open a world if the build fails.
- `WEBOTS_HOME` is **mandatory** to launch Webots or build `isfr_bridge`.
- Nothing here imports the Webots `controller` Python module, and neither should your code.
  `isfr.robot` talks to `isfr_bridge` over ZeroMQ. `controller` is not on PyPI and there is nothing
  to add to `requirements.txt` for it.
- **PROTOs are fetched from GitHub, not local.** R2025a ships no PROTO files. The two development
  worlds reference PROTOs by full `https://` URL pinned to `R2025a`. Do not switch them to the
  `webots://` scheme. Opening one of them needs network once; PROTOs then cache under the Webots
  cache directory and later opens are offline. `isfr_apartment.wbt` instead uses the PROTOs vendored
  under `webots/protos/`, generated from upstream; do not edit them. It opens with no network.

## The `isfr` package

`scripts/webots-env.sh` locates the repository root, exports it as `ISFR_HOME`, and puts it on
`PYTHONPATH` so `import isfr` works from any directory. There is deliberately **no**
`pyproject.toml`, `setup.py`, or `pip install -e .`.

- `isfr/__init__.py` stays **free of submodule imports**, so `import isfr` never pulls in Webots,
  torch, or ultralytics.
- **Resolve repository paths in Python from `isfr.__file__`, never from `ISFR_HOME`.** The
  environment variable is for humans. Using it in code creates a second source of truth, and with
  two checkouts present it can disagree with `PYTHONPATH`.
- A root `conftest.py` prepends the repository root to `sys.path`, so bare `pytest` finds `isfr`.
  `tests/` is a real package so it wins over the top-level `tests` package `ultralytics` installs.
- `isfr/bus.py`, `isfr/robot.py` and `isfr/odometry.py` are the client side of `isfr_bridge`'s
  ZeroMQ bus. None imports `controller`. `isfr/bus.py` is pure transport. `isfr/robot.py` is the
  one place robot semantics live: differential drive, the gripper verbs, joint-limit clamping,
  wheel odometry, and `time()`/`sleep()`, which schedule against the **simulation clock**, never
  wall-clock time. The bridge itself sets the motor setpoints it is told to and publishes raw
  sensor readings, and carries no robot logic.
- `isfr/skills/` is the skill layer. A skill is an option: `can_start` / `step(obs)` / `is_done`
  returning a success-or-failure `Termination`, plus PDDL-shaped `Atom`s for preconditions and
  effects. `base.py` is that contract and nothing else, with no robot and no I/O. `registry.py`
  resolves a skill by name, importing its module only on `load()`. Concrete skills are their own
  modules, never imported by `isfr/skills/__init__.py`, so `import isfr.skills` stays free of torch
  and the Webots client. A skill reaches the robot only through `isfr.robot` and waits on
  `robot.wait_for_sample()` once per tick. It never advances the simulator itself.

Three worlds exist: `webots/worlds/isfr_devices.wbt`, a minimal TIAGo world with a worktop and a
can for exercising every device, `webots/worlds/isfr_motor_test.wbt`, TIAGo on a bare floor for
characterising the wheels, arm joints and gripper without collisions, and
`webots/worlds/isfr_apartment.wbt`, the fetch scenario's world: Webots' stock apartment with its
decor removed, every door open, two `BeerBottle`s, two static `Pedestrian`s and TIAGo.

`webots/controllers/isfr_bridge/` is provided infrastructure. Do not edit it. cppzmq and
nlohmann/json are vendored header-only into `vendor/`; libzmq is vendored on macOS and expected
from `apt install libzmq3-dev` on Linux.

## Exercises

Each week's exercise is one directory, `exercises/NN-kebab-name/`, with starter code and a
`README.md` ending in a **Self Check** list of conditions you can verify unaided.

**Micro-projects accumulate but never chain.** Each one runs from the inputs it provides. What is
shared across weeks is only the fixed contracts: the `Skill` interface in `isfr/skills/base.py`,
the `Atom` shape, and the ontology base namespace. File formats, directory layout, how a policy is
loaded, and how a plan step finds its skill are yours to design. Reconciling those choices is the
final project.

`data/reference/week-NN/` holds the instructor's own artifact for each week, published after that
week's deadline. Nothing loads it automatically.

`data/apartment/world.json` holds the apartment's objects, walls, doorways and regions in the world
frame, for the stub detector. From week 6, `data/apartment/` also holds the reference map of the
whole apartment, `map.ttl`, one approach pose per place in `approach.csv`, and `beliefs.ttl`, the
stub's groundings from every approach pose. `world.json` and `approach.csv` hold world coordinates
and never enter a graph.

The week 6 exercise, `exercises/06-classical-planning/`, generates a PDDL domain from the skill
registry and a problem from that map and belief graph. `SkillSpec.plannable` marks the skills that
become actions. Its `out/` directory is generated and ignored by git. The platform's own generator,
`isfr/planning/`, arrives with week 7.

## Style

- Tabs for indentation in HTML and CSS; 4 spaces in Python.
- `ruff` for lint and format, `pytest` for tests.
