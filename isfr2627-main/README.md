# Intelligent Systems for Robotics (ISFR)

Course materials for a semester-length postgraduate module on building robots that combine
**symbolic reasoning** -- classical planning, knowledge graphs, ontologies -- with **learned and
perceptual components** such as object detection and reinforcement learning.

The through-line is *symbol grounding*: how a stream of pixels and sensor readings becomes a
symbolic state a planner can reason over, and how the resulting plan gets executed and monitored
back in the world.

This repository holds the code you run. Lectures, slides and notes are on the course website.
Everything here runs against the [Webots](https://cyberbotics.com/) simulator.

## Contents

| Path | What it is |
|---|---|
| `isfr/` | The course Python package: the robot client, the skill layer, test helpers |
| `webots/` | Webots project: worlds, protos, and `isfr_bridge`, the C++ controller every world runs |
| `examples/` | Runnable demos, one directory per lecture topic |
| `exercises/` | Micro-projects, one directory per week |
| `data/reference/` | The instructor's own artifact for each week, published after that week's deadline |
| `project/` | Final project brief, rubric, and starter code |
| `scripts/` | Environment helpers |
| `tests/` | The course test suite -- run it with `pytest` |

New material appears here each week. Run `git pull` at the start of a week.

## Setup

You need [Webots R2025a](https://cyberbotics.com/) to run the simulator itself, and Python 3.10+.

The repository is on the KU Leuven GitLab, which signs you in through the university's single
sign-on. Cloning over HTTPS therefore does not work, so clone over SSH. Add an SSH key to your
GitLab account first, following [GitLab's guide](https://docs.gitlab.com/user/ssh/). Without
one, the clone fails with `Permission denied (publickey)`.

```bash
git clone git@gitlab.kuleuven.be:u0129795/isfr2627.git && cd isfr2627

python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

That is the whole setup: `isfr.robot` talks to the simulator over ZeroMQ (`isfr_bridge`,
`webots/controllers/`) rather than importing Webots' own `controller` module, so nothing here needs
`WEBOTS_HOME` or a Webots-blessed Python.

Verify the installation:

```bash
pytest
```

All tests should pass, and none of them needs Webots or a network connection. If `import isfr`
fails, the `isfr` package is not installed on purpose -- it lives in this checkout and is found via
`PYTHONPATH`. Either run Python from the repository root, or source `scripts/webots-env.sh`, which
prepends it.

Sourcing the script also exports `ISFR_HOME`, pointing at the repository root. It is there for
convenience (`cd $ISFR_HOME`) and for diagnosing setup problems. If you have more than one copy of
the repository, an `ISFR_HOME` left over in your shell profile can point at the other one.

## Running the simulator

The Webots side needs `WEBOTS_HOME` and a compiled `isfr_bridge` -- the C++ controller every world
runs. Both are handled by sourcing the environment script and launching Webots through it:

```bash
source scripts/webots-env.sh
webots webots/worlds/isfr_devices.wbt
```

The `webots` function builds `isfr_bridge` first (Webots does not compile controllers itself) and
will not open the world if that build fails -- a world with no bridge looks like it started, but
every `isfr.robot` call then times out. Build it on its own with `./scripts/build-bridge.sh`.

This is the only part of the course that needs `WEBOTS_HOME` or a C++ toolchain. Everything in
`examples/` and `exercises/` talks to the running simulator over ZeroMQ and needs neither.

## Exercises

Each week's micro-project is one directory under `exercises/`. Read its `README.md`, edit the
starter code, and check your work against the **Self Check** list at the end. The micro-projects do
not chain: each one runs from the inputs it provides, so a week that goes badly does not block the
next one.

After each deadline, the instructor's own artifact for that week appears in
`data/reference/week-NN/`, with a README describing how it was produced and what to notice about
it. Read it once you are done.
