"""Deliver the order in task.json, with an optional fault.

python -m project.main [--webots] [--fault detour|kitchen|closed|gone|grasp|all]

Without --webots everything is pretended, in seconds. With it, the robot really drives
in Webots, finds the drink with its camera, grasps it and puts it on the table, and
the faults are real: boxes, a missing bottle, a bottle that slides away.
"""

from __future__ import annotations

import argparse
import logging
import sys
from datetime import datetime
from pathlib import Path

from project.execution import Result, execute
from project.knowledge import load_knowledge, load_order
from project.simulation import SimulatedWorld
from project.state import State

SINK_EDGE = "kitchen_door__sink_place"
KITCHEN = (SINK_EDGE, "kitchen_door__round_table_place")
LOUNGE = "sofa2_place__lounge_opening"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--task", type=Path, default=Path(__file__).with_name("task.json")
    )
    parser.add_argument(
        "--fault", choices=("detour", "kitchen", "closed", "gone", "grasp", "all")
    )
    parser.add_argument("--webots", action="store_true", help="really drive")
    args = parser.parse_args()
    # One log per run, kept as evidence. Git ignores every runs/ directory.
    runs = Path(__file__).with_name("runs")
    runs.mkdir(exist_ok=True)
    file = (
        runs
        / f"{datetime.now():%Y-%m-%d-%H%M%S}-{args.fault or 'normal'}{'-webots' * args.webots}.log"
    )
    logging.basicConfig(
        level=logging.INFO,
        format="%(message)s",
        handlers=[logging.StreamHandler(), logging.FileHandler(file, "w")],
    )

    kg = load_knowledge()
    order = load_order(args.task, kg)
    state = State(kg, order)
    world = {
        None: {},
        "detour": {"shut": (SINK_EDGE,)},
        "kitchen": {"shut": KITCHEN},
        "closed": {"shut": (*KITCHEN, LOUNGE)},
        "gone": {"gone": order.drinks[:1]},
        "grasp": {"fail": {"grasp": 1}},
        "all": {"gone": order.drinks},
    }[args.fault]
    if args.webots:
        result = _in_webots(state, args.fault)
    else:
        result = execute(state, SimulatedWorld(state, **world).make_skill)
    return 0 if result.delivered else 1


def _in_webots(state: State, fault: str | None) -> Result:
    from isfr.robot import Robot
    from project.drive import BOXES, TAKEN, places, start_at
    from project.skills import WebotsSkills
    from project.view import tell
    from project.webots import tuck

    start = str(state.order.start).split("#")[1]
    start_at(places()[start], BOXES.get(fault, ()), TAKEN.get(fault, ()))
    with Robot(timeout_ms=5000) as robot:
        robot.scan(timeout_ms=8000)  # the lidar starts later than the clock
        tuck(robot)
        make = WebotsSkills(robot, state.kg, tell).make_skill
        if fault == "grasp":
            make = _nudged(make)
        return execute(state, make)


def _nudged(make):
    """The drink slides aside just before the hand closes for the first time."""
    from project.drive import nudge

    nudged = []

    def make_skill(step):
        if step.skill == "grasp" and not nudged:
            nudged.append(step)
            nudge("DRINK_1")
        return make(step)

    return make_skill


if __name__ == "__main__":
    sys.exit(main())
