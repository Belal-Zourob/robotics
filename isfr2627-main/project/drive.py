"""Drive one route in Webots and measure how far off the robot really ends.

Open webots/worlds/project_apartment.wbt first, then

    python -m project.drive sofa2_place corridor_opening

This starts the simulation over with the robot at the first place. Add --stay to drive
on from where the robot is standing, or --box detour or --box kitchen to put a box in
the way.
"""

from __future__ import annotations

import argparse
import csv
import logging
import math
import sys
import time
from collections.abc import Iterable
from pathlib import Path

import torch
from rdflib import URIRef

from isfr.envs.base import Pose, wrap
from isfr.envs.drive import odometry_pose
from isfr.knowledge.topology import route
from isfr.planning.plans import Step
from isfr.robot import Robot
from isfr.skills.base import Outcome
from project.knowledge import APARTMENT, DATA, load_knowledge
from project.skills import WebotsSkills
from project.view import tell
from project.webots import tuck

TRUTH = Path(__file__).with_name("runs") / "truth.csv"
RESET = TRUTH.with_name("reset")
Box = tuple[float, float, float, float]  # x, y, width, depth, in metres
# The drinks that are taken away for each fault, by their name in the world file.
TAKEN = {"gone": ("DRINK_1",), "all": ("DRINK_1", "DRINK_2")}
# Where a box goes for each fault we show, in world coordinates.
BOXES: dict[str, tuple[Box, ...]] = {
    "detour": ((-2.95, -2.6, 0.9, 0.3),),
    "kitchen": ((-3.89, -3.95, 0.3, 0.9),),
    "closed": ((-3.89, -3.95, 0.3, 0.9), (-9.9, -2.8, 0.3, 0.9)),
}


def places() -> dict[str, Pose]:
    """Where each place really is, in the world. Only for measuring."""
    with (DATA / "approach.csv").open() as file:
        return {
            r["place"]: Pose(float(r["x"]), float(r["y"]), float(r["yaw"]))
            for r in csv.DictReader(file)
        }


def truth(time: float) -> Pose:
    """Where the robot really was at `time`, from the referee in Webots."""
    with TRUTH.open() as file:
        rows = [r for r in csv.DictReader(file) if r["yaw"]]
    row = min(rows, key=lambda r: abs(float(r["time"]) - time))
    return Pose(float(row["x"]), float(row["y"]), float(row["yaw"]))


def bumps(start: float, end: float) -> int:
    """How many times the robot started touching something between two times."""
    with TRUTH.open() as file:
        rows = [r for r in csv.DictReader(file) if r["touching"]]
    hits = [r["touching"] != "0" for r in rows if start <= float(r["time"]) <= end]
    return sum(now and not before for before, now in zip([False, *hits], hits))


def start_at(pose: Pose, boxes: Iterable[Box] = (), taken=()) -> None:
    """Start the simulation over with the robot at `pose`, these boxes in the way and
    these drinks taken away, and wait until it runs. The robot is not told."""
    draft = RESET.with_suffix(".tmp")
    lines = [(pose.x, pose.y, pose.yaw), *boxes, *(("take", name) for name in taken)]
    draft.write_text("\n".join(" ".join(map(str, line)) for line in lines))
    draft.rename(RESET)  # in one go, so the referee never reads half a file
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        time.sleep(0.2)
        if RESET.exists() or not TRUTH.exists():
            continue
        lines = TRUTH.read_text().splitlines()
        if len(lines) > 20:
            return
    RESET.unlink(missing_ok=True)
    raise SystemExit("Webots does not answer. Is project_apartment.wbt running?")


def nudge(drink: str) -> None:
    """Let the referee slide this drink aside, and wait until it did."""
    file = RESET.with_name("nudge")
    draft = file.with_suffix(".tmp")
    draft.write_text(drink)
    draft.rename(file)
    deadline = time.monotonic() + 5
    while file.exists() and time.monotonic() < deadline:
        time.sleep(0.05)


def off(a: Pose, b: Pose) -> str:
    distance = 100 * math.hypot(a.x - b.x, a.y - b.y)
    return f"{distance:.1f} cm, {math.degrees(abs(wrap(a.yaw - b.yaw))):.1f} deg"


def main() -> int:
    logging.basicConfig(format="  %(message)s")
    logging.getLogger("isfr.execution").setLevel(logging.INFO)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("target")
    parser.add_argument("--stay", action="store_true")
    parser.add_argument("--box", choices=BOXES)
    args = parser.parse_args()
    names = (args.source, args.target)
    source, target = (URIRef(APARTMENT + n) for n in names)
    torch.set_num_threads(1)
    if not args.stay:
        start_at(places()[names[0]], BOXES.get(args.box, ()))
    kg = load_knowledge()
    print(
        "route:",
        " ".join(str(e.target).split("#")[1] for e in route(kg, source, target)),
    )
    with Robot(timeout_ms=5000) as robot:
        robot.scan(timeout_ms=8000)  # the lidar starts later than the clock
        if not args.stay:
            tuck(robot)
        skills = WebotsSkills(robot, kg, tell)
        skill = skills.make_skill(Step("navigate-to", (source, target)))
        start = robot.time()
        origin = truth(start).compose(odometry_pose(robot).inverse())
        print("start, off by:", off(truth(start), places()[names[0]]))
        verdict = skill.run_to_completion(max_ticks=skill.max_ticks)
        robot.sleep(1.0)
        end, last = robot.time(), odometry_pose(robot)
    print(f"{verdict.outcome.name} {verdict.reason} in {end - start:.1f} s simulated")
    print("wheels off by:", off(truth(end), origin.compose(last)))
    for place, at, there in skill.arrivals:
        name = str(place).split("#")[1]
        print(f"  {at - start:6.1f} s {name}, off by: {off(truth(at), places()[name])}")
        print(f"           wheels off by: {off(truth(at), origin.compose(there))}")
    for edge, reason in skill.failures:
        print("failed edge:", edge.split("#")[1], reason)
    print("bumps:", bumps(start, end))
    print("end, off by:", off(truth(end), places()[names[1]]))
    return 0 if verdict.outcome is Outcome.SUCCESS else 1


if __name__ == "__main__":
    sys.exit(main())
