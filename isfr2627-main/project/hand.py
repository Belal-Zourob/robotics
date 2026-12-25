"""The real skills that use the arm: stand well, reach, grasp, and put down.

Each skill reads as the list of what the robot does. `arm.py` works out the movements,
this file carries them out and checks with the robot's own sensors that they worked.
"""

from __future__ import annotations

import itertools
import logging
import math
from dataclasses import dataclass, field

import numpy as np

from isfr.envs.base import Pose
from isfr.envs.drive import odometry_pose
from isfr.envs.ik import ARM_JOINTS
from isfr.envs.tubes import BASE_RADIUS
from isfr.robot import Robot
from isfr.skills.base import Outcome, Skill, Termination
from isfr.skills.grasp import Grasp, Release
from project.arm import (
    BEFORE,
    CARRY,
    HEIGHT,
    HOLD_AT,
    STRETCH,
    TUCKED,
    Arm,
    Q,
    command,
    paper,
)
from project.execution import LOST
from project.perception import cloud, surface
from project.webots import (
    HEAD_STILL,
    LOOK_FROM,
    LookFor,
    Parking,
    _clearance,
    carrying,
    keep_straight,
    squeeze,
)

log = logging.getLogger("project")

SWING, CREEP, LIFT = 0.6, 0.4, 0.06  # rad/s, rad/s close to things, m/s of the torso
CARE = 0.3  # rad/s with a bottle in the hand; at 0.6 it swung out of the fingers
SETTLE = 0.8  # simulated seconds until the joints have caught up
RAISE = 0.08  # metres to lift a bottle before driving back with it
BACK_SPEED = 0.15  # m/s
# How far from the bottle to stand, and how far around it from where the robot looked,
# in the order to try. At 0.8 m the arm finds a way soonest.
STANDOFFS = (0.8, 0.75, 0.85, 0.9, 0.95)
TURNS = (0.0, 0.25, -0.25, 0.5, -0.5)
KEEP = BASE_RADIUS + 0.04  # metres between the middle of the base and anything seen
# What hangs above a table top is out of the camera's sight, so it counts as taken.
OVERHEAD = 0.45
TRIES = 12  # elbow positions to try before "it does not fit"
ASIDE = 0.8  # radians the head turns to see what stands beside the robot
COLUMN = 0.08  # metres, the width of a box that fills the space below a table top
TRIES_PER_SPOT = 3  # with other joint angles for the same hand
LOOK_DOWN = 0.9  # radians, to see the table it stands at
SPOT, FREE = 0.09, 0.14  # metres of table needed around a bottle, and without things


@dataclass
class Seen:
    """What the robot saw at a table, in odometry: it stays right when it drives."""

    points: np.ndarray = field(default_factory=lambda: np.empty((0, 3)))
    top: float = 0.0  # height of the table
    bottle: tuple[float, float] | None = None
    looked_from: Pose | None = None

    def around(self, robot: Pose) -> np.ndarray:
        """The points in the frame of the robot at `robot`."""
        return move(self.points, robot.inverse())

    def bottle_from(self, robot: Pose) -> np.ndarray:
        """Where to hold the bottle: x and y in the robot's frame, and the height."""
        return np.array([*robot.inverse().apply(self.bottle)[:2], self.top + HOLD_AT])


def move(points: np.ndarray, pose: Pose) -> np.ndarray:
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    x, y = points[:, 0], points[:, 1]
    return np.stack(
        [pose.x + c * x - s * y, pose.y + s * x + c * y, points[:, 2]], axis=1
    )


def without_bottle(points: np.ndarray, at, top: float) -> np.ndarray:
    """The points that are not the bottle itself, or it would be in its own way."""
    near = np.hypot(points[:, 0] - at[0], points[:, 1] - at[1]) < 0.06
    return points[~(near & (points[:, 2] > top + 0.015))]


def underneath(points, top: float) -> list:
    """Boxes that fill the space below a table top. The camera only sees the top, so
    the arm once swung a bottle through "free" space against the edge from below."""
    flat = points[np.abs(points[:, 2] - top) < 0.03][:, :2]
    cells = np.unique(np.floor(flat / COLUMN), axis=0)
    half = (top - 0.03) / 2
    size = [COLUMN / 2, COLUMN / 2, half]
    return [([*(COLUMN * (cell + 0.5)), half], size) for cell in cells]


def overhead(points: np.ndarray, top: float):
    """The room above a table that the camera cannot see."""
    on = points[np.abs(points[:, 2] - top) < 0.02]
    if not len(on):
        return []
    low, high = on[:, :2].min(axis=0), on[:, :2].max(axis=0)
    middle, half = (low + high) / 2, (high - low) / 2
    return [((*middle, top + OVERHEAD + 0.4), (*half, 0.4))]


def level(vector) -> np.ndarray:
    v = np.array([vector[0], vector[1], 0.0])
    return v / np.linalg.norm(v)


def steps(start, end) -> list[np.ndarray]:
    """Points from `start` to `end`, without `start`."""
    n = max(1, math.ceil(np.linalg.norm(end - start) / STRETCH))
    return [start + (end - start) * i / n for i in range(1, n + 1)]


class Script(Skill):
    """A skill written as a list of moves. `moves` is a generator: every `yield` is
    one tick, and what it returns, if anything, is the failure."""

    max_ticks = 6000

    def __init__(self, robot: Robot, seen: Seen) -> None:
        self.robot, self.seen = robot, seen

    def moves(self):
        raise NotImplementedError

    def reset(self) -> None:
        self._moves, self.verdict = self.moves(), None

    def can_start(self, state) -> bool:
        return True

    def is_done(self, state) -> Termination:
        return self.verdict or Termination.RUNNING

    def step(self, obs) -> None:
        try:
            next(self._moves)
        except StopIteration as end:
            self.verdict = end.value or Termination.succeeded()

    def wait(self) -> None:
        self.robot.wait_for_sample()

    def on_terminate(self, verdict: Termination) -> None:
        self.robot.drive(0.0, 0.0)

    # The moves the skills are made of. Each starts with a tick: working out a way
    # takes seconds, and until the next sample the robot's clock shows the time before.

    def run(self, skill: Skill):
        """Another skill, until it is done. Its verdict is the result."""
        skill.reset()
        while not (verdict := skill.is_done(state := skill.sense())):
            skill.step(state)
            yield
        skill.on_terminate(verdict)
        return verdict

    def pause(self, seconds: float):
        yield
        end = self.robot.time() + seconds
        while self.robot.time() < end:
            yield

    def follow(self, way: list[Q], speed: float = SWING):
        """Move the arm along `way`, all joints in step with each other."""
        yield
        for a, b in itertools.pairwise(way):
            turn = np.abs(b - a)
            lasts = max(turn[0] / LIFT, turn[1:].max() / speed, 0.03)
            start = self.robot.time()
            while (part := (self.robot.time() - start) / lasts) < 1.0:
                self.robot.set_joints(command(a + (b - a) * part))
                yield
            self.robot.set_joints(command(b))
        yield from self.pause(SETTLE)

    def drive_to(self, goal: Pose, timeout: float = 25.0):
        """Straight to `goal`, in odometry, and turn to its heading."""
        yield
        parking, end = Parking(), self.robot.time() + timeout
        while self.robot.time() < end:
            left = self.here().inverse().compose(goal)
            speeds = parking.speeds(left)
            if parking.on_the_spot and abs(left.yaw) < 0.04:
                break
            self.robot.drive(*speeds)
            yield
        self.robot.drive(0.0, 0.0)
        yield from self.pause(0.5)

    def drive_back(self, metres: float):
        yield
        start, end = self.here(), self.robot.time() + metres / BACK_SPEED + 3.0
        while self.robot.time() < end:
            here = self.here()
            if math.hypot(here.x - start.x, here.y - start.y) >= metres:
                break
            self.robot.drive(-BACK_SPEED, keep_straight(start, here))
            yield
        self.robot.drive(0.0, 0.0)
        yield from self.pause(0.5)

    # What the robot feels.

    def here(self) -> Pose:
        return odometry_pose(self.robot)

    def angles(self) -> Q:
        read = self.robot.joints()["positions"]
        return paper({n: read[f"{n}_sensor"] for n in ARM_JOINTS})

    def lean(self) -> tuple[float, float]:
        pose = self.robot.pose()
        return pose["roll"], pose["pitch"]

    def look(self, tilt: float, pan: float = 0.0):
        """A picture, its depth and its cloud, looking down by `tilt` and to the left
        by `pan`, from as high as it can."""
        goal = {"head_1_joint": pan, "head_2_joint": -tilt}
        self.robot.set_joints(goal | {"torso_lift_joint": LOOK_FROM})
        yield from self.pause(HEAD_STILL)
        for _ in range(200):
            at = self.robot.joints()["positions"]
            if abs(at["torso_lift_joint_sensor"] - LOOK_FROM) < 0.01:
                break
            yield
        yield from self.pause(HEAD_STILL)
        torso = self.robot.joints()["positions"]["torso_lift_joint_sensor"]
        depth = self.robot.depth()
        points = cloud(depth, tilt, torso, pan)
        return self.robot.camera()[:, :, :3], depth, points

    def look_aside(self, tilt: float):
        """What is to the right and to the left, as points. Straight ahead the camera
        sees 60 degrees, and the elbow swings out wider than that."""
        parts = []
        for pan in (-ASIDE, ASIDE):
            _, _, points = yield from self.look(tilt, pan)
            parts.append(points)
        self.robot.set_joints({"head_1_joint": 0.0})
        return np.concatenate(parts)


def reach_plan(points, top: float, hold, start: Q):
    """How to get the open hand around the bottle: the way to a point in front of it,
    and the straight stretch from there. None when the arm does not fit. Without a
    `start` only the stretch is worked out."""
    points = without_bottle(points, hold, top)
    boxes = overhead(points, top) + underneath(points, top)
    arm = Arm(points, boxes, bottle=hold)
    forward = level(hold)
    before = hold - BEFORE * forward
    searches = 3
    for _ in range(TRIES):
        ready = arm.solve(before, forward)
        if ready is None or not arm.free(ready):
            continue
        last = arm.straight(ready, steps(before, hold), forward)
        if last is None:
            continue
        way = arm.around(start, ready)
        if way is not None:
            return way, last
        searches -= 1
        if not searches:
            return None  # another elbow rarely helps, and each search takes seconds
    return None


class PlaceBase(Script):
    """`place-base-for`: look for the drink, then stand where the arm can get it."""

    name = "place-base-for"

    def __init__(self, robot, seen, look: LookFor) -> None:
        super().__init__(robot, seen)
        self.looking = look

    def moves(self):
        verdict = yield from self.run(self.looking)
        if verdict.outcome is not Outcome.SUCCESS:
            return verdict
        here, (x, y), points = self.looking.view
        top = surface(points, x, y, under=1.2)
        if top is None:
            return Termination.failed("no table seen under the drink")
        beside = yield from self.look_aside(self.looking.tilt)
        _, _, front = yield from self.look(self.looking.tilt)
        points = np.concatenate([points, beside, front])
        self.seen.points, self.seen.top = move(points, here), top
        self.seen.bottle = tuple(here.apply((x, y))[:2])
        self.seen.looked_from = here
        goal = self.choose(here)
        if goal is None:
            return Termination.failed("nowhere to stand from which the arm fits")
        yield from self.drive_to(goal)
        return None

    def choose(self, here: Pose) -> Pose | None:
        """The first place to stand with room for the base and a way in for the hand."""
        x, y = self.seen.bottle
        bearing = math.atan2(here.y - y, here.x - x)
        flat = self.seen.around(here)
        flat = flat[flat[:, 2] < 1.1, :2]
        for turned, distance in itertools.product(TURNS, STANDOFFS):
            angle = bearing + turned
            goal = Pose(
                x + distance * math.cos(angle),
                y + distance * math.sin(angle),
                angle + math.pi,
            )
            way = here.inverse().apply((goal.x, goal.y))[:2]
            if _clearance((0, 0), way, flat) < KEEP:
                continue
            plan = reach_plan(
                self.seen.around(goal),
                self.seen.top,
                self.seen.bottle_from(goal),
                start=self.angles(),
            )
            if plan is not None:
                log.info("  stands %.2f m away, turned %.2f rad", distance, turned)
                return goal
        return None


class Reach(Script):
    """`reach-to`: bring the open hand around the drink without touching anything."""

    name = "reach-to"

    def moves(self):
        self.robot.gripper_open()
        here = self.here()
        points, top = self.seen.around(here), self.seen.top
        hold = self.seen.bottle_from(here)
        plan = reach_plan(points, top, hold, start=self.angles())
        if plan is None:
            return Termination.failed("no way for the arm")
        yield from self.follow(plan[0])
        # The arm's weight has tilted the base and nudged it. Measure, and aim again.
        hold = self.seen.bottle_from(self.here())
        forward = level(hold)
        arm = Arm(without_bottle(points, hold, top), bottle=hold, lean=self.lean())
        ready = self.angles()
        last = arm.straight(ready, steps(hold - BEFORE * forward, hold), forward)
        yield from self.follow(last or plan[1], CREEP)
        # Stretching made the base lean over 5 mm more. Measure once more: held that
        # much below its middle, a bottle slowly turned upside down on the way.
        arm, now = Arm(lean=self.lean()), self.angles()
        yield from self.follow(arm.straight(now, [hold], forward) or [now], CREEP)
        return None


def lift(arm: Arm, now: Q, hold) -> list[Q] | None:
    """Raise the hand straight up. The torso alone does that when the arm cannot: it
    moves up and down only, so the other joints stay as they are."""
    way = arm.straight(now, steps(hold, hold + [0, 0, RAISE]), level(hold))
    if way is not None:
        return way
    up = now.copy()
    up[0] += RAISE
    if up[0] > arm.ik.hi[0] or not arm.free(up, beside_bottle=True):
        return None
    log.info("  the arm cannot lift it; the torso does")
    return [now, up]


class Take(Script):
    """`grasp`: close the hand, lift, and check that the drink comes along."""

    name = "grasp"

    def moves(self):
        hold = self.seen.bottle_from(self.here())
        verdict = yield from self.run(Grasp(self.robot))
        if verdict.outcome is not Outcome.SUCCESS:
            yield from self.withdraw(hold)
            return verdict
        squeeze(self.robot)
        yield from self.pause(SETTLE)
        way = lift(Arm(lean=self.lean()), self.angles(), hold)
        if way is None:
            yield from self.withdraw(hold)
            return Termination.failed("cannot lift it")
        yield from self.follow(way, CREEP)
        yield from self.fold(holding=True)
        if not carrying(self.robot):
            return Termination.failed("the drink slipped away")
        return None

    def withdraw(self, hold):
        """Open, back out the way it came in, and fold the arm."""
        yield from self.run(Release(self.robot))
        forward = level(hold)
        back = steps(hold, hold - BEFORE * forward)
        way = Arm(lean=self.lean()).straight(self.angles(), back, forward)
        yield from self.follow(way or [self.angles()], CREEP)
        yield from self.fold(holding=False)

    def fold(self, holding: bool):
        """Drive back to where it looked from, and only there fold the arm: there is
        room, and beside the table there often was no way for arm and bottle."""
        here, there = self.here(), self.seen.looked_from
        yield from self.drive_back(math.hypot(here.x - there.x, here.y - there.y))
        points = self.seen.around(self.here())
        if holding:
            points = without_bottle(points, self.seen.bottle_from(self.here()), 0.0)
        arm = Arm(points, holding=holding, lean=self.lean())
        goal = CARRY if holding else TUCKED
        way = arm.around(self.angles(), goal)
        if way is None:
            log.info("  no checked way to fold the arm; folding it straight")
        yield from self.follow(way or [self.angles(), goal], CARE if holding else SWING)


class PutDown(Script):
    """`hand-over`: stand the drink on the table in front of the person."""

    name = "hand-over"

    def moves(self):
        if not carrying(self.robot):
            return Termination.failed(LOST)
        _, _, points = yield from self.look(LOOK_DOWN)
        beside = yield from self.look_aside(LOOK_DOWN)
        points = np.concatenate([points, beside])
        top = surface(points, 0.75, 0.0, under=1.0)
        if top is None:
            return Termination.failed("no table seen")
        plan = self.plan(points, top)
        if plan is None:
            return Termination.failed("no free spot within reach")
        spot, there, down, out, home = plan
        log.info("  puts it down at %.2f, %.2f, on a table of %.2f m", *spot, top)
        yield from self.follow(there, CARE)
        yield from self.follow(down, CREEP)
        yield from self.run(Release(self.robot))
        yield from self.follow(out, CREEP)
        yield from self.follow(home)
        return (yield from self.check(spot, top))

    def plan(self, points, top: float):
        """The best free spot, and the four ways of the arm: to above it, down, back
        out, and home. All four beforehand: once it let go of a bottle, and only then
        found that there was no way back past it."""
        start, lean = self.angles(), self.lean()
        below = underneath(points, top)
        full = Arm(points, below, holding=True, lean=lean)
        empty = Arm(points, below, lean=lean)
        # First only spots the arm can turn to in one go. On a way around things it
        # swings the bottle over two metres, and twice that ended in a fall.
        for direct in (True, False):
            for spot in free_spots(points, top):
                forward = level(spot)
                hold = np.array([*spot, top + HOLD_AT])
                high, back = hold + [0, 0, RAISE + 0.04], hold - BEFORE * forward
                above = back + [0, 0, HEIGHT - HOLD_AT]
                past = None
                for _ in range(TRIES_PER_SPOT):
                    q = full.solve(high, forward)
                    if q is None or not full.free(q):
                        continue
                    if direct and not full.clear(start, q):
                        continue
                    down = empty.straight(q, steps(high, hold), forward)
                    path = [*steps(hold, back), *steps(back, above)]
                    out = down and empty.straight(down[-1], path, forward)
                    past = past or Arm(points, below, bottle=hold, lean=lean)
                    home = out and past.around(out[-1], TUCKED)
                    there = home and full.around(start, q)
                    if there:
                        return spot, there, down, out, home
        return None

    def check(self, spot, top: float):
        """Look whether it stands there. By its height, not with the detector: from
        above that often misses a bottle, and the spot was empty before."""
        _, _, points = yield from self.look(LOOK_DOWN, math.atan2(spot[1], spot[0]))
        self.robot.set_joints({"head_1_joint": 0.0})
        return None if stands(points, spot, top) else Termination.failed(LOST)


def stands(points: np.ndarray, spot, top: float) -> bool:
    """Whether something as tall as a standing bottle is at `spot`. One that fell over
    is only 6 cm high."""
    there = np.hypot(points[:, 0] - spot[0], points[:, 1] - spot[1]) < 0.06
    return int((there & (points[:, 2] > top + 0.6 * HEIGHT)).sum()) >= 20


def free_spots(points: np.ndarray, top: float) -> list[np.ndarray]:
    """Where on the table a bottle can stand, the easiest to reach first: table all
    around, and nothing else near."""
    on = points[np.abs(points[:, 2] - top) < 0.02, :2]
    things = points[points[:, 2] > top + 0.03, :2]
    angles = np.arange(8) * math.pi / 4
    rim = SPOT * np.stack([np.cos(angles), np.sin(angles)], axis=1)
    spots = []
    for x, y in itertools.product(
        np.arange(0.5, 1.01, 0.05), np.arange(-0.4, 0.41, 0.05)
    ):
        spot = np.array([x, y])
        if len(things) and np.hypot(*(things - spot).T).min() < FREE:
            continue
        if all(len(on) and np.hypot(*(on - r).T).min() < 0.035 for r in spot + rim):
            spots.append(spot)
    return sorted(spots, key=lambda s: abs(math.hypot(*s) - STANDOFFS[0]))
