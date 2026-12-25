"""The real skills, driving TIAGo in Webots. The counterpart of simulation.py."""

from __future__ import annotations

import functools
import heapq
import itertools
import logging
import math

import numpy as np
from rdflib import RDF, Literal

from isfr.envs.base import LIDAR_OFFSET, TUCK, Pose, _ranges, wrap
from isfr.envs.camera_memory import depth_to_points
from isfr.envs.drive import odometry_pose
from isfr.envs.goto import relative_goal
from isfr.envs.local import HANDOVER
from isfr.envs.tubes import BASE_RADIUS
from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.knowledge.topology import Hint, compose, invert
from isfr.perception.coco import coco_of
from isfr.perception.grounding import RADIUS, ground
from isfr.robot import Robot
from isfr.skills.base import Outcome, Skill, Termination
from isfr.skills.go_to import GoTo, tucked
from isfr.skills.navigate_to import NavigateTo
from project.arm import WRIST
from project.execution import NOT_SEEN
from project.perception import SURE, cloud, detections, from_place

log = logging.getLogger("isfr.execution")

# Every edge has its own 60 s timeout, so this is only a last resort.
ROUTE_TICKS = 20_000
# Metres straight back before leaving furniture. Measured from sofa2_place: 0.2 and
# 0.3 got stuck; 0.4 arrived five times out of five, 0.5 two out of two.
RETREAT = 0.4
STRAY = 1.0  # metres beside the straight line: then it took a wrong turn
TRIES = 3  # per edge, before it counts as blocked
# Good enough when it does not settle: every skill after driving looks for itself.
CLOSE, STRAIGHT = 0.2, 0.35  # metres, radians
# Metres from a place at furniture at which it counts as passed, on the way. There is
# nothing to do there, and little room.
PASSED = 1.0
# A door leaves 23 cm on either side of the base. Coming in at an angle, the robot got
# stuck on the post of the kitchen door. So it first lines up in front, then drives
# straight through to a point behind it.
DOOR = 1.5  # metres wide at most; wider is an opening
BEFORE, BEHIND, THROUGH = 0.7, 0.5, 0.3  # metres; the last is how close to BEHIND
PARK_SPEED, PARK_TURN = 0.15, 0.6  # m/s, rad/s
ON_THE_SPOT, OFF_THE_SPOT = 0.05, 0.09  # metres; `go-to` allows 0.10
# At furniture. Turning there on the spot, often half a circle, slides the base further
# than 9 cm; it then went back to the point and started over until its time was up.
ROUGHLY, HEADING = 0.15, 0.17  # metres, radians
AHEAD = 0.45  # metres from the axle: something nearer, in its way, stops the robot
PAN_FROM = 0.25  # radians to the side from which the head turns along
SLIPPED = 0.8  # metres; a bottle further from its place than this is another one
LOOKS = (0.35, 0.5, 0.2)  # radians the head looks down, one after the other
LOOK_FROM = 0.35  # the torso all the way up: a chair back hid the bottle on the table
LOOK_BACK = 0.4  # metres
HEAD_STILL = 1.0  # simulated seconds to stand still before a look
HEAD_TIMEOUT = 8.0
# Looking for a way around: the size of a step, how far beside the straight line it may
# go, and how much room the middle of the base must have there, all in metres.
CELL, WIDE = 0.1, 1.5
AMPLE = BASE_RADIUS + 0.13  # first choice: what is beside or behind it goes unseen
ROOM = BASE_RADIUS + 0.06
TIGHT = BASE_RADIUS + 0.02  # enough when there is no roomier way
COMFORT, SHY = 0.5, 4.0  # nearer than this many metres, a step costs up to SHY more
ROUND = 0.12  # metres from that point at which it turns to the goal
RETREAT_SPEED = 0.2  # m/s
RETREAT_TIMEOUT = 15.0  # simulated seconds, tucking the arm included
PUSHING = 4.0  # simulated seconds, twice what 0.4 m takes: then something is behind it


# How far the hand tries to close around a bottle. The body stops it at 0.33.
SQUEEZE = 0.5


def finger(robot: Robot) -> float:
    """How far the hand is closed: 0 open, 1 closed. The mean of both fingers: the
    weight of a bottle that lies down pushes one open and lets the other close."""
    opened, closed = robot.gripper_limits()
    at = robot.joints()["positions"]
    fingers = [angle for name, angle in at.items() if "finger" in name]
    return (sum(fingers) / len(fingers) - opened) / (closed - opened)


def tuck(robot: Robot) -> None:
    """Fold the arm at the start, wrist first. Webots starts with the arm stretched
    out beside the sofa; all joints at once hooked the hand behind the armrest."""
    wrist = ("arm_5_joint", "arm_6_joint", "arm_7_joint", "torso_lift_joint")
    robot.set_joints({name: TUCK[name] for name in wrist})
    robot.sleep(1.5)
    robot.set_joints(TUCK)
    robot.sleep(2.0)


def squeeze(robot: Robot) -> None:
    """Keep pressing on what is between the fingers, both to the same angle.

    `gripper_close` gives both fingers a speed. They then push equally hard wherever
    the bottle is, so it slowly wandered to one side and fell out. With the same angle
    as goal, a finger that is pushed back pushes harder than one that has arrived.
    `Robot` only offers speeds for the hand; the bridge below it also takes angles."""
    opened, closed = robot.gripper_limits()
    goal = opened + SQUEEZE * (closed - opened)
    robot.gripper_close()  # its speed, and `gripper_stop` left that at zero
    robot._call("joints/position", positions={robot._gripper_motor: goal})


def carrying(robot: Robot) -> bool:
    """Whether something stops the fingers before they get to where `squeeze` sends
    them."""
    return 0.1 < finger(robot) < SQUEEZE - 0.03


def turn(angle: float) -> float:
    return max(-PARK_TURN, min(PARK_TURN, 1.5 * angle))


class Parking:
    """Drives straight to a goal in the robot frame, then turns to its heading.

    Both choices stick, or it swings between two of them and stays where it is: once
    on the spot it stays there until it has slid well off, and it keeps driving
    forward, or back, until it is there or has gone past it."""

    def __init__(self, off: float = OFF_THE_SPOT) -> None:
        self.on_the_spot, self.off = False, off
        self.way = 0.0  # 1 forward, -1 back, 0 not chosen yet

    def speeds(self, goal: Pose) -> tuple[float, float]:
        """Forward and turning, in m/s and rad/s."""
        distance = math.hypot(goal.x, goal.y)
        self.on_the_spot = distance < (self.off if self.on_the_spot else ON_THE_SPOT)
        if self.on_the_spot:
            self.way = 0.0
            return 0.0, turn(goal.yaw)
        self.way = self.way or (1.0 if goal.x >= 0 else -1.0)
        bearing = math.atan2(self.way * goal.y, self.way * goal.x)
        if distance < 0.4 and abs(bearing) > 2.0:  # past it: back up, do not turn round
            self.way, bearing = -self.way, wrap(bearing + math.pi)
        if abs(bearing) > 0.2:
            return 0.0, turn(bearing)
        return self.way * min(PARK_SPEED, distance), turn(bearing)


def something_ahead(scan: dict, distance: float = math.inf) -> bool:
    """Whether the lidar sees anything in the strip the base is about to cross, on its
    way to a goal `distance` away. What lies behind the goal is no reason to stop: that
    held it 10 cm before its place at the coffee table until the time was up."""
    far = min(AHEAD, distance + BASE_RADIUS)
    r = np.nan_to_num(_ranges(scan), posinf=100.0)
    angles = scan["angle_min"] + scan["angle_increment"] * np.arange(len(r))
    x, y = LIDAR_OFFSET[0] + r * np.cos(angles), r * np.sin(angles)
    return bool(((x > 0) & (x < far) & (np.abs(y) < BASE_RADIUS)).any())


def seen_points(scan: dict, depth) -> np.ndarray:
    """Everything the lidar and the depth camera see now, as (n, 2) points in the
    base frame. The camera is there for table tops: the lidar looks underneath."""
    r = np.nan_to_num(_ranges(scan), posinf=100.0)
    angles = scan["angle_min"] + scan["angle_increment"] * np.arange(len(r))
    points = np.stack(
        [LIDAR_OFFSET[0] + r * np.cos(angles), r * np.sin(angles)], axis=1
    )
    if depth is not None:
        points = np.concatenate([points, depth_to_points(depth)[:, :2]])
    return points[np.hypot(points[:, 0], points[:, 1]) > BASE_RADIUS]


def way_around(goal: Pose, points: np.ndarray) -> list[tuple[float, float]]:
    """The corners of a way to `goal` past everything seen, the goal itself last. Empty
    when there is none.

    A* over a small grid that only exists for this one look. A step close to something
    costs more, so between two chairs the way keeps to the middle. The corners are
    then the furthest points it can drive to in a straight line."""
    end = np.array([goal.x, goal.y])
    if _clearance((0, 0), end, points) >= AMPLE:
        return [(goal.x, goal.y)]
    for room in (AMPLE, ROOM, TIGHT):
        path = _search(end, points, room)
        if path:
            return _corners(path, points, room)
    return []


def _search(end: np.ndarray, points: np.ndarray, room: float) -> list[np.ndarray]:
    """The way from the robot to `end` in steps of CELL, or an empty list."""
    length = float(np.hypot(*end))
    along = end / length
    step = length / math.ceil(length / CELL)  # so that the goal is on the grid
    last, wide = round(length / step), int(WIDE / step)

    def at(cell) -> np.ndarray:
        i, j = cell
        return step * (i * along + j * np.array([-along[1], along[0]]))

    @functools.cache
    def dear(cell) -> float:
        """What a step to this cell costs; infinite when the base does not fit."""
        free = float(np.hypot(*(points - at(cell)).T).min())
        if free < room:
            return math.inf
        return 1.0 + SHY * max(0.0, COMFORT - free) / COMFORT

    start, goal = (0, 0), (last, 0)
    cost, came, todo = {start: 0.0}, {}, [(length, start)]
    while todo:
        _, here = heapq.heappop(todo)
        if here == goal:
            path = [here]
            while path[-1] in came:
                path.append(came[path[-1]])
            return [at(cell) for cell in reversed(path)]
        for di, dj in itertools.product((-1, 0, 1), repeat=2):
            there = here[0] + di, here[1] + dj
            if not (-wide <= there[0] <= last + wide and abs(there[1]) <= wide):
                continue
            far = cost[here] + step * math.hypot(di, dj) * dear(there)
            if far < cost.get(there, math.inf):
                cost[there], came[there] = far, here
                left = step * math.hypot(last - there[0], there[1])
                heapq.heappush(todo, (far + left, there))
    return []


def _corners(path: list, points: np.ndarray, room: float) -> list[tuple[float, float]]:
    corners, i = [], 0
    while i < len(path) - 1:
        # Between two cells the line may pass a little closer than at the cells.
        ahead = range(len(path) - 1, i + 1, -1)
        fits = (j for j in ahead if _clearance(path[i], path[j], points) >= room)
        i = next(fits, i + 1)
        corners.append((float(path[i][0]), float(path[i][1])))
    return corners


def _clearance(a, b, points: np.ndarray) -> float:
    """The distance from the line piece a-b to the nearest point."""
    if not len(points):
        return math.inf
    a, along = np.asarray(a, float), np.asarray(b, float) - np.asarray(a, float)
    t = np.clip((points - a) @ along / max(along @ along, 1e-9), 0.0, 1.0)
    return float(np.hypot(*(points - a - t[:, None] * along).T).min())


class LeaveAndGoTo(GoTo):
    """The course's `go-to`, with three small changes around it.

    Leaving: a place lies close to its furniture. The first turn slides the base
    16 to 26 cm forward, until its caster wheels have swivelled, and the lidar
    looks underneath a sofa. So the robot hits the armrest and stays stuck. First
    going straight back makes room for that.

    Trying again: the policy sometimes stalls beside a table or a door post with the
    way still open. Most places have only one road, so calling that edge blocked
    ends the whole route. Go straight back and try again, `TRIES` times in all. An
    edge that is really blocked fails every time. The policy tends to stall at the
    same table corner again, so a new try does not repeat it: it looks for a way
    around (`way_around`) and drives that in straight lines. Only when it sees none
    is it the policy's turn again.

    Leaving furniture starts like a new try: face the goal, look for a way, and drive
    it. The policy's own first turn there ended against the armchair, or stalled, in
    most of the full runs, and then the wheels slip and the robot is lost. `look` is
    for that when the robot already stands further back, after looking for a drink, and
    for driving to furniture: the policy sometimes went round the wrong side of it.

    Passing: a place on the way only has to be passed, not parked on. Parking
    exactly on coffee_table_south, with 11 cm between base and table, got stuck.
    `passing` is the distance at which that counts; 0 means park.

    Parking: in the last half metre the policy hovers around the goal, up to 20 s
    and often just outside the 10 cm and 10 degrees. There the course's shield is
    already off, so a plain controller takes over: turn to the point, drive to it,
    turn. At furniture (`rough`) 15 cm off will do: the skills there look for
    themselves. With `straight` it drives the whole way, which is for doors: the policy
    lined up well and then still drove into the post. The lidar is its brake.

    Carrying: with a bottle in the hand the wrist is turned, see `arm.WRIST`.
    """

    def __init__(
        self,
        *args,
        retreat: bool,
        look=False,
        passing=0.0,
        straight=False,
        rough=False,
        **kwargs,
    ):
        super().__init__(*args, **kwargs)
        self.look, self.rough = look, rough
        self.retreat, self.passing, self.straight = retreat, passing, straight

    def reset(self) -> None:
        super().reset()  # fixes the target before the robot moves
        self.wrist = WRIST if carrying(self.robot) else 0.0
        self.robot.set_joints({"arm_7_joint": self.wrist})
        self.tries, self._from = 1, self._last[0]
        self._parking, self._facing = self._new_parking(), self.look
        self._leaving, self._final, self._lines = None, self._target, False
        self._made_room, self._corners = False, []
        if self.retreat:
            self._go_back(*self._last)

    def _new_parking(self) -> Parking:
        return Parking(ROUGHLY if self.rough else OFF_THE_SPOT)

    def sense(self) -> dict:
        obs = super().sense()
        if self.wrist:
            read = dict(self.robot.joints()["positions"])
            read["arm_7_joint_sensor"] -= self.wrist
            obs["tucked"] = tucked(read)
        return obs

    def _go_back(self, here, now: float) -> None:
        self._leaving, self._left_at, self._moving_since = here, now, None
        self._target, self._lines, self._corners = self._final, False, []

    def is_done(self, state: dict) -> Termination:
        if self._leaving is not None:
            if state["time"] - self._left_at > RETREAT_TIMEOUT:
                return Termination.failed("could not leave")
            return Termination.RUNNING
        here, goal = state["pose"], self._target
        distance = math.hypot(goal.x - here.x, goal.y - here.y)
        if goal is not self._final:
            if distance < ROUND:  # past the obstacle: now to the goal itself
                self._next_corner()
                self._from = here
                self._parking = self._new_parking()
                self.driver.reset(state["time"])
                return Termination.RUNNING
        elif distance < self.passing:
            return Termination.succeeded()
        elif self.rough and self._parking.on_the_spot and distance < ROUGHLY:
            facing = abs(wrap(goal.yaw - here.yaw)) < HEADING
            if facing:
                return Termination.succeeded()
        verdict = super().is_done(state)
        if verdict is Termination.RUNNING and self._strayed(here, goal):
            verdict = Termination.failed("strayed")
        close = distance < CLOSE and abs(wrap(goal.yaw - here.yaw)) < STRAIGHT
        if verdict.outcome is Outcome.FAILURE and goal is self._final and close:
            log.info("go-to: %.0f cm off is close enough", 100 * distance)
            return Termination.succeeded()
        if verdict.outcome is Outcome.FAILURE and self.tries < TRIES:
            log.info("go-to: %s, going back to try again", verdict.reason)
            self.tries += 1
            self._go_back(here, state["time"])
            return Termination.RUNNING
        return verdict

    def _strayed(self, here: Pose, goal: Pose) -> bool:
        """The policy once passed the coffee table on the wrong side, and got stuck
        between it and the sofa."""
        x, y = goal.x - self._from.x, goal.y - self._from.y
        length = math.hypot(x, y)
        if length < HANDOVER:
            return False
        beside = x * (here.y - self._from.y) - y * (here.x - self._from.x)
        return abs(beside) / length > STRAY

    def step(self, obs: dict) -> None:
        here, now, back_from = obs["pose"], obs["time"], self._leaving
        if not obs["tucked"]:
            super().step(obs)  # waits for the arm
        elif back_from is not None:
            if self._moving_since is None:
                self._moving_since = now
            gone = math.hypot(here.x - back_from.x, here.y - back_from.y)
            if gone < RETREAT and now - self._moving_since < PUSHING:
                self.robot.drive(-RETREAT_SPEED, keep_straight(back_from, here))
                return
            self.robot.drive(0.0, 0.0)
            self._leaving, self._start, self._from = None, now, here
            self._parking, self._facing = self._new_parking(), True
            self.driver.reset(now)
        else:
            self._drive(obs, relative_goal(here, self._target))

    def _drive(self, obs: dict, goal: Pose) -> None:
        distance = math.hypot(goal.x, goal.y)
        lines = self.straight or self._lines
        if lines or distance < HANDOVER:
            v, w = self._parking.speeds(goal)
            if v > 0 and lines and something_ahead(obs["scan"], distance):
                v = 0.0
            self.robot.drive(v, w)
            return
        bearing = math.atan2(goal.y, goal.x)
        if self._facing and abs(bearing) > 0.3 and obs["time"] - self._start < 6.0:
            self.robot.drive(0.0, turn(bearing))
            return
        if self._facing:
            self._facing = False
            if self._look_around(obs, goal):
                return
            if self.retreat and not self._made_room:
                # Too close beside something to see a way past it. The policy then
                # drove into the armchair; from a little further back it does not.
                self._made_room = True
                self._go_back(obs["pose"], obs["time"])
                return
        super().step(obs)

    def _look_around(self, obs: dict, goal: Pose) -> bool:
        """Facing the goal at the start of a new try: is there a way around?"""
        corners = way_around(goal, seen_points(obs["scan"], obs["depth"]))
        if not corners:
            return False
        self._lines, self._parking = True, self._new_parking()
        self.driver.reset(obs["time"])  # turning to the goal cost half its time
        here = obs["pose"]
        self._corners = [here.compose(Pose(*xy, 0.0)) for xy in corners[:-1]]
        self._next_corner()
        say = ", ".join(f"({x:.1f}, {y:.1f})" for x, y in corners)
        log.info("go-to: straight lines over %s", say)
        return True

    def _next_corner(self) -> None:
        self._target = self._corners.pop(0) if self._corners else self._final


class DriveRoute(NavigateTo):
    """The course's `navigate-to`, with small errors kept small over a long route.

    An edge's goal is relative to where the robot stands, so the next goal inherits
    every error: 10 degrees off is already 65 cm after an edge of 3.7 m. So we
    remember where the place itself lies (`_aim`, by odometry) and measure the next
    goal from that. What is left is the drift of the wheels. It also means the robot
    need not visit the places at furniture on the way. Between two openings it drives
    straight on, and only when that fails place by place: stopping beside the coffee
    table, it steered into the table's corner time and again.
    """

    def __init__(
        self, robot: Robot, kg: KnowledgeGraph, source, target, policy, stood, tell=None
    ):
        super().__init__(robot, kg, source, target, self._leg)
        self.stood = stood  # where the last place reached lies, kept between routes
        self.tell = tell  # called as tell(route, pose), a few times per second
        self.policy = policy
        self.arrivals: list[tuple] = []  # (place, time, odometry), for measuring

    def reset(self) -> None:
        self._aim = self.started = self.stood.get(self.source, self._here())
        self._remember(self.source)
        self.arrivals, self._place_by_place = [], False
        super().reset()

    @property
    def ahead(self) -> list:
        """The edges still to drive, the current one first."""
        return [self._edge, *(self.route or [])]

    def step(self, obs: dict) -> None:
        super().step(obs)
        if self.tell and "obs" in obs:
            self.tell(self, obs["obs"]["pose"])

    def _remember(self, place) -> None:
        """The robot parks up to 10 degrees off, so the next route must not start
        measuring from where the robot stands."""
        self.stood.clear()
        self.stood[place] = self._aim

    def _here(self) -> Hint:
        return Hint(**{k: self.robot.pose()[k] for k in ("x", "y", "yaw")})

    def _leg(self, goal: Hint) -> Skill:
        """One `go-to`. Only at the start does the robot stand close to furniture."""
        source = self._edge.source
        parked = source == self.source and not self._back and not self._underway
        leaves = parked and self._at_furniture(source)
        return LeaveAndGoTo(
            self.robot,
            goal,
            self.policy,
            retreat=leaves and self._close(),
            look=leaves or self._rough,
            passing=self._passing,
            straight=self._straight,
            rough=self._rough,
        )

    def _close(self) -> bool:
        """Whether it still stands at its place. After looking for a drink it has
        already backed off, and further back it got stuck in the kitchen chairs."""
        here = self._here()
        return math.hypot(here.x - self._aim.x, here.y - self._aim.y) < RETREAT / 2

    def _at_furniture(self, place) -> bool:
        return (place, ISFR.approach, None) in self.kg.map

    def _is_door(self, place) -> bool:
        gap = self.kg.map.value(place, ISFR.anchoredBy)
        width = self.kg.map.value(gap, ISFR.width)
        return width is not None and float(width) <= DOOR

    def _direct(self) -> int:
        """How many edges after this one can be driven in one go: those up to the
        next opening or the end, when everything in between is only furniture."""
        n = 0
        for edge in [self._edge, *self.route][: len(self.route)]:
            if not self._at_furniture(edge.target):
                break
            n += 1
        return n

    def _points(self) -> list[tuple[Hint, float, bool]]:
        """The points to drive to now, how widely to pass each, and whether to drive
        there in a straight line."""
        edges = [self._edge, *self.route[: self._skip]]
        target, last = edges[-1].target, len(self.route) == self._skip
        place = self._aim
        for edge in edges:
            place = compose(place, edge.hint)
        if not last and self._at_furniture(target):
            return [(place, PASSED, False)]
        if not self._is_door(target):
            return [(place, 0.0, False)]
        # +1 when the robot comes from behind the place's own x axis, else -1.
        side = 1 if compose(invert(place), self._here()).x < 0 else -1
        yaw = 0.0 if side > 0 else math.pi
        before = compose(place, Hint(-side * BEFORE, 0.0, yaw))
        if last:
            return [(before, 0.0, False), (place, 0.0, True)]
        behind = compose(place, Hint(side * BEHIND, 0.0, yaw))
        return [(before, 0.0, False), (behind, THROUGH, True)]

    def _start(self, goal: Hint) -> Termination | None:
        self._todo, self._underway, self._skip = [], False, 0
        self._passing, self._straight, self._rough = 0.0, False, False
        if self._back:  # a drive back already aims at a measured pose
            self.point = compose(self._here(), goal)
            return super()._start(goal)
        self._skip = 0 if self._place_by_place else self._direct()
        self._todo = self._points()
        last = [self._edge, *self.route][self._skip]
        self._rough = self._at_furniture(last.target)
        return self._drive_on()

    def _drive_on(self) -> Termination | None:
        self.point, self._passing, self._straight = self._todo.pop(0)
        return super()._start(compose(invert(self._here()), self.point))

    def _pass_skipped(self) -> None:
        """Count the edges driven in one go as done, up to the last of them."""
        for _ in range(self._skip):
            self._aim = compose(self._aim, self._edge.hint)
            self._edge, self.route = self.route[0], self.route[1:]
        self._skip = 0

    def _after(self, verdict: Termination) -> Termination | None:
        if self._back:
            return super()._after(verdict)
        self._underway = True
        if verdict.outcome is not Outcome.SUCCESS:
            if not self._skip:
                return super()._after(verdict)
            if self._straight:
                # It stood in front of the door, so every edge before it is open.
                # Only the door itself is shut: answer for that edge, from here.
                self._pass_skipped()
                self._remember(self._edge.source)
                self.place, self._origin = self._edge.source, self._here()
                return super()._after(verdict)
            log.info("navigate-to: no direct way, %s; place by place", verdict.reason)
            self._skip, self._place_by_place = 0, True  # until the next opening
            self._todo = self._points()
            self._rough = self._at_furniture(self._edge.target)
            return self._drive_on()
        if self._todo:
            return self._drive_on()
        self._pass_skipped()
        self._aim = compose(self._aim, self._edge.hint)
        self._remember(self._edge.target)
        if not self._at_furniture(self._edge.target):
            self._place_by_place = False
        log.info("navigate-to: reached %s", str(self._edge.target).split("#")[1])
        self.arrivals.append((self._edge.target, self.robot.time(), self._here()))
        return super()._after(verdict)


def keep_straight(start: Pose, here: Pose) -> float:
    """How fast to turn while reversing, to keep the heading of `start`. Left alone,
    the swivelling caster wheels turned the robot by 35 degrees in 40 cm."""
    return float(np.clip(2.0 * wrap(start.yaw - here.yaw), -0.5, 0.5))


class LookFor(Skill):
    """Check with the camera that a drink really stands at the place, and store where.

    It first drives a little back: standing at the place, the drink is nearer than
    the 0.6 m the depth camera needs. It looks from as high as it can, at a few angles, and only
    when none of them shows the drink does it say so. `go-to` lowers the torso again.

    The drink is also a landmark. A bottle that seems to stand far from where it should
    has not walked: the wheels slipped, 35 cm once after the robot pushed against a
    chair. Then the robot corrects where it thinks it is (`stood`), not the bottle."""

    name = "look-for"
    max_ticks = 600

    def __init__(
        self, robot: Robot, kg, drink, place, aim: Hint, detector, stood=None
    ) -> None:
        self.robot, self.kg, self.drink, self.place = robot, kg, drink, place
        self.aim, self.detector = aim, detector
        self.stood = {} if stood is None else stood

    def reset(self) -> None:
        self.tilts = list(LOOKS)
        self.verdict: Termination | None = None
        self.start, self.ready_at = odometry_pose(self.robot), None
        # On a second look it already stands back.
        gone = math.hypot(self.start.x - self.aim.x, self.start.y - self.aim.y)
        self.back = LOOK_BACK if gone < LOOK_BACK / 2 else 0.0
        self.robot.set_joints({"head_1_joint": 0.0})

    def can_start(self, state) -> bool:
        return True

    def sense(self) -> dict:
        return {"pose": odometry_pose(self.robot), "time": self.robot.time()}

    def is_done(self, state) -> Termination:
        return self.verdict or Termination.RUNNING

    def step(self, obs: dict) -> None:
        here, now = obs["pose"], obs["time"]
        if self.ready_at is None:
            back = math.hypot(here.x - self.start.x, here.y - self.start.y)
            if back < self.back and now - self._since(now) < PUSHING:
                self.robot.drive(-RETREAT_SPEED, keep_straight(self.start, here))
                return
            self.robot.drive(0.0, 0.0)
            self.pan = self._bearing(here)
            self._tilt(now)
        elif self._still_moving(now):
            self.ready_at = now + HEAD_STILL
        elif now >= self.ready_at:
            if self._look(here, self.tilts.pop(0)):
                self.verdict = Termination.succeeded()
            elif self.tilts:
                self._tilt(now)
            else:
                self.verdict = Termination.failed(NOT_SEEN)

    def _since(self, now: float) -> float:
        self._moving_since = getattr(self, "_moving_since", now)
        return self._moving_since

    def _tilt(self, now: float) -> None:
        self.robot.set_joints(
            {
                "head_1_joint": self.pan,
                "head_2_joint": -self.tilts[0],
                "torso_lift_joint": LOOK_FROM,
            }
        )
        self.looking_since, self.ready_at = now, now + HEAD_STILL

    def _bearing(self, here: Pose) -> float:
        """How far to turn the head to where the drink should be, if it may be out of
        the picture, which is 60 degrees wide."""
        pose = self.kg.belief.value(self.drink, ISFR.pose)
        if pose is None:
            return 0.0
        x, y = (float(self.kg.belief.value(pose, p)) for p in (ISFR.x, ISFR.y))
        place = Pose(self.aim.x, self.aim.y, self.aim.yaw)
        at = here.inverse().compose(place).compose(Pose(x, y, 0.0))
        pan = math.atan2(at.y, at.x)
        return float(np.clip(pan, -1.2, 1.2)) if abs(pan) > PAN_FROM else 0.0

    def _still_moving(self, now: float) -> bool:
        at = self.robot.joints()["positions"]
        return (
            abs(at["torso_lift_joint_sensor"] - LOOK_FROM) > 0.01
            or abs(at["head_2_joint_sensor"] + self.tilts[0]) > 0.01
            or abs(at["head_1_joint_sensor"] - self.pan) > 0.01
        ) and now - self.looking_since < HEAD_TIMEOUT

    def _look(self, here: Pose, tilt: float) -> bool:
        found = self.detector(self.robot.camera()[:, :, :3])
        torso = self.robot.joints()["positions"]["torso_lift_joint_sensor"]
        kind = coco_of(self.kg.map, self.kg.belief.value(self.drink, RDF.type))
        depth = self.robot.depth()
        ahead = detections(found, depth, tilt, torso, kind, self.pan)
        ahead = self._believable(here, ahead)
        seen = self._from_place(here, ahead)
        if self._slipped(seen):
            seen = self._from_place(here, ahead)
        individuals, _ = ground(self.kg, self.place, seen)
        for individual, detection in zip(individuals, seen):
            pose = self.kg.belief.value(individual, ISFR.pose)
            self.kg.belief.set((pose, ISFR.x, Literal(detection.x)))
            self.kg.belief.set((pose, ISFR.y, Literal(detection.y)))
        if self.drink not in individuals:
            return False
        it = ahead[individuals.index(self.drink)]
        # For the arm: from where, where the drink is, and what stands around it.
        self.tilt = tilt
        self.view = here, (it.x, it.y), cloud(depth, tilt, torso, self.pan)
        return True

    def _believable(self, here: Pose, ahead: list) -> list:
        """What the detector is sure of, and what it doubts right where the drink
        should be. What the robot already believes makes up for the doubt."""
        pose = self.kg.belief.value(self.drink, ISFR.pose)
        if pose is None:
            return [d for d in ahead if d.confidence >= SURE]
        x, y = (float(self.kg.belief.value(pose, p)) for p in (ISFR.x, ISFR.y))
        return [
            d
            for d, at in zip(ahead, self._from_place(here, ahead))
            if d.confidence >= SURE or math.hypot(at.x - x, at.y - y) < RADIUS
        ]

    def _from_place(self, here: Pose, ahead: list) -> list:
        place = Pose(self.aim.x, self.aim.y, self.aim.yaw)
        return [from_place(place, here, d) for d in ahead]

    def _slipped(self, seen: list) -> bool:
        """Correct where the place lies when the only bottle in sight stands too far
        from where the drink should be to be taken for it, yet not in another place."""
        pose = self.kg.belief.value(self.drink, ISFR.pose)
        if len(seen) != 1 or pose is None:
            return False
        x, y = (float(self.kg.belief.value(pose, p)) for p in (ISFR.x, ISFR.y))
        off = seen[0].x - x, seen[0].y - y
        if not RADIUS < math.hypot(*off) < SLIPPED:
            return False
        log.info("  the wheels were off by %.2f m, corrected", math.hypot(*off))
        self.aim = compose(self.aim, Hint(*off, 0.0))
        self.stood[self.place] = self.aim
        return True

    def wait(self) -> None:
        self.robot.wait_for_sample()

    def on_terminate(self, verdict: Termination) -> None:
        self.robot.drive(0.0, 0.0)
