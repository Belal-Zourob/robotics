"""Move the arm: to a bottle, straight at it, and back with the bottle in the hand.

The course's inverse kinematics says which joint angles put the hand somewhere. This
adds what a bottle needs on top: the fingers level, a straight last stretch, and a way
there on which nothing is touched. All of it is worked out on the course's MuJoCo
model of the robot, before the real arm moves.
"""

from __future__ import annotations

import itertools
import math

import mujoco
import numpy as np

from isfr.envs.base import TUCK
from isfr.envs.ik import ARM_JOINTS, SCENE_XML, ArmIK
from isfr.envs.mujoco_env import KinematicScene

# A beer bottle, in metres. The fingers close around the body, which is 6.2 cm wide;
# they open 8.5 cm.
BODY_RADIUS, HEIGHT = 0.031, 0.23
# Height on the bottle at which the fingers close: a little above its centre of mass,
# which lies at 0.099. Measured over half a minute in the hand: aiming at 0.100 the neck
# sank 0.5 degrees, at 0.103 it stayed, at 0.106 it rose 0.3.
HOLD_AT = 0.104
SAFE = 0.01  # the bottle in the hand is checked this much smaller, or it hits its table

# The course's tool point lies so deep in the hand that a body this thick touches the
# palm, and then the fingers close around it from behind and squeeze it out. This much
# further out the pads press on its middle.
DEEP = 0.017

ROOM = 0.015  # metres kept free around everything seen, and a bottle that stands
GRAIN = 0.03  # metres; what the camera saw becomes blocks of this size
BEFORE = 0.13  # metres in front of the bottle where the straight stretch starts
STRETCH = 0.02  # metres between two points of a straight stretch
JUMP = 0.5  # radians a joint may turn between two of those; more is another elbow
STEP = 0.03  # radians between two poses that are checked on the way; at 0.1 it hit the bottle
SEARCHES = 4
NODES = 1000  # of the search tree, before "no way" is the answer

Q = np.ndarray  # the torso and the seven arm joints, in the order of ARM_JOINTS

# Webots' arm hangs 3.5 degrees further right than its first joint says: the TIAGo
# PROTO draws it at 0.01 rad where the joint reads 0.071. That is 4 cm at the hand.
# So an angle on paper is what the joint reads minus this.
READS_MORE = np.array([0, 0.061, 0, 0, 0, 0, 0, 0])
# The base leans forward and to the side, in radians, the more so with the arm out.
# At the hand that is 4 cm too. This is a first guess; the robot measures it.
LEAN = (0.007, 0.037)


def paper(positions: dict[str, float]) -> Q:
    """The angles on paper of an arm whose joints read `positions`."""
    return np.array([positions[n] for n in ARM_JOINTS]) - READS_MORE


def command(q: Q) -> dict[str, float]:
    """What to tell the joints to get the angles `q` on paper."""
    return dict(zip(ARM_JOINTS, map(float, q + READS_MORE)))


TUCKED = paper(TUCK)
# With a bottle in the hand the wrist turns this far when the arm folds in, or the
# bottle would stick into the robot's chest.
WRIST = 1.2
CARRY = TUCKED + np.array([0, 0, 0, 0, 0, 0, 0, WRIST])


def _model(points, boxes, bottle, holding: bool) -> mujoco.MjModel:
    """The course's model with what it leaves out: our fingers, the bottle in the
    hand, and what is around the robot."""
    spec = mujoco.MjSpec.from_file(str(SCENE_XML))
    box, cylinder = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER
    hand = spec.body("arm_7_link")
    hand.add_geom(type=box, size=[0.015, 0.07, 0.045], pos=[0, 0, 0.207])
    if holding:  # its neck points along the hand's own x axis
        hand.add_geom(
            type=cylinder,
            size=[BODY_RADIUS, HEIGHT / 2 - SAFE, 0],
            pos=[HEIGHT / 2 - HOLD_AT, 0, 0.230 + DEEP],
            quat=[math.sqrt(0.5), 0, math.sqrt(0.5), 0],
        )
    half = GRAIN / 2 + ROOM
    for i, point in enumerate(blocks(points)):
        spec.worldbody.add_geom(name=f"seen_{i}", type=box, size=[half] * 3, pos=point)
    for i, (middle, size) in enumerate(boxes):
        name = f"seen_box_{i}"
        spec.worldbody.add_geom(name=name, type=box, size=size, pos=middle)
    if bottle is not None:
        x, y, z = bottle
        spec.worldbody.add_geom(
            name="bottle",
            type=cylinder,
            size=[BODY_RADIUS + ROOM, HEIGHT / 2 + ROOM, 0],
            pos=[x, y, z - HOLD_AT + HEIGHT / 2],
        )
    return spec.compile()


def blocks(points) -> np.ndarray:
    """One point for every GRAIN of space in which something was seen: the middle of
    what was seen there."""
    points = np.asarray(points, float).reshape(-1, 3)
    if not len(points):
        return points
    _, which = np.unique(np.floor(points / GRAIN), axis=0, return_inverse=True)
    which = which.ravel()
    count = np.bincount(which)
    return np.stack([np.bincount(which, points[:, i]) / count for i in range(3)], 1)


def _quaternion(roll: float, pitch: float) -> list[float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return [cr * cp, sr * cp, cr * sp, -sr * sp]


def _length(way: list[Q]) -> float:
    return sum(np.abs(b - a).max() for a, b in itertools.pairwise(way))


class Arm:
    """The arm on paper, with the robot's base at the origin. Points and boxes are in
    a level frame; the base itself leans over by `lean`, its roll and pitch."""

    def __init__(
        self, points=(), boxes=(), bottle=None, holding: bool = False, lean=LEAN
    ) -> None:
        """`points` is what the camera saw around the robot, `boxes` (middle, half
        sizes) are places to stay out of. `bottle` is a point on a bottle that must not
        be knocked over: its x, y and the height at which to hold it."""
        model = _model(points, boxes, bottle, holding)
        self.scene = KinematicScene(model)
        self.scene.scene_ids |= {
            g for g in range(model.ngeom) if model.geom(g).name.startswith("seen_")
        }
        self.bottle = None if bottle is None else model.geom("bottle").id
        at = self.scene.base_qadr
        self.scene.d.qpos[at + 3 : at + 7] = _quaternion(*lean)
        self.ik: ArmIK = self.scene.ik
        self.ik.lo, self.ik.hi = self.ik.lo - READS_MORE, self.ik.hi - READS_MORE
        self.rng = np.random.default_rng(0)

    def free(self, q: Q, beside_bottle: bool = False) -> bool:
        """Nothing touches at `q`. `beside_bottle` is for the last stretch, when the
        fingers go around the bottle."""
        self.scene.d.qpos[self.ik.qadr] = q
        if self.scene.arm_collides():
            return False
        if self.bottle is None or beside_bottle:
            return True
        # The course lets the arm touch the thing it reaches for. On the way there an
        # elbow would knock it over.
        touching = self.scene.d.contact[: self.scene.d.ncon]
        return not any(self.bottle in (c.geom1, c.geom2) for c in touching)

    def tool_at(self, q: Q) -> np.ndarray:
        """Where the hand is with the arm at `q`."""
        self.free(q)
        point, forward = self.ik.tool(self.scene.d)
        return point + DEEP * forward

    def solve(self, point, forward, near: Q | None = None) -> Q | None:
        """Joint angles with the hand at `point`, pointing `forward` (level), and the
        fingers side by side, so they close around something that stands. With `near`
        the answer has to be close to those angles, or it is None."""
        point = np.asarray(point) - DEEP * np.asarray(forward)
        seeds = [near] if near is not None else self._seeds()
        for seed in seeds:
            q = self.ik._descend(self.scene.d, seed.copy(), np.asarray(point), forward)
            tool, ahead = self.ik.tool(self.scene.d)
            if np.linalg.norm(tool - point) <= 0.01:
                # The course's solver stops 5 mm short, and coming from below that was
                # always 5 mm too low. Held there a bottle slowly turned upside down on
                # the way, and once it fell when let go. So aim that much further.
                q = self.ik._descend(self.scene.d, q, 2 * point - tool, forward)
                tool, ahead = self.ik.tool(self.scene.d)
            if np.linalg.norm(tool - point) > 0.01 or ahead @ forward < 0.996:
                continue
            q = self._level(q)
            if q is None or (near is not None and np.abs(q - near).max() > JUMP):
                continue
            return q
        return None

    def _seeds(self):
        yield TUCKED
        for _ in range(30):
            yield self.rng.uniform(self.ik.lo, self.ik.hi)

    def _level(self, q: Q) -> Q | None:
        """Turn the last joint until the neck of a bottle in the hand points up."""
        x_axis, y_axis = self.scene.d.site_xmat[self.ik.site].reshape(3, 3)[2, :2]
        q = q.copy()
        q[-1] += math.atan2(y_axis, x_axis)
        q[-1] = (q[-1] + math.pi) % (2 * math.pi) - math.pi
        return q if self.ik.lo[-1] <= q[-1] <= self.ik.hi[-1] else None

    def straight(self, start: Q, points, forward) -> list[Q] | None:
        """Through `points` in a straight line, the hand level all along."""
        way = [start]
        for point in points:
            q = self.solve(point, forward, near=way[-1])
            if q is None or not self.free(q, beside_bottle=True):
                return None
            way.append(q)
        return way

    def around(self, start: Q, end: Q) -> list[Q] | None:
        """A way from `start` to `end` on which nothing is touched. Each search gives
        another way, some with wild swings, so the shortest of a few is taken."""
        if not (self.free(start) and self.free(end)):
            return None
        if self.clear(start, end):
            return [start, end]
        ways = [self._search(start, end) for _ in range(SEARCHES)]
        return min(filter(None, ways), key=_length, default=None)

    def _search(self, start: Q, end: Q) -> list[Q] | None:
        """Two search trees that grow towards each other (RRT-Connect)."""
        trees = [([start], [-1]), ([end], [-1])]
        for _ in range(NODES):
            wish = self.rng.uniform(self.ik.lo, self.ik.hi)
            new = self._grow(trees[0], wish)
            if new is not None:
                while (met := self._grow(trees[1], new)) is not None:
                    if np.allclose(met, new):
                        one, two = (self._back(t) for t in trees)
                        way = one[::-1] + two[1:]
                        same = np.allclose(way[0], start)
                        return self._shorten(way if same else way[::-1])
            trees.reverse()
        return None

    def _grow(self, tree, wish: Q) -> Q | None:
        nodes, parents = tree
        at = int(np.argmin(np.abs(np.array(nodes) - wish).max(axis=1)))
        step = wish - nodes[at]
        size = np.abs(step).max()
        if size < 1e-9:
            return None
        new = nodes[at] + step * min(1.0, 0.3 / size)
        if not self.clear(nodes[at], new):
            return None
        nodes.append(new)
        parents.append(at)
        return new

    def _back(self, tree) -> list[Q]:
        nodes, parents = tree
        at, way = len(nodes) - 1, []
        while at >= 0:
            way.append(nodes[at])
            at = parents[at]
        return way

    def _shorten(self, way: list[Q]) -> list[Q]:
        for _ in range(100):
            if len(way) < 3:
                break
            i, j = sorted(self.rng.choice(len(way), 2, replace=False))
            if j - i > 1 and self.clear(way[i], way[j]):
                way = way[: i + 1] + way[j:]
        return way

    def clear(self, a: Q, b: Q) -> bool:
        n = max(1, math.ceil(np.abs(b - a).max() / STEP))
        return all(self.free(a + (b - a) * i / n) for i in range(1, n + 1))
