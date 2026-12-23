"""Scene geometry for base placement, as plain numbers (P1.3a). World frame,
metres, the floor at z = 0. No simulator imports."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from isfr.envs.base import Pose, TableBox, wrap

# Webots R2025a Table PROTO: tabletop frame thickness and foot size.
TABLE_FRAME = 0.05
TABLE_FOOT = 0.1
CAN_RADIUS = 0.033
CAN_HALF_HEIGHT = 0.06


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    z: float
    yaw: float
    hx: float
    hy: float
    hz: float


@dataclass
class Layout:
    table: TableBox | None
    walls: list[Box] = field(default_factory=list)
    clutter: list[Box] = field(default_factory=list)
    obj: np.ndarray | None = None


def _local(table: TableBox, lx: float, ly: float) -> tuple[float, float]:
    c, s = math.cos(table.yaw), math.sin(table.yaw)
    return table.x + c * lx - s * ly, table.y + s * lx + c * ly


def table_boxes(table: TableBox) -> list[Box]:
    top = Box(
        table.x,
        table.y,
        table.height - TABLE_FRAME / 2,
        table.yaw,
        table.length / 2,
        table.width / 2,
        TABLE_FRAME / 2,
    )
    leg_hz = (table.height - TABLE_FRAME) / 2
    ox = table.length / 2 - TABLE_FOOT / 2
    oy = table.width / 2 - TABLE_FOOT / 2
    legs = []
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        x, y = _local(table, sx * ox, sy * oy)
        legs.append(
            Box(x, y, leg_hz, table.yaw, TABLE_FOOT / 2, TABLE_FOOT / 2, leg_hz)
        )
    return [top, *legs]


WALL_HALF_THICKNESS = 0.05
WALL_HALF_HEIGHT = 0.5
WALL_GAP = 0.01
MAX_ATTEMPTS = 100

# Sides of a table in its own frame: (axis, sign). Adjacent pairs for corners.
SIDES = ((0, 1), (0, -1), (1, 1), (1, -1))
CORNERS = (((0, 1), (1, 1)), ((0, 1), (1, -1)), ((0, -1), (1, 1)), ((0, -1), (1, -1)))


def _wall(table: TableBox, side: tuple[int, int]) -> Box:
    axis, sign = side
    half = (table.length / 2, table.width / 2)
    offset = half[axis] + WALL_GAP + WALL_HALF_THICKNESS
    lx, ly = (sign * offset, 0.0) if axis == 0 else (0.0, sign * offset)
    x, y = _local(table, lx, ly)
    along = half[1 - axis] + 1.0
    hx, hy = (WALL_HALF_THICKNESS, along) if axis == 0 else (along, WALL_HALF_THICKNESS)
    return Box(x, y, WALL_HALF_HEIGHT, table.yaw, hx, hy, WALL_HALF_HEIGHT)


def _to_table(table: TableBox, x: float, y: float) -> tuple[float, float]:
    c, s = math.cos(-table.yaw), math.sin(-table.yaw)
    dx, dy = x - table.x, y - table.y
    return c * dx - s * dy, s * dx + c * dy


def _behind_wall(
    table: TableBox, walls: list[tuple[int, int]], x: float, y: float
) -> bool:
    local = _to_table(table, x, y)
    half = (table.length / 2, table.width / 2)
    return any(sign * local[axis] > half[axis] for axis, sign in walls)


def sample_layout(
    rng: np.random.Generator,
    start_ok: Callable[[Layout, Pose], bool] | None = None,
) -> tuple[Layout, Pose]:
    for _ in range(MAX_ATTEMPTS):
        table = TableBox(
            0.0,
            0.0,
            float(rng.uniform(-math.pi, math.pi)),
            float(rng.uniform(0.6, 1.2)),
            float(rng.uniform(0.6, 1.0)),
            float(rng.uniform(0.70, 0.80)),
        )
        n_walls = int(rng.choice([0, 1, 2], p=[0.4, 0.4, 0.2]))
        if n_walls == 0:
            wall_sides: list[tuple[int, int]] = []
        elif n_walls == 1:
            wall_sides = [SIDES[rng.integers(4)]]
        else:
            wall_sides = list(CORNERS[rng.integers(4)])
        free = [s for s in SIDES if s not in wall_sides]
        axis, sign = free[rng.integers(len(free))]
        half = (table.length / 2, table.width / 2)
        inset = float(rng.uniform(0.05, min(0.30, half[axis] - CAN_RADIUS)))
        along = float(rng.uniform(-(half[1 - axis] - 0.1), half[1 - axis] - 0.1))
        lx, ly = (
            (sign * (half[0] - inset), along)
            if axis == 0
            else (along, sign * (half[1] - inset))
        )
        ox, oy = _local(table, lx, ly)
        obj = np.array([ox, oy, table.height + CAN_HALF_HEIGHT])

        clutter = []
        for _ in range(int(rng.integers(0, 4))):
            hx, hy, hz = (
                rng.uniform(0.1, 0.25),
                rng.uniform(0.1, 0.25),
                rng.uniform(0.1, 0.3),
            )
            cx = rng.uniform(-half[0] - 1.5, half[0] + 1.5)
            cy = rng.uniform(-half[1] - 1.5, half[1] + 1.5)
            if abs(cx) < half[0] + 0.3 + hx and abs(cy) < half[1] + 0.3 + hy:
                continue
            x, y = _local(table, cx, cy)
            if _behind_wall(table, wall_sides, x, y):
                continue
            clutter.append(
                Box(x, y, hz, table.yaw + rng.uniform(-0.5, 0.5), hx, hy, hz)
            )

        layout = Layout(table, [_wall(table, s) for s in wall_sides], clutter, obj)
        reach = math.hypot(*half)
        for _ in range(MAX_ATTEMPTS):
            r = reach + rng.uniform(0.6, 2.0)
            theta = rng.uniform(-math.pi, math.pi)
            x, y = r * math.cos(theta), r * math.sin(theta)
            if _behind_wall(table, wall_sides, x, y):
                continue
            yaw = wrap(math.atan2(-y, -x) + rng.uniform(-math.pi / 3, math.pi / 3))
            start = Pose(float(x), float(y), yaw)
            if start_ok is None or start_ok(layout, start):
                return layout, start
    raise RuntimeError(
        "sample_layout found no valid scene in 100 attempts; the sampler is broken"
    )


GOAL_DISTANCE = (0.5, 3.0)


def _clutter_box(rng: np.random.Generator, x: float, y: float) -> Box:
    hx, hy, hz = rng.uniform(0.1, 0.25), rng.uniform(0.1, 0.25), rng.uniform(0.1, 0.3)
    return Box(
        float(x), float(y), hz, float(rng.uniform(-math.pi, math.pi)), hx, hy, hz
    )


def _near_path(
    rng: np.random.Generator,
    goal: Pose,
    spread: float,
    t_range: tuple[float, float] = (0.2, 0.8),
) -> tuple[float, float]:
    """A point along the segment from the origin to `goal`, offset sideways
    by a Gaussian of standard deviation `spread`."""
    r, bearing = math.hypot(goal.x, goal.y), math.atan2(goal.y, goal.x)
    t = rng.uniform(*t_range) * r
    n = rng.normal(0.0, spread)
    c, s = math.cos(bearing), math.sin(bearing)
    return t * c - n * s, t * s + n * c


def sample_goto_layout(
    rng: np.random.Generator,
    poses_ok: Callable[[Layout, Pose, Pose], bool] | None = None,
) -> tuple[Layout, Pose]:
    """A general navigation scene (P1.3c): the robot at the origin facing +x,
    a goal pose 0.5-3 m away at any bearing and heading, and up to three
    boxes, two walls and a table placed around the straight line between
    them, so that most scenes need a detour. `poses_ok(layout, start, goal)`
    rejects a scene whose start or goal footprint collides."""
    start = Pose(0.0, 0.0, 0.0)
    for _ in range(MAX_ATTEMPTS):
        r = rng.uniform(*GOAL_DISTANCE)
        bearing = rng.uniform(-math.pi, math.pi)
        goal = Pose(
            float(r * math.cos(bearing)),
            float(r * math.sin(bearing)),
            float(rng.uniform(-math.pi, math.pi)),
        )
        c, s = math.cos(bearing), math.sin(bearing)

        clutter = [
            _clutter_box(rng, *_near_path(rng, goal, 0.5))
            for _ in range(rng.integers(0, 4))
        ]
        walls = []
        for _ in range(int(rng.choice([0, 1, 2], p=[0.4, 0.4, 0.2]))):
            side = rng.choice([-1.0, 1.0])
            offset = side * rng.uniform(0.8, 1.5)
            t = rng.uniform(0.3, 0.7) * r
            half_length = rng.uniform(1.0, 2.0)
            walls.append(
                Box(
                    float(t * c - offset * s),
                    float(t * s + offset * c),
                    WALL_HALF_HEIGHT,
                    float(bearing + rng.uniform(-0.3, 0.3)),
                    half_length,
                    WALL_HALF_THICKNESS,
                    WALL_HALF_HEIGHT,
                )
            )
        table = None
        if rng.random() < 0.5:
            x, y = _near_path(rng, goal, 0.6, (0.3, 0.7))
            table = TableBox(
                float(x),
                float(y),
                float(rng.uniform(-math.pi, math.pi)),
                float(rng.uniform(0.6, 1.2)),
                float(rng.uniform(0.6, 1.0)),
                float(rng.uniform(0.70, 0.80)),
            )
        layout = Layout(table, walls, clutter)
        if poses_ok is None or poses_ok(layout, start, goal):
            return layout, goal
    raise RuntimeError(
        "sample_goto_layout found no valid scene in 100 attempts; the sampler is broken"
    )


DOOR_WIDTH = (0.8, 1.0)
DOOR_OFFSET = 0.5
DOOR_DISTANCE = (2.0, 3.5)
DOOR_SPLIT = (0.4, 0.6)
# Each side of the doorway. The instructor's labels look at a square window
# reaching 5 m each way from the start, whose corners lie up to 7.07 m out; the
# door is up to 2.2 m from the start, so 8 m leaves no route round the ends of a
# plugged divider inside that window.
DIVIDER_LENGTH = 8.0
PLUG_HALF_DEPTH = 0.15
PLUG_HALF_HEIGHT = 0.3


def sample_doorway_layout(
    rng: np.random.Generator,
    plugged: bool,
    poses_ok: Callable[[Layout, Pose, Pose], bool] | None = None,
) -> tuple[Layout, Pose]:
    """Two rooms joined by one doorway (P1.3d): the robot at the origin facing
    +x, the goal 2-3.5 m away beyond a dividing wall whose doorway, 0.8-1.0 m
    wide, is centred within 0.5 m of the straight line, and up to two clutter
    boxes near that line. `plugged` adds a box filling the doorway. The draws do
    not depend on `plugged`, and `poses_ok` judges the plugged layout, so one seed
    gives a matched pair. The open member is not a passable label: clutter can
    block the doorway or a room, so consumers label scenes with the instructor's
    labeller. No table: one crossing the divider is a layout no apartment
    has."""
    start = Pose(0.0, 0.0, 0.0)
    for _ in range(MAX_ATTEMPTS):
        r = rng.uniform(*DOOR_DISTANCE)
        bearing = rng.uniform(-math.pi, math.pi)
        goal = Pose(
            float(r * math.cos(bearing)),
            float(r * math.sin(bearing)),
            float(rng.uniform(-math.pi, math.pi)),
        )
        c, s = math.cos(bearing), math.sin(bearing)
        t = rng.uniform(*DOOR_SPLIT) * r
        offset = rng.uniform(-DOOR_OFFSET, DOOR_OFFSET)
        width = rng.uniform(*DOOR_WIDTH)
        dx, dy = t * c - offset * s, t * s + offset * c
        across = bearing + math.pi / 2
        walls = []
        for side in (-1.0, 1.0):
            k = side * (width / 2 + DIVIDER_LENGTH / 2)
            walls.append(
                Box(
                    float(dx - k * s),
                    float(dy + k * c),
                    WALL_HALF_HEIGHT,
                    float(across),
                    DIVIDER_LENGTH / 2,
                    WALL_HALF_THICKNESS,
                    WALL_HALF_HEIGHT,
                )
            )
        clutter = [
            _clutter_box(rng, *_near_path(rng, goal, 0.5))
            for _ in range(rng.integers(0, 3))
        ]
        plug = Box(
            float(dx),
            float(dy),
            PLUG_HALF_HEIGHT,
            float(across),
            width / 2 + WALL_HALF_THICKNESS,
            PLUG_HALF_DEPTH,
            PLUG_HALF_HEIGHT,
        )
        closed = Layout(None, walls, [*clutter, plug])
        if poses_ok is None or poses_ok(closed, start, goal):
            return (closed if plugged else Layout(None, walls, clutter)), goal
    raise RuntimeError(
        "sample_doorway_layout found no valid scene in 100 attempts; the sampler is broken"
    )
