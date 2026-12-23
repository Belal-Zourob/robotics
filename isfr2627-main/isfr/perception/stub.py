"""A deterministic stand-in for the YOLO detector, for work with no simulator.

It reads the apartment from data/apartment/world.json and reports what the
head camera at a pose would see: each object whose class carries a COCO
name, within range and field of view, with no wall between. Small objects
are seen from nearer than furniture, after D3 probe 3, where YOLO labelled a
bottle from 0.6 m and not from 1.4 m. World coordinates stay in this file's
input and never reach a detection.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import isfr
from isfr.perception.coco import coco_names
from isfr.perception.detection import Detection

SMALL = {"bottle", "cup", "wine glass"}
SMALL_RANGE = 1.0
LARGE_RANGE = 4.0
# Assumed until P1.10's world reports the head camera's (spec section 5.6).
FIELD_OF_VIEW = 1.0
MOUNT_MARGIN = 0.05


def world_path() -> Path:
    return (
        Path(isfr.__file__).resolve().parent.parent
        / "data"
        / "apartment"
        / "world.json"
    )


def crosses(p, q, box: dict) -> bool:
    """Whether the segment from ``p`` to ``q`` meets the footprint ``box``."""
    c, s = math.cos(-box["yaw"]), math.sin(-box["yaw"])

    def local(point):
        dx, dy = point[0] - box["x"], point[1] - box["y"]
        return c * dx - s * dy, s * dx + c * dy

    (x0, y0), (x1, y1) = local(p), local(q)
    t0, t1 = 0.0, 1.0
    for start, delta, half in (
        (x0, x1 - x0, box["size"][0] / 2),
        (y0, y1 - y0, box["size"][1] / 2),
    ):
        if abs(delta) < 1e-12:
            if abs(start) > half:
                return False
            continue
        a, b = (-half - start) / delta, (half - start) / delta
        t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
        if t0 > t1:
            return False
    return True


def _local(point, box: dict) -> tuple[float, float]:
    c, s = math.cos(-box["yaw"]), math.sin(-box["yaw"])
    dx, dy = point[0] - box["x"], point[1] - box["y"]
    return c * dx - s * dy, s * dx + c * dy


def _mounted_on(centre, sensor, box: dict) -> bool:
    """Whether ``centre`` is mounted on ``box`` and ``sensor`` is on its side.

    An object is mounted on a wall when its centre lies in the wall's
    footprint, grown by MOUNT_MARGIN so that a fixture sitting on a face is
    not decided by float equality. Such a wall does not hide the object from
    a sensor on the same side of its mid-plane, and still hides it from the
    other side. A centre on the mid-plane counts as on both sides.
    """
    local = _local(centre, box)
    half = (box["size"][0] / 2, box["size"][1] / 2)
    if any(abs(local[i]) > half[i] + MOUNT_MARGIN for i in (0, 1)):
        return False
    thin = 0 if box["size"][0] <= box["size"][1] else 1
    side = local[thin]
    return side == 0 or side * _local(sensor, box)[thin] > 0


class StubDetector:
    def __init__(
        self,
        world: dict | str | Path | None = None,
        *,
        field_of_view: float = FIELD_OF_VIEW,
        small_range: float = SMALL_RANGE,
        large_range: float = LARGE_RANGE,
    ) -> None:
        if world is None:
            world = world_path()
        if not isinstance(world, dict):
            world = json.loads(Path(world).read_text())
        self.objects = world["objects"]
        self.walls = world["walls"]
        self.field_of_view = field_of_view
        self.small_range = small_range
        self.large_range = large_range
        self.names = coco_names()

    def detect(self, x: float, y: float, yaw: float) -> list[Detection]:
        """What a camera at (x, y), facing yaw in the world frame, would report."""
        c, s = math.cos(yaw), math.sin(yaw)
        out = []
        for obj in self.objects:
            coco = self.names.get(obj["class"])
            if coco is None:
                continue
            dx, dy = obj["x"] - x, obj["y"] - y
            ahead, left = c * dx + s * dy, -s * dx + c * dy
            limit = self.small_range if coco in SMALL else self.large_range
            if math.hypot(ahead, left) > limit:
                continue
            if abs(math.atan2(left, ahead)) > self.field_of_view / 2:
                continue
            centre = (obj["x"], obj["y"])
            if any(
                crosses((x, y), centre, wall)
                for wall in self.walls
                if not _mounted_on(centre, (x, y), wall)
            ):
                continue
            out.append(
                Detection(coco, 1.0, round(ahead, 3), round(left, 3), obj["name"])
            )
        return sorted(out, key=lambda d: (d.coco, math.hypot(d.x, d.y)))
