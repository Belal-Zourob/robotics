"""Synthetic lidar scans for the tests of the scan-reading modules."""

import math
from types import SimpleNamespace

import numpy as np

from isfr.envs.base import LIDAR_OFFSET, Pose

FOV = 4.18879
BEAMS = 667
GEOMETRY = SimpleNamespace(
    angle_min=-FOV / 2, angle_increment=FOV / (BEAMS - 1), n_beams=BEAMS
)


def scan_of(dist) -> dict:
    a0, inc = -FOV / 2, FOV / (BEAMS - 1)
    angles = a0 + inc * np.arange(BEAMS)
    return {
        "ranges": [float(dist(a)) for a in angles],
        "angle_min": a0,
        "angle_max": -a0,
        "angle_increment": inc,
        "range_min": 0.2,
    }


def open_scan() -> dict:
    return scan_of(lambda a: math.inf)


def wall_ahead(x: float) -> dict:
    """A wall across the heading, x metres ahead of the base centre."""
    lx = x - LIDAR_OFFSET[0]
    return scan_of(lambda a: lx / math.cos(a) if math.cos(a) > 1e-6 else math.inf)


def ring(r: float) -> dict:
    return scan_of(lambda a: r)


def camera_wall(d, x=0.6, h=0.75):
    pts = np.array([[x, y, h] for y in np.linspace(-0.6, 0.6, 25)])
    d.camera.add(pts, Pose(0.0, 0.0, 0.0), 0.0)
