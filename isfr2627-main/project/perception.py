"""See a drink with the head camera, and work out where it stands.

YOLO says what is where in the picture, the depth camera how far away it is. The
answer is a course `Detection`, so `ground` can put it in the knowledge graph.
"""

from __future__ import annotations

import logging
import math
import os
from pathlib import Path

import numpy as np

from isfr.envs import camera_memory as cam
from isfr.envs.base import TUCK, Pose
from isfr.perception.detection import Detection

MODEL = Path(__file__).with_name("models") / "yolo11n.pt"
SURE = 0.5  # YOLO gave the worktop bottle 0.9; its mistakes there stay below 0.1
MAYBE = 0.2  # enough where a drink is expected: a bottle in plain sight got 0.47

FOCAL = cam.WIDTH / 2 / math.tan(cam.HFOV / 2)  # pixels
# The joint that tilts the head, x and z in the base frame, with the torso as in TUCK
# (TIAGo's URDF). The course measured the depth camera at one tilt, cam.TILT; around
# this joint that gives the others.
NECK = np.array([0.125, 1.125])
PAN_AT = 0.12  # the joint that turns the head sideways, x in the base frame
REST_PITCH = cam.CAMERA_PITCH - cam.TILT  # the base leans forward this much
# Webots' Astra: the colour camera sits this far to the right of the depth camera.
BESIDE = 0.026

EVERY = 5  # pixels between two points of the cloud
WITHIN = 1.6  # metres from the robot; the arm reaches 1.1
ABOVE_FLOOR = 0.1

log = logging.getLogger("project")


class Detector:
    """YOLO, loaded once."""

    def __init__(self, model: Path = MODEL) -> None:
        if not model.exists():
            raise FileNotFoundError(
                f"{model} is missing: download yolo11n.pt from "
                "github.com/ultralytics/assets/releases, tag v8.3.0"
            )
        # Ultralytics reports its use over the internet unless it believes it is offline.
        os.environ["YOLO_OFFLINE"] = "True"
        from ultralytics import YOLO

        self.yolo = YOLO(str(model))

    def __call__(self, picture: np.ndarray) -> list[tuple[str, float, tuple]]:
        """(COCO name, confidence, box in pixels) of everything it may be."""
        found = self.yolo.predict(picture, conf=MAYBE, verbose=False)[0]
        return [
            (found.names[int(b.cls)], float(b.conf), tuple(b.xyxy[0].tolist()))
            for b in found.boxes
        ]


def position(
    box, depth: np.ndarray, tilt: float, torso=TUCK["torso_lift_joint"], pan=0.0
) -> tuple[float, float, float] | None:
    """The middle of the thing in `box`, in the base frame: x ahead, y left, z up, in
    metres. `tilt` is how far the head looks down, `pan` how far to the left, and
    `torso` how far the torso is up. None without a depth to go by."""
    x0, y0, x1, y1 = box
    u, v = (x0 + x1) / 2, y0 + 0.7 * (y1 - y0)  # a bottle is widest low down
    half = max(1, int(0.2 * (x1 - x0)))
    # In the depth picture the thing lies further right, the more so the nearer it is.
    distance = _depth(depth, u + 0.025 * FOCAL, v, int(x1 - x0), nearest=20)
    if distance is None:
        return None
    distance = _depth(depth, u + BESIDE * FOCAL / distance, v, half)
    if distance is None:
        return None
    # The camera sees the front of it; the middle is a radius further along the ray.
    radius = (x1 - x0) / FOCAL * distance / 2
    x, y, z = _in_base(u, v, distance, tilt, torso)
    aside = (u - cam.WIDTH / 2) / FOCAL * radius
    at = _turned(np.array([[x + radius, y - BESIDE - aside, z]]), pan)[0]
    return tuple(map(float, at))


def cloud(depth: np.ndarray, tilt: float, torso: float, pan=0.0) -> np.ndarray:
    """Everything the depth camera sees within reach, as (n, 3) points in the base
    frame, the floor left out. `pan` is how far the head looks to the left."""
    v, u = np.mgrid[2 : cam.HEIGHT : EVERY, 2 : cam.WIDTH : EVERY]
    distance = depth[v, u]
    seen = np.isfinite(distance) & (distance >= cam.RANGE[0])
    points = np.stack(_in_base(u[seen], v[seen], distance[seen], tilt, torso), axis=1)
    points = _turned(points, pan)
    near = np.hypot(points[:, 0], points[:, 1]) < WITHIN
    return points[near & (points[:, 2] > ABOVE_FLOOR)]


def surface(points: np.ndarray, x: float, y: float, under: float) -> float | None:
    """The height of the table top around (x, y), below the height `under`: where most
    points within 25 cm lie. None when too few are seen."""
    near = np.hypot(points[:, 0] - x, points[:, 1] - y) < 0.25
    z = points[near & (points[:, 2] < under), 2]
    if len(z) < 20:
        return None
    count, edges = np.histogram(z, np.arange(ABOVE_FLOOR, 2.0, 0.01))
    top = edges[int(np.argmax(count))]
    return float(np.median(z[np.abs(z - top - 0.005) < 0.015]))


def _in_base(u, v, distance, tilt: float, torso: float):
    """Pixels of the depth picture, with their distance, in the base frame."""
    right, down = (u - cam.WIDTH / 2) / FOCAL, (v - cam.HEIGHT / 2) / FOCAL
    x, z = NECK + _turn(cam.TILT - tilt) @ (
        np.array(cam.CAMERA_POSITION)[[0, 2]] - NECK
    )
    ahead, up = _turn(-REST_PITCH - tilt) @ np.array([distance, -down * distance])
    y = cam.CAMERA_POSITION[1] - right * distance
    return x + ahead, y, z + up + torso - TUCK["torso_lift_joint"]


def _turned(points: np.ndarray, pan: float) -> np.ndarray:
    """Points measured with the head turned to the left by `pan`, in the base frame."""
    neck = np.array([PAN_AT, 0.0])
    level = (points[:, :2] - neck) @ _turn(pan).T + neck
    return np.column_stack([level, points[:, 2]])


def _turn(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def _depth(depth, u: float, v: float, half: int, nearest: int = 50) -> float | None:
    """The distance around a pixel: the median, or a lower percentile when the patch
    may also show what is behind the thing."""
    u, v = int(u), int(v)
    patch = depth[max(v - 5, 0) : v + 6, max(u - half, 0) : u + half + 1]
    patch = patch[np.isfinite(patch) & (patch >= cam.RANGE[0])]
    return float(np.percentile(patch, nearest)) if len(patch) else None


def detections(
    found, depth, tilt: float, torso: float, kind: str, pan=0.0
) -> list[Detection]:
    """The things of COCO class `kind`, each with a position."""
    out = []
    for name, sure, box in found:
        if name != kind:
            continue
        at = position(box, depth, tilt, torso, pan)
        if at is None:
            log.info("  saw a %s, but not how far away", kind)
            continue
        out.append(Detection(name, sure, at[0], at[1]))
        log.info("  saw a %s (%.0f%%) at %.2f, %.2f, %.2f m", kind, 100 * sure, *at)
    return out


def from_place(place: Pose, robot: Pose, seen: Detection) -> Detection:
    """`seen` in the robot's frame, put in the frame of the place it stands near."""
    p = place.inverse().compose(robot).compose(Pose(seen.x, seen.y, 0.0))
    return Detection(seen.coco, seen.confidence, p.x, p.y)
