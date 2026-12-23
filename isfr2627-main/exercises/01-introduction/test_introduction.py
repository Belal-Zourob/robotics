"""Algorithm checks; the ideal base does not model Webots slip or casters."""

import importlib.util
import math
from pathlib import Path

import cv2
import numpy as np
import pytest

spec = importlib.util.spec_from_file_location(
    "introduction", Path(__file__).with_name("main.py")
)
introduction = importlib.util.module_from_spec(spec)
spec.loader.exec_module(introduction)


class IdealRobot:
    def __init__(self, yaw=0.0, stuck=False):
        self.x, self.y, self.yaw = 0.0, 0.0, yaw
        self.linear, self.angular = 0.0, 0.0
        self.stuck = stuck
        self.commands = []

    def pose(self):
        return {"x": self.x, "y": self.y, "yaw": self.yaw}

    def drive(self, linear, angular):
        self.linear, self.angular = linear, angular
        self.commands.append((linear, angular))

    def sleep(self, seconds):
        if not self.stuck:
            self.x += self.linear * math.cos(self.yaw) * seconds
            self.y += self.linear * math.sin(self.yaw) * seconds
            self.yaw = introduction.angle_error(self.yaw + self.angular * seconds, 0)


@pytest.mark.parametrize("yaw", [0.0, 3.13, -3.13, 1.2])
def test_square_turns_right_and_returns_home(yaw):
    robot = IdealRobot(yaw)
    poses = introduction.drive_square(robot)
    assert len(poses) == 5
    assert introduction.closure_error(poses) < 0.05
    assert abs(introduction.angle_error(yaw, poses[-1]["yaw"])) < math.radians(1.1)
    for corner, pose in enumerate(poses[1:], 1):
        assert abs(
            introduction.angle_error(yaw - corner * math.pi / 2, pose["yaw"])
        ) < math.radians(1.1)
    assert robot.commands[-1] == (0.0, 0.0)


def test_stuck_base_times_out_and_stops():
    robot = IdealRobot(stuck=True)
    with pytest.raises(TimeoutError):
        introduction.drive_square(robot)
    assert robot.commands[-1] == (0.0, 0.0)


@pytest.mark.parametrize("side", [0, -1, float("nan"), float("inf")])
def test_invalid_side_never_moves(side):
    robot = IdealRobot()
    with pytest.raises(ValueError):
        introduction.drive_square(robot, side)
    assert not robot.commands


def test_closure_error_uses_position_not_heading():
    assert (
        introduction.closure_error(
            [{"x": 1, "y": 2, "yaw": 0}, {"x": 4, "y": 6, "yaw": 2}]
        )
        == 5
    )
    with pytest.raises(ValueError):
        introduction.closure_error([])


def test_camera_png_preserves_pixels(tmp_path):
    frame = np.array([[[10, 20, 240, 255], [250, 30, 5, 255]]], dtype=np.uint8)

    class CameraRobot:
        def camera(self):
            return frame

    path = tmp_path / "images" / "frame.png"
    assert introduction.capture_frame(CameraRobot(), str(path)) == frame.shape
    np.testing.assert_array_equal(cv2.imread(str(path), cv2.IMREAD_UNCHANGED), frame)


def test_camera_reports_write_failure(tmp_path, monkeypatch):
    class CameraRobot:
        def camera(self):
            return np.zeros((2, 2, 4), dtype=np.uint8)

    monkeypatch.setattr(cv2, "imwrite", lambda *args: False)
    with pytest.raises(OSError):
        introduction.capture_frame(CameraRobot(), str(tmp_path / "frame.png"))
