"""Week 1 micro-project: drive a closed square and ask whether you believe
the robot.

Part A runs against webots/worlds/isfr_motor_test.wbt, Part B against
webots/worlds/isfr_devices.wbt. See README.md for how to start each and
what the Self Check expects.

Run from the repository root:

    PYTHONPATH=. python3 exercises/01-introduction/main.py --part a
"""

import argparse
import math
from pathlib import Path

import cv2

from isfr.robot import Robot

SIDE_LENGTH_M = 1.0
CONTROL_PERIOD_S = 0.064
LINEAR_SPEED = 0.12
ANGULAR_SPEED = 0.35
POSITION_TOLERANCE_M = 0.01
ANGLE_TOLERANCE_RAD = math.radians(1)


def angle_error(target: float, current: float) -> float:
    """Shortest signed heading difference, including across -pi/pi."""
    return math.atan2(math.sin(target - current), math.cos(target - current))


def drive_side(robot: Robot, side: float, heading: float) -> None:
    """Drive a measured side while correcting heading; odometry can still slip."""
    start = robot.pose()
    budget = math.ceil((side / LINEAR_SPEED * 3 + 10) / CONTROL_PERIOD_S)
    for _ in range(budget):
        pose = robot.pose()
        progress = (pose["x"] - start["x"]) * math.cos(heading) + (
            pose["y"] - start["y"]
        ) * math.sin(heading)
        remaining = side - progress
        if remaining <= POSITION_TOLERANCE_M:
            return
        correction = max(
            -ANGULAR_SPEED, min(ANGULAR_SPEED, 2 * angle_error(heading, pose["yaw"]))
        )
        robot.drive(linear=min(LINEAR_SPEED, max(0.025, remaining)), angular=correction)
        robot.sleep(CONTROL_PERIOD_S)
    raise TimeoutError("Straight segment did not finish within its control budget")


def turn_right(robot: Robot, heading: float) -> None:
    """Turn to an absolute heading using the measured yaw."""
    for _ in range(math.ceil(30 / CONTROL_PERIOD_S)):
        error = angle_error(heading, robot.pose()["yaw"])
        if abs(error) <= ANGLE_TOLERANCE_RAD:
            return
        speed = math.copysign(min(ANGULAR_SPEED, max(0.06, abs(error))), error)
        robot.drive(linear=0.0, angular=speed)
        robot.sleep(CONTROL_PERIOD_S)
    raise TimeoutError("Right turn did not finish within its control budget")


def drive_square(robot: Robot, side: float = SIDE_LENGTH_M) -> list[dict]:
    """Drive four sides and four right turns, returning the pose at the
    start and after each corner. Five poses for a closed square.

    There is no turn_to() in isfr.robot -- the base API is drive(linear,
    angular) and sleep(). Working out how to turn ninety degrees is the
    exercise. Open loop (angular velocity times time) is a legitimate
    first answer, and closing the loop on pose()["yaw"] beats it.

    Feedback does not remove caster-wheel transients or wheel slip. Check
    the real path in Webots as well as the reported closure error; this
    implementation has not yet been validated against Webots physics.
    """
    if not math.isfinite(side) or side <= 0:
        raise ValueError("side must be a finite, positive distance in metres")
    poses = []
    try:
        robot.drive(linear=0.0, angular=0.0)
        robot.sleep(0.5)
        poses.append(dict(robot.pose()))
        initial_heading = poses[0]["yaw"]
        for corner in range(4):
            heading = initial_heading - corner * math.pi / 2
            drive_side(robot, side, heading)
            robot.drive(linear=0.0, angular=0.0)
            robot.sleep(0.3)
            turn_right(robot, heading - math.pi / 2)
            robot.drive(linear=0.0, angular=0.0)
            robot.sleep(0.3)
            pose = dict(robot.pose())
            poses.append(pose)
            print(
                f"corner {corner + 1}: x={pose['x']:.3f} "
                f"y={pose['y']:.3f} yaw={pose['yaw']:.3f}"
            )
    finally:
        robot.drive(linear=0.0, angular=0.0)
    return poses


def closure_error(poses: list[dict]) -> float:
    """Straight-line distance in metres between the first and last pose."""
    if len(poses) < 2:
        raise ValueError("At least a start and an end pose are required")
    return math.hypot(poses[-1]["x"] - poses[0]["x"], poses[-1]["y"] - poses[0]["y"])


def capture_frame(robot: Robot, path: str) -> tuple[int, ...]:
    """Save one camera frame as a PNG at `path`, returning its shape."""
    destination = Path(path)
    if destination.suffix.lower() != ".png":
        raise ValueError("Camera output must have a .png extension")
    frame = robot.camera()
    destination.parent.mkdir(parents=True, exist_ok=True)
    # Robot.camera() returns BGRA, exactly the channel order OpenCV writes.
    if not cv2.imwrite(str(destination), frame):
        raise OSError(f"Could not write camera frame to {destination}")
    return frame.shape


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--part",
        choices=("a", "b"),
        required=True,
        help="a: the square, in isfr_motor_test.wbt. b: the camera and a sensor, in isfr_devices.wbt",
    )
    parser.add_argument(
        "--side", type=float, default=SIDE_LENGTH_M, help="square side in metres"
    )
    parser.add_argument(
        "--out", default="frame.png", help="where Part B writes the camera frame"
    )
    args = parser.parse_args()

    if not math.isfinite(args.side) or args.side <= 0:
        parser.error("--side must be finite and greater than zero")

    with Robot() as robot:
        info = robot.describe()
        print(
            f"connected: {len(info['devices'])} devices, "
            f"basic time step {info['basic_time_step']} ms"
        )

        if args.part == "a":
            poses = drive_square(robot, args.side)
            start, end = poses[0], poses[-1]
            print(
                f"start: x={start['x']:.3f} y={start['y']:.3f} yaw={start['yaw']:.3f}"
            )
            print(f"end:   x={end['x']:.3f} y={end['y']:.3f} yaw={end['yaw']:.3f}")
            print(f"closure error: {closure_error(poses):.3f} m")
        else:
            shape = capture_frame(robot, args.out)
            print(f"saved {args.out} {shape}")
            print("sonar:", robot.sonar()["values"])


if __name__ == "__main__":
    main()
