"""Drives the base, reads a camera frame, moves the arm to a commanded
configuration, and closes the gripper — using only isfr.robot. See README.md
for how to start the world this connects to.

This is the P1.1 done-condition: run it from a plain venv, with
scripts/webots-env.sh never sourced and WEBOTS_HOME unset, while
isfr_devices.wbt is open in a separate Webots process.

Pass --sync to drive the bridge in synchronous-step mode: the simulator
advances only on step(), so the run is reproducible tick for tick. That is
the mode evaluation uses; the default free-running mode is closer to how a
deployed controller sees the robot. The script body is identical either way
— robot.sleep() waits in simulation time and steps or blocks as needed.
"""

import argparse

from isfr.robot import Robot


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sync",
        action="store_true",
        help="advance the simulator only on step() (reproducible; used for evaluation)",
    )
    args = parser.parse_args()

    with Robot() as robot:
        info = robot.describe()
        print(
            f"connected: {len(info['devices'])} devices, "
            f"basic time step {info['basic_time_step']} ms"
        )

        if args.sync:
            robot.sync(True)
            print("sync mode: the simulator advances only on step()")

        print("driving forward for 1s...")
        robot.drive(linear=0.2, angular=0.0)
        robot.sleep(1.0)
        robot.drive(linear=0.0, angular=0.0)
        robot.sleep(0.1)
        pose = robot.pose()
        print(
            f"pose after driving: x={pose['x']:.3f} y={pose['y']:.3f} yaw={pose['yaw']:.3f}"
        )

        frame = robot.camera()
        print(f"camera frame: {frame.shape} {frame.dtype}")

        print("moving the arm to a stowed-ish configuration...")
        results = robot.set_joints(
            {
                "torso_lift_joint": 0.2,
                "arm_1_joint": 1.5,
                "arm_2_joint": 0.5,
                "arm_3_joint": 0.0,
                "arm_4_joint": 1.5,
            }
        )
        print("joint command results:", results)

        print("closing the gripper...")
        robot.gripper_close()
        robot.sleep(1.0)
        robot.gripper_stop()
        print(f"gripper finger at {robot.gripper_position():.4f}")
        print("opening the gripper...")
        robot.gripper_open()
        robot.sleep(0.5)


if __name__ == "__main__":
    main()
