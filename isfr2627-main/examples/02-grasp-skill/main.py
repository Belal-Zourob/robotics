"""Runs the `grasp` and `release` skills through the registry and reports
each termination — the P1.2 done-condition: a skill runs to termination in
Webots, and success and failure are distinguishable by the caller.

The skills are resolved by name (`default_registry().load(...)`), never
imported directly — that is what the registry is for, and it is what the
knowledge graph and the planner will do later. Their preconditions and
effects are read straight off the spec, with no robot involved.

In `isfr_devices.wbt` there is nothing between the jaws, so `grasp`
terminates in *failure* ("gripper closed on nothing") — the real failure
termination, not an error. `release` then runs from the closed gripper and
terminates in *success*. Grasping something for real needs an object in the
jaws, which is P1.3's reaching skill (or a manual object in the world); see
README.md.

Pass --sync to drive the bridge in synchronous-step mode. The skill code is
identical either way: its per-tick wait (`robot.wait_for_sample()`) blocks
for the next sample free-running and steps the simulator in sync mode.
"""

import argparse

from isfr.robot import Robot
from isfr.skills import default_registry


def _show_spec(registry, name: str) -> None:
    spec = registry.spec(name)
    kind = "learned" if spec.learned else "provided"
    print(f"\n{name} ({kind})")
    print(f"  preconditions: {', '.join(str(a) for a in spec.preconditions) or '-'}")
    print(f"  effects:       {', '.join(str(a) for a in spec.effects) or '-'}")


def _run(registry, name: str, robot: Robot):
    skill = registry.load(name)(robot)
    print(f"running {name}...")
    verdict = skill.run_to_completion()
    print(f"  -> {verdict.outcome.value.upper()}: {verdict.reason}")
    print(f"  finger at {robot.gripper_position():.3f}")
    return verdict


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--sync",
        action="store_true",
        help="advance the simulator only on step() (reproducible; used for evaluation)",
    )
    args = parser.parse_args()

    registry = default_registry()
    # Read the contract with no robot in the picture at all.
    _show_spec(registry, "grasp")
    _show_spec(registry, "release")

    with Robot() as robot:
        if args.sync:
            robot.sync(True)
            print("\nsync mode: the simulator advances only on step()")

        print()
        grasp_verdict = _run(registry, "grasp", robot)
        release_verdict = _run(registry, "release", robot)

    print(
        f"\nterminations: grasp={grasp_verdict.outcome.value}, "
        f"release={release_verdict.outcome.value} "
        f"({'distinguishable' if grasp_verdict.outcome is not release_verdict.outcome else 'same'})"
    )


if __name__ == "__main__":
    main()
