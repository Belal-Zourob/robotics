"""Week 3 micro-project: design two learning problems on TIAGo, train them in
MuJoCo, and measure what survives transfer to Webots.

You write `design.py` (the observations and rewards) and the three
functions below marked YOUR CODE (the measurements). The training loops
and the Webots runners are provided, and README.md explains how they work.

Run from the repository root:

    PYTHONPATH=. python3 exercises/03-training-policies/main.py train-placement
    PYTHONPATH=. python3 exercises/03-training-policies/main.py eval-placement
    PYTHONPATH=. python3 exercises/03-training-policies/main.py webots-placement --start A
    PYTHONPATH=. python3 exercises/03-training-policies/main.py eval-docking
    PYTHONPATH=. python3 exercises/03-training-policies/main.py train-docking
    PYTHONPATH=. python3 exercises/03-training-policies/main.py tolerance
    PYTHONPATH=. python3 exercises/03-training-policies/main.py webots-chain --start A

Only the two webots-* commands need Webots, with the start's world open and
running: webots/worlds/isfr_placement.wbt for A, isfr_placement_B.wbt for B,
isfr_placement_C.wbt for C.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time
from pathlib import Path

import numpy as np

from isfr.envs.base import (
    CLEARANCE_MARGIN,
    PlacementEnv,
    Pose,
    TableBox,
    action_to_pose,
    sample_placement,
    slide_in,
    travel,
)
from isfr.envs.goto import PLACEMENT, GoToEnv
from isfr.envs.goto_mujoco import GoToMujocoBackend
from isfr.envs.mujoco_env import MujocoBackend

HERE = Path(__file__).resolve().parent
PLACEMENT_POLICY = Path("placement-policy.zip")
DOCKING_POLICY = Path("docking-policy.zip")
EMPTY_FLOOR_POLICY = HERE / "goto_empty.zip"
# Placement trains for a fixed number of environment steps, with one
# gradient step per transition, so that neither a slower laptop nor fewer
# workers changes how much it learns.
PLACEMENT_STEPS = 200_000
# Docking trains for a fixed number of environment steps, so that a slower
# laptop takes longer but trains the same amount. Each PPO update uses
# DOCKING_ROLLOUT steps, as goto_empty.zip was trained with on 12 workers.
DOCKING_STEPS = 1_800_000
DOCKING_ROLLOUT = 12_288
# goto_empty.zip stores PPO's default rate, 3e-4. Continuing from it at that
# rate, the solution's docking ended at 69.0% and 56.5% on two seeds; at 1e-4
# the same seeds ended at 78.0% and 71.0%, with fewer timeouts.
DOCKING_LEARNING_RATE = 1e-4

# Training noise: the object's position is known to 2 cm and each lidar
# range to 1 cm. The robot's estimate of where things are is never exact.
OBJ_NOISE = 0.02
RANGE_NOISE = 0.01
# What each training episode's last step reports, for the rates printed
# while training. An unstable step ends an episode that says nothing about
# the policy; neither a success nor a collision, the rest are timeouts.
PLACEMENT_OUTCOMES = ("is_success",)
DOCKING_OUTCOMES = ("is_success", "collided", "unstable")
# Evaluation scenes are seeded from here, so that two policies, or a
# policy and the classical sampler, are scored on the same scenes.
EVAL_SEED = 10_000

# isfr_placement.wbt: the table, the can, and the three start poses, in the
# world frame. Each start has its own world file.
WORLD_CAN = (1.66, 0.0, 0.801)
WORLD_TABLE = TableBox(1.9, 0.0, 0.0, 0.6, 0.8, 0.74)
STARTS = {
    "A": Pose(0.0, 0.0, 0.0),
    "B": Pose(0.3, -1.2, 0.64),
    "C": Pose(0.5, 1.6, -0.85),
}


def default_workers() -> int:
    return max(1, (os.cpu_count() or 2) // 2)


# ---------------------------------------------------------------------------
# Environments. The design module supplies observe, reward and the spaces.
# ---------------------------------------------------------------------------


def make_placement_env(design, seed: int, train: bool = True) -> PlacementEnv:
    return PlacementEnv(
        MujocoBackend(seed=seed),
        design.observe,
        design.reward,
        design.OBSERVATION_SPACE,
        obj_noise=OBJ_NOISE if train else 0.0,
        range_noise=RANGE_NOISE if train else 0.0,
    )


def make_docking_env(design, seed: int, train: bool = True) -> GoToEnv:
    """Training uses the simulator's pose, which is exact. Evaluation uses
    what the robot has in Webots: odometry, with the goal re-anchored to the
    table's legs in each scan. Success is judged on the simulator's pose."""
    return GoToEnv(
        GoToMujocoBackend(
            "docking", seed=seed, pose_source="true" if train else "odometry"
        ),
        design.docking_reward,
        PLACEMENT,
        range_noise=RANGE_NOISE if train else 0.0,
        landmark_goals=not train,
    )


# ---------------------------------------------------------------------------
# Provided: the training loops.
# ---------------------------------------------------------------------------


def _factory(make, design, seed):
    return lambda: make(design, seed)


def train_placement(
    design, steps: int, workers: int, seed: int, path: Path = PLACEMENT_POLICY
) -> None:
    """SAC on `workers` copies of the placement environment, each with its
    own random scenes, for `steps` environment steps. Saves
    placement-policy.zip every five minutes and at the end. The same seed
    and number of workers repeat a run exactly, so compare designs over
    several seeds.

    SAC's default is one gradient step per step of all the workers together,
    so 4 workers would get twice the updates of 8 from the same number of
    transitions. gradient_steps=workers makes it one per transition."""
    import torch
    from stable_baselines3 import SAC
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    # The network is small enough that PyTorch's threads cost more than they
    # save: one thread trained 2.7 times faster than all of them.
    torch.set_num_threads(1)
    venv = VecMonitor(
        SubprocVecEnv(
            [
                _factory(make_placement_env, design, 1000 * seed + r)
                for r in range(workers)
            ]
        ),
        info_keywords=PLACEMENT_OUTCOMES,
    )
    model = SAC(
        "MlpPolicy",
        venv,
        learning_starts=1000,
        batch_size=256,
        gradient_steps=workers,
        seed=seed,
        verbose=0,
    )
    _learn(model, 2000, path, steps)
    venv.close()


def train_docking(
    design, steps: int, workers: int, path: Path = DOCKING_POLICY
) -> None:
    """PPO, continuing from the empty-floor policy in goto_empty.zip, on
    `workers` copies of the docking environment, for `steps` environment
    steps. Only the reward is yours, since the observation and the actions
    must match that policy. Saves docking-policy.zip every five minutes and
    at the end.

    Each PPO update uses DOCKING_ROLLOUT steps whatever the number of
    workers, so fewer workers collect longer rollouts each, never smaller
    updates. With the default of 1024 steps per worker, 4 workers made
    updates a third the size goto_empty.zip was trained with, and the
    policy ended worse than it started. The learning rate is
    DOCKING_LEARNING_RATE, a third of the rate goto_empty.zip was trained
    at."""
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

    # As in train_placement: the network is too small for PyTorch's threads.
    torch.set_num_threads(1)
    venv = VecMonitor(
        SubprocVecEnv([_factory(make_docking_env, design, r) for r in range(workers)]),
        info_keywords=DOCKING_OUTCOMES,
    )
    model = PPO.load(
        EMPTY_FLOOR_POLICY,
        env=venv,
        device="cpu",
        custom_objects={
            "n_steps": DOCKING_ROLLOUT // workers,
            "learning_rate": DOCKING_LEARNING_RATE,
        },
    )
    # The file carries goto_empty.zip's own last episodes. Drop them, so the
    # rates printed while training are this run's.
    model.ep_info_buffer = None
    _learn(model, workers * model.n_steps, path, steps)
    venv.close()


def _learn(model, chunk: int, path: Path, steps: int) -> None:
    """Train in chunks until `steps` new environment steps have passed."""
    start = time.monotonic()
    path.parent.mkdir(parents=True, exist_ok=True)
    first = model.num_timesteps
    last_save = start
    while model.num_timesteps - first < steps:
        model.learn(chunk, reset_num_timesteps=False)
        elapsed = time.monotonic() - start
        print(
            f"{elapsed:6.0f} s  {model.num_timesteps - first:9d} steps"
            f"{outcomes(model.ep_info_buffer)}",
            flush=True,
        )
        if time.monotonic() - last_save > 300:
            model.save(path)
            last_save = time.monotonic()
    model.save(path)
    print(
        f"saved {path} after {time.monotonic() - start:.0f} s, "
        f"{model.num_timesteps - first} steps"
    )


def outcomes(episodes) -> str:
    """How the last training episodes ended, as rates: success alone for
    placement, success, collision and timeout for docking. `episodes` is
    the model's ep_info_buffer, the last 100 episodes across all workers."""
    episodes = list(episodes or [])
    if not episodes:
        return ""
    n = len(episodes)

    def rate(key: str) -> float:
        return sum(bool(e.get(key)) for e in episodes) / n

    text = f"  last {n} episodes: success {100 * rate('is_success'):3.0f}%"
    if "collided" not in episodes[0]:
        return text
    timeout = 1.0 - rate("is_success") - rate("collided") - rate("unstable")
    return (
        f"{text}, collision {100 * rate('collided'):3.0f}%, "
        f"timeout {100 * timeout:3.0f}%"
    )


# ---------------------------------------------------------------------------
# YOUR CODE: the measurements. See README.md for what each must report.
# ---------------------------------------------------------------------------


def evaluate_placement(design, policy_path: Path, n: int) -> None:
    """Score the placement policy on `n` fresh scenes, seeded from EVAL_SEED,
    with make_placement_env(design, EVAL_SEED, train=False). Report the
    success rate with its 95% interval, the rate split by the number of
    walls in the scene (env.backend.layout.walls), and, on the same scenes,
    the classical sampler's success rate and median time per decision
    (isfr.envs.base.sample_placement), once as it is and once with
    nearest=True, and the policy's again with each proposal passed through
    isfr.envs.base.slide_in. Reset the scene with the same seed before each
    rival. On the scenes all four solved, also report each
    one's median distance and turning (isfr.envs.base.travel), its median
    stand-off from the can, and how many of its poses have a clearance under
    isfr.envs.base.CLEARANCE_MARGIN (Verdict.standoff, Verdict.clearance)."""
    import torch
    from stable_baselines3 import SAC

    if n <= 0:
        raise ValueError("n must be positive")
    torch.set_num_threads(1)
    model = SAC.load(policy_path, device="cpu")
    env = make_placement_env(design, EVAL_SEED, train=False)
    methods = ("policy", "policy_slide_in", "sampler_first", "sampler_nearest")
    records = {name: [] for name in methods}
    try:
        for i in range(n):
            for name in methods:
                obs, _ = env.reset(seed=EVAL_SEED + i)
                backend = env.backend
                obj = backend.start.inverse().apply(backend.layout.obj)
                walls = len(backend.layout.walls)
                started = time.perf_counter()
                if name.startswith("policy"):
                    action, _ = model.predict(obs, deterministic=True)
                    pose = action_to_pose(action, obj)
                    if name == "policy_slide_in":
                        pose, _ = slide_in(backend, pose, obj)
                    elapsed = time.perf_counter() - started
                    verdict = backend.execute(pose)
                else:
                    trace = SamplerTrace(backend)
                    pose, _ = sample_placement(
                        trace,
                        obj,
                        np.random.default_rng(EVAL_SEED + i),
                        nearest=name == "sampler_nearest",
                    )
                    elapsed = time.perf_counter() - started
                    verdict = trace.verdicts[pose] if pose is not None else None
                records[name].append(
                    {
                        "seed": EVAL_SEED + i,
                        "walls": walls,
                        "success": bool(verdict is not None and verdict.success),
                        "seconds": elapsed,
                        "distance": travel(pose)[0] if pose is not None else None,
                        "turning_deg": math.degrees(travel(pose)[1])
                        if pose is not None
                        else None,
                        "standoff": verdict.standoff if verdict is not None else None,
                        "clearance": verdict.clearance if verdict is not None else None,
                    }
                )
            if (i + 1) % 10 == 0 or i + 1 == n:
                print(f"placement: {i + 1}/{n} scenes", flush=True)
    finally:
        env.close()
    common = [
        i for i in range(n) if all(records[name][i]["success"] for name in methods)
    ]
    report = {
        "policy": str(policy_path),
        "n": n,
        "seed": EVAL_SEED,
        "common_successes": len(common),
        "methods": {},
        "records": records,
    }
    for name, rows in records.items():
        successes = sum(row["success"] for row in rows)
        by_walls = {}
        for walls in (0, 1, 2):
            group = [row for row in rows if row["walls"] == walls]
            count = sum(row["success"] for row in group)
            by_walls[str(walls)] = {
                "successes": count,
                "n": len(group),
                "percent": 100 * count / len(group) if group else None,
            }
        shared = [rows[i] for i in common]
        movement = None
        if shared:
            distances = [row["distance"] for row in shared]
            movement = {
                "distance_median_m": float(np.median(distances)),
                "distance_iqr_m": list(map(float, np.percentile(distances, [25, 75]))),
                "turning_median_deg": float(
                    np.median([row["turning_deg"] for row in shared])
                ),
                "standoff_median_m": float(
                    np.median([row["standoff"] for row in shared])
                ),
                "within_10cm": sum(
                    row["clearance"] < CLEARANCE_MARGIN for row in shared
                ),
            }
        summary = {
            "successes": successes,
            "percent": 100 * successes / n,
            "wilson95": wilson(successes, n),
            "by_walls": by_walls,
            "median_ms": 1000 * float(np.median([row["seconds"] for row in rows])),
            "common_travel": movement,
        }
        report["methods"][name] = summary
        print(
            f"{name}: {successes}/{n} ({summary['percent']:.1f}%), "
            f"95% {summary['wilson95']}, {summary['median_ms']:.2f} ms"
        )
        print(f"  walls: {by_walls}\n  common travel ({len(common)}/{n}): {movement}")
    save_report(f"placement-{policy_path.stem}-{n}.json", report)
    return report


def evaluate_docking(design, policy_path: Path, n: int) -> None:
    """Score a docking policy on `n` fresh episodes, seeded from EVAL_SEED,
    with make_docking_env(design, EVAL_SEED, train=False). Report the
    success, collision and timeout rates. Run it on goto_empty.zip before
    you train, and on your docking-policy.zip after."""
    import torch
    from stable_baselines3 import PPO

    if n <= 0:
        raise ValueError("n must be positive")
    torch.set_num_threads(1)
    model = PPO.load(policy_path, device="cpu")
    env = make_docking_env(design, EVAL_SEED, train=False)
    counts = {"success": 0, "collision": 0, "timeout": 0, "unstable": 0}
    rows = []
    try:
        for i in range(n):
            obs, _ = env.reset(seed=EVAL_SEED + i)
            for ticks in range(1, env.max_steps + 1):
                action, _ = model.predict(obs, deterministic=True)
                obs, _, terminated, truncated, info = env.step(action)
                if terminated or truncated:
                    break
            if info["unstable"]:
                outcome = "unstable"
            elif info["collided"]:
                outcome = "collision"
            elif info["is_success"]:
                outcome = "success"
            else:
                outcome = "timeout"
            counts[outcome] += 1
            rows.append({"seed": EVAL_SEED + i, "outcome": outcome, "ticks": ticks})
            if (i + 1) % 10 == 0 or i + 1 == n:
                print(f"docking: {i + 1}/{n}: {counts}", flush=True)
    finally:
        env.close()
    report = {
        "policy": str(policy_path),
        "n": n,
        "seed": EVAL_SEED,
        "counts": counts,
        "percent": {k: 100 * v / n for k, v in counts.items()},
        "episodes": rows,
    }
    print(report["percent"])
    save_report(f"docking-{policy_path.stem}-{n}.json", report)
    return report


def tolerance(n: int) -> None:
    """How far can the robot miss a placement pose before the arm can no
    longer reach the can? On `n` placement scenes, find a pose the classical
    sampler accepts, then move it by 0, 5, 10 and 20 cm in a random
    direction, and separately turn it by 5 and 10 degrees, and report the
    rate at which backend.execute(pose) still succeeds for each."""
    if n <= 0:
        raise ValueError("n must be positive")
    backend = MujocoBackend(seed=EVAL_SEED)
    cases = {
        "unmoved": (0, 0),
        "move_5cm": (0.05, 0),
        "move_10cm": (0.10, 0),
        "move_20cm": (0.20, 0),
        "turn_5deg": (0, math.radians(5)),
        "turn_10deg": (0, math.radians(10)),
    }
    counts = dict.fromkeys(cases, 0)
    eligible = 0
    for i in range(n):
        seed = EVAL_SEED + i
        backend.seed(seed)
        scene = backend.new_scene()
        pose, _ = sample_placement(backend, scene.obj, np.random.default_rng(seed))
        if pose is None:
            continue
        eligible += 1
        rng = np.random.default_rng(seed)
        direction = rng.uniform(-math.pi, math.pi)
        sign = rng.choice([-1, 1])
        for name, (offset, turn) in cases.items():
            # Every case starts from the same scene and tucked arm; the
            # sampler's final IK solution must not seed only the first case.
            backend.seed(seed)
            backend.new_scene()
            perturbed = Pose(
                pose.x + offset * math.cos(direction),
                pose.y + offset * math.sin(direction),
                pose.yaw + sign * turn,
            )
            counts[name] += bool(backend.execute(perturbed).success)
        if (i + 1) % 10 == 0 or i + 1 == n:
            print(f"tolerance: {i + 1}/{n}", flush=True)
    report = {
        "n": n,
        "eligible": eligible,
        "no_placement": n - eligible,
        "seed": EVAL_SEED,
        "counts": counts,
        "percent": {
            k: 100 * v / eligible if eligible else None for k, v in counts.items()
        },
    }
    print(
        f"Tolerance on {eligible}/{n} scenes with an accepted placement: {report['percent']}"
    )
    save_report(f"tolerance-{n}.json", report)
    return report


# ---------------------------------------------------------------------------
# Provided: the Webots runners.
# ---------------------------------------------------------------------------


def _start_frame(start: Pose):
    to_start = start.inverse()
    can = to_start.apply(WORLD_CAN)
    centre = to_start.apply([WORLD_TABLE.x, WORLD_TABLE.y])
    table = TableBox(
        float(centre[0]),
        float(centre[1]),
        WORLD_TABLE.yaw - start.yaw,
        WORLD_TABLE.length,
        WORLD_TABLE.width,
        WORLD_TABLE.height,
    )
    return can, table


def webots_run(
    design, start_name: str, docking_path: Path | None, refine: bool = False
):
    """One trial: your placement policy proposes a pose from the start pose,
    and the base drives there. With `refine`, isfr.envs.base.slide_in first
    moves the pose in along its bearing, checked without moving. Without `docking_path`, drive_to drives all
    the way. With it, drive_to drives to a pose 0.8 m out, then your docking
    policy covers the rest, its goal anchored to the table's legs. Prints the
    proposed pose and the pose reached by odometry, both in the world frame,
    for comparison with the scene tree."""
    import torch
    from stable_baselines3 import PPO, SAC

    from isfr.envs.drive import drive_to
    from isfr.envs.goto_webots import chain_drive, policy_drive
    from isfr.envs.webots_env import WebotsBackend
    from isfr.robot import Robot

    start = STARTS[start_name]
    can, table = _start_frame(start)
    torch.set_num_threads(1)
    placement = SAC.load(PLACEMENT_POLICY, device="cpu")
    docking = PPO.load(docking_path, device="cpu") if docking_path is not None else None
    holder = {}

    def drive(robot, goal, timeout=30.0):
        if docking is None:
            return drive_to(robot, goal, timeout)
        at = holder["backend"]._origin.compose(Pose(table.x, table.y, table.yaw))
        known = TableBox(at.x, at.y, at.yaw, table.length, table.width, table.height)
        return chain_drive(policy_drive(docking, table=known), drive_to)(
            robot, goal, timeout
        )

    with Robot(timeout_ms=5000) as robot:
        info = robot.describe()
        print(f"connected: {len(info['devices'])} devices", flush=True)
        # Loading the kinematic model can exceed the bridge's two-second
        # sync watchdog. Finish setup before asking it to wait for steps.
        backend = WebotsBackend(robot, can, table, drive=drive)
        holder["backend"] = backend
        env = PlacementEnv(
            backend, design.observe, design.reward, design.OBSERVATION_SPACE
        )
        robot.sync(True)
        obs, _ = env.reset()
        action, _ = placement.predict(obs, deterministic=True)
        pose = action_to_pose(action, can)
        if refine:
            first = backend.check(pose).standoff
            pose, checks = slide_in(backend, pose, can)
            print(
                f"slide_in: stand-off {first:.3f} m to "
                f"{backend.check(pose).standoff:.3f} m in {checks} checks"
            )
        proposed = start.compose(pose)
        t0 = robot.time()
        verdict = backend.execute(pose)
        seconds = robot.time() - t0
        reached = start.compose(verdict.achieved)
        robot.drive(0.0, 0.0)
        robot.sync(False)
    off = math.hypot(reached.x - proposed.x, reached.y - proposed.y)
    turn = math.degrees(abs(math.remainder(reached.yaw - proposed.yaw, 2 * math.pi)))
    print(f"start {start_name}, drive {'chain' if docking else 'drive_to'}")
    print(
        f"proposed (world):             x {proposed.x:.3f} y {proposed.y:.3f} yaw {proposed.yaw:.3f}"
    )
    print(
        f"reached by odometry (world):  x {reached.x:.3f} y {reached.y:.3f} yaw {reached.yaw:.3f}"
    )
    print(f"off by {off:.3f} m and {turn:.1f} deg by odometry, in {seconds:.1f} s")
    print(f"verdict: success {verdict.success}, IK residual {verdict.residual:.3f} m")
    print(
        f"stand-off {verdict.standoff:.3f} m, clearance {verdict.clearance:.3f} m, "
        "at the pose reached"
    )
    print("now read the Tiago node's translation and rotation in the scene tree")


# ---------------------------------------------------------------------------


def run(design, evaluate_placement, evaluate_docking, tolerance) -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("train-placement")
    p.add_argument("--policy", type=Path, default=PLACEMENT_POLICY)
    p.add_argument("--steps", type=int, default=PLACEMENT_STEPS)
    p.add_argument("--workers", type=int, default=default_workers())
    p.add_argument("--seed", type=int, default=0)
    p = sub.add_parser("train-docking")
    p.add_argument("--policy", type=Path, default=DOCKING_POLICY)
    p.add_argument("--steps", type=int, default=DOCKING_STEPS)
    p.add_argument("--workers", type=int, default=default_workers())
    p = sub.add_parser("eval-placement")
    p.add_argument("--policy", type=Path, default=PLACEMENT_POLICY)
    p.add_argument("--n", type=int, default=200)
    p = sub.add_parser("eval-docking")
    p.add_argument("--policy", type=Path, default=EMPTY_FLOOR_POLICY)
    p.add_argument("--n", type=int, default=200)
    p = sub.add_parser("tolerance")
    p.add_argument("--n", type=int, default=100)
    p = sub.add_parser("webots-placement")
    p.add_argument("--start", choices=sorted(STARTS), required=True)
    p.add_argument("--slide-in", action="store_true")
    p = sub.add_parser("webots-chain")
    p.add_argument("--start", choices=sorted(STARTS), required=True)
    p.add_argument("--policy", type=Path, default=DOCKING_POLICY)
    p.add_argument("--slide-in", action="store_true")
    args = parser.parse_args()

    if hasattr(args, "n") and args.n <= 0:
        parser.error("--n must be positive")
    if hasattr(args, "steps") and (args.steps <= 0 or args.workers <= 0):
        parser.error("--steps and --workers must be positive")
    if args.cmd == "train-docking" and DOCKING_ROLLOUT % args.workers:
        parser.error("docking workers must divide 12288 (for example 1, 2, 4, 6 or 8)")

    if args.cmd == "train-placement":
        train_placement(design, args.steps, args.workers, args.seed, args.policy)
    elif args.cmd == "train-docking":
        train_docking(design, args.steps, args.workers, args.policy)
    elif args.cmd == "eval-placement":
        evaluate_placement(design, args.policy, args.n)
    elif args.cmd == "eval-docking":
        evaluate_docking(design, args.policy, args.n)
    elif args.cmd == "tolerance":
        tolerance(args.n)
    elif args.cmd == "webots-placement":
        webots_run(design, args.start, None, args.slide_in)
    else:
        webots_run(design, args.start, args.policy, args.slide_in)


def wilson(successes: int, total: int) -> tuple[float, float]:
    """95% Wilson score interval, in percent; defined even at 0/n or n/n."""
    if total <= 0 or not 0 <= successes <= total:
        raise ValueError("Wilson interval needs 0 <= successes <= total and total > 0")
    z = 1.959963984540054
    p = successes / total
    scale = 1 + z * z / total
    centre = (p + z * z / (2 * total)) / scale
    half = z * math.sqrt(p * (1 - p) / total + z * z / (4 * total * total)) / scale
    return (
        0.0 if successes == 0 else max(0.0, 100 * (centre - half)),
        100.0 if successes == total else min(100.0, 100 * (centre + half)),
    )


def save_report(name: str, report: dict) -> None:
    """Keep raw counts and settings beside the exercise for reproducible tables."""
    folder = HERE / "out"
    folder.mkdir(exist_ok=True)
    path = folder / name
    path.write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    print(f"wrote {path}", flush=True)


class SamplerTrace:
    """Retain the selected candidate's actual verdict; do not run IK twice."""

    def __init__(self, backend):
        self.backend = backend
        self.verdicts = {}

    def execute(self, pose):
        verdict = self.backend.execute(pose)
        self.verdicts[pose] = verdict
        return verdict


if __name__ == "__main__":
    import design

    run(design, evaluate_placement, evaluate_docking, tolerance)
