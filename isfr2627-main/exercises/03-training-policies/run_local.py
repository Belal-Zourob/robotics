"""Run the complete local experiment; each stage keeps its own log.

Run from the repository root with the .venv Python. No Webots is launched.
The Webots trials remain a separate physical-transfer check after training.
"""

import argparse
import hashlib
import importlib.metadata
import json
import os
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out"


def write_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, indent=2), encoding="utf-8")
    temporary.replace(path)


def update_results():
    placement = json.loads((OUT / "placement-placement-policy-200.json").read_text())
    baseline = json.loads((OUT / "docking-goto_empty-200.json").read_text())
    docking = json.loads((OUT / "docking-docking-policy-200.json").read_text())
    tolerance = json.loads((OUT / "tolerance-100.json").read_text())
    status = json.loads((OUT / "training-status.json").read_text())
    lines = [
        "## Automatisch gemeten lokale resultaten",
        "",
        "Volledige lokale run; ruwe data, versies en logs staan in `out/`.",
        "",
        "| Stap | Duur (min) |",
        "|---|---:|",
    ]
    for stage in status["stages"]:
        lines.append(f"| {stage['name']} | {stage['seconds'] / 60:.1f} |")
    lines += [
        "",
        "| Placement | Succes | Wilson 95% | 0/1/2 muren | Mediaan (ms) |",
        "|---|---:|---|---|---:|",
    ]
    for name, method in placement["methods"].items():
        lo, hi = method["wilson95"]
        groups = ", ".join(
            f"{x['successes']}/{x['n']}" for x in method["by_walls"].values()
        )
        lines.append(
            f"| {name} | {method['successes']}/200 ({method['percent']:.1f}%) "
            f"| {lo:.1f}–{hi:.1f}% | {groups} | {method['median_ms']:.2f} |"
        )
    lines += [
        "",
        f"Gemeenschappelijke successen: {placement['common_successes']}/200.",
        "",
        "| Methode | Afstand mediaan (m) | Afstand Q1–Q3 (m) | Draaien (°) | Stand-off (m) | Binnen 10 cm |",
        "|---|---:|---|---:|---:|---:|",
    ]
    for name, method in placement["methods"].items():
        m = method["common_travel"]
        if m is None:
            lines.append(f"| {name} | n.v.t. | n.v.t. | n.v.t. | n.v.t. | n.v.t. |")
            continue
        q1, q3 = m["distance_iqr_m"]
        lines.append(
            f"| {name} | {m['distance_median_m']:.3f} | {q1:.3f}–{q3:.3f} "
            f"| {m['turning_median_deg']:.1f} | {m['standoff_median_m']:.3f} "
            f"| {m['within_10cm']} |"
        )
    lo, hi = placement["methods"]["policy"]["wilson95"]
    separate = hi < 74.5 or lo > 85.4
    lines += [
        "",
        (
            f"Het eigen 95%-interval {'overlapt niet met' if separate else 'overlapt met'} "
            "het gepubliceerde naïeve interval van 74,5–85,4%. "
            "Dit is een vergelijking met het cursusresultaat, geen eigen hertraining van de naïeve policy."
        ),
        "",
        "| Dockingpolicy | Succes | Botsing | Timeout | Instabiel |",
        "|---|---:|---:|---:|---:|",
    ]
    for name, result in (("goto_empty", baseline), ("docking-policy", docking)):
        percentages = [
            f"{result['percent'][key]:.1f}%"
            for key in ("success", "collision", "timeout", "unstable")
        ]
        lines.append(f"| {name} | " + " | ".join(percentages) + " |")
    gain = docking["percent"]["success"] - baseline["percent"]["success"]
    lines += [
        "",
        (
            f"Verschil: {gain:+.1f} procentpunten; "
            f"de richtwaarde van +10 is {'gehaald' if gain >= 10 else 'niet gehaald'}."
        ),
        "",
        (
            f"Tolerance: {tolerance['eligible']}/100 scènes hadden een aanvaarde placement; "
            "percentages gebruiken dat aantal als noemer."
        ),
        "",
        "| Afwijking | IK-succes |",
        "|---|---:|",
    ]
    for name, percentage in tolerance["percent"].items():
        value = "n.v.t." if percentage is None else f"{percentage:.1f}%"
        lines.append(f"| {name} | {value} |")
    lines += [
        "",
        (
            "**Nog uit te voeren:** Webots-starts A, B en C voor placement en docking, "
            "met echte scene-tree-posities. Lokale training bewijst geen overdracht naar Webots."
        ),
        "",
    ]
    path = HERE / "RESULTS.md"
    content = path.read_text(encoding="utf-8")
    marker = "<!-- LOCAL_RESULTS -->"
    content = (
        content.split(marker)[0].rstrip() + "\n\n" + marker + "\n" + "\n".join(lines)
    )
    path.write_text(content, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    if args.workers <= 0 or 12288 % args.workers:
        parser.error("workers must be a positive divisor of 12288")
    OUT.mkdir(exist_ok=True)
    lock_path = OUT / "training.lock"
    try:
        lock = lock_path.open("x")
    except FileExistsError:
        parser.error(
            f"A run is already registered in {lock_path}; inspect training-status.json first"
        )
    lock.write(str(os.getpid()))
    lock.close()
    state = {
        "pid": os.getpid(),
        "status": "running",
        "workers": args.workers,
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "stages": [],
        "versions": {
            name: importlib.metadata.version(name)
            for name in (
                "mujoco",
                "numpy",
                "scipy",
                "torch",
                "stable-baselines3",
                "gymnasium",
            )
        },
        "source_sha256": {
            name: hashlib.sha256((HERE / name).read_bytes()).hexdigest()
            for name in ("main.py", "design.py")
        },
    }
    env = dict(
        os.environ, PYTHONPATH=str(ROOT), OMP_NUM_THREADS="1", MKL_NUM_THREADS="1"
    )
    stages = [
        (
            "train-placement",
            [
                "train-placement",
                "--steps",
                "200000",
                "--workers",
                str(args.workers),
                "--seed",
                "0",
            ],
        ),
        ("eval-placement", ["eval-placement", "--n", "200"]),
        ("tolerance", ["tolerance", "--n", "100"]),
        ("baseline-docking", ["eval-docking", "--n", "200"]),
        (
            "train-docking",
            ["train-docking", "--steps", "1800000", "--workers", str(args.workers)],
        ),
        (
            "eval-docking",
            ["eval-docking", "--policy", "docking-policy.zip", "--n", "200"],
        ),
    ]
    try:
        for name, arguments in stages:
            state["current_stage"] = name
            write_json(OUT / "training-status.json", state)
            started = time.monotonic()
            # A complete baseline measured earlier in this checkout is reusable.
            cached = OUT / "docking-goto_empty-200.json"
            if name == "baseline-docking" and cached.exists():
                result = json.loads(cached.read_text())
                if result["n"] != 200 or result["seed"] != 10000:
                    raise ValueError(
                        "Cached baseline has different evaluation settings"
                    )
                state["stages"].append({"name": name, "seconds": 0, "cached": True})
                continue
            log_path = OUT / f"{name}.log"
            print(f"START {name}: {log_path}", flush=True)
            with log_path.open("w", encoding="utf-8") as log:
                child = subprocess.Popen(
                    [sys.executable, "-u", str(HERE / "main.py"), *arguments],
                    cwd=ROOT,
                    env=env,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0,
                )
                state["child_pid"] = child.pid
                write_json(OUT / "training-status.json", state)
                code = child.wait()
            if code:
                raise RuntimeError(
                    f"{name} failed with exit code {code}; see {log_path}"
                )
            state["stages"].append(
                {"name": name, "seconds": time.monotonic() - started}
            )
            state.pop("child_pid", None)
            write_json(OUT / "training-status.json", state)
            print(f"DONE {name}", flush=True)
        update_results()
        state["status"] = "complete"
        state["current_stage"] = None
    except BaseException as exc:
        state["status"] = "failed"
        state["error"] = repr(exc)
        raise
    finally:
        write_json(OUT / "training-status.json", state)
        lock_path.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
