"""Two live windows beside Webots: what the robot thinks, and how it really is.

    python -m project.view

Leave it open; it follows every drive. It is its own program, so drawing never slows
the robot down, and it only reads two files:

- runs/belief.json, written by the robot's own program: its map and its estimate;
- runs/truth.csv, written by the referee in Webots: where the robot really is.

The robot reads neither, so nothing in the right window can help it.
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path

from isfr.envs.base import Pose
from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.topology import Hint, compose, edges, invert
from project.knowledge import DATA, load_knowledge

RUNS = Path(__file__).with_name("runs")
BELIEF = RUNS / "belief.json"
TRUTH = RUNS / "truth.csv"
COMMAS = 5  # in a full line of truth.csv; the last line may be half written
WORLD = DATA.parents[1] / "webots" / "worlds" / "project_apartment.wbt"
EVERY = 200  # milliseconds between two pictures
ROBOT = 0.27  # metres, the base's radius

# Footprints in metres, read from the protos; a table's size is in the world file.
SIZES = {
    "Sofa": (1.0, 1.8),
    "Armchair": (1.0, 1.1),
    "Bed": (2.1, 1.75),
    "Desk": (0.7, 1.2),
    "Chair": (0.5, 0.5),
    "WoodenChair": (0.45, 0.46),
    "Television": (0.1, 1.0),
    "WashingMachine": (0.73, 0.77),
    "Toilet": (0.7, 0.58),
    "RoundTable": (1.2, 1.2),
}
# In the kitchen everything stands in one row, which the world file nests deeper.
KITCHEN = {"Oven": 0.6, "Worktop": 0.6, "KitchenSink": 0.6, "Fridge": 0.7}


def name(iri) -> str:
    return str(iri).split("#")[1]


def tell(route, pose: Pose) -> None:
    """Write what the robot thinks now. `route` is the running DriveRoute. Poses are
    in the frame of the place where the route started: the robot has no other."""
    frame = invert(route.started)

    def seen_from_start(p) -> list[float]:
        h = compose(frame, Hint(p.x, p.y, p.yaw))
        return [h.x, h.y, h.yaw]

    belief = {
        "source": name(route.source),
        "target": name(route.target),
        "pose": seen_from_start(pose),
        "aim": seen_from_start(route.point),
        "route": [name(e.target) for e in route.ahead],
        "at": name(route.place) if route.place else None,
        "blocked": [
            name(e.iri)
            for e in edges(route.kg)
            if e.authored and route.kg.is_blocked(e.iri)
        ],
    }
    draft = BELIEF.with_suffix(".tmp")
    draft.write_text(json.dumps(belief))
    draft.rename(BELIEF)  # in one go, so the window never reads half a file


def layout(kg: KnowledgeGraph, start: str, at: Hint) -> dict[str, Hint]:
    """Where each place lies when `start` lies at `at`, from the hints alone."""
    found, todo = {start: at}, [start]
    out: dict[str, list] = {}
    for edge in edges(kg):
        out.setdefault(name(edge.source), []).append(edge)
    while todo:
        here = todo.pop(0)
        for edge in out.get(here, []):
            if name(edge.target) not in found:
                found[name(edge.target)] = compose(found[here], edge.hint)
                todo.append(name(edge.target))
    return found


def furniture() -> list[tuple[str, float, float, float, tuple[float, float]]]:
    """(class, x, y, yaw, size) of what stands in the real apartment."""
    out = []
    for kind, body in re.findall(
        r"^(\w+) \{\n(.*?)^\}", WORLD.read_text(), re.MULTILINE | re.DOTALL
    ):
        size = SIZES.get(kind)
        if kind == "Table":
            size = tuple(
                map(
                    float,
                    re.search(r"^  size (\S+) (\S+)", body, re.MULTILINE).groups(),
                )
            )
        if size is None:
            continue
        x, y = re.search(r"^  translation (\S+) (\S+)", body, re.MULTILINE).groups()
        turned = re.search(r"^  rotation \S+ \S+ (\S+) (\S+)", body, re.MULTILINE)
        yaw = math.copysign(1, float(turned[1])) * float(turned[2]) if turned else 0.0
        out.append((kind, float(x), float(y), yaw, size))
    for thing in json.loads((DATA / "world.json").read_text())["objects"]:
        if side := KITCHEN.get(thing["class"]):
            out.append((thing["class"], thing["x"], thing["y"], 0.0, (side, side)))
    return out


def box(ax, x, y, yaw, size, **style):
    from matplotlib.patches import Rectangle

    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = -size[0] / 2, -size[1] / 2
    corner = (x + c * dx - s * dy, y + s * dx + c * dy)
    return ax.add_patch(Rectangle(corner, *size, angle=math.degrees(yaw), **style))


def robot(ax, x, y, yaw, color) -> list:
    """The base as a circle with its heading."""
    from matplotlib.patches import Circle

    body = ax.add_patch(Circle((x, y), ROBOT, color=color, zorder=5))
    tip = (x + 0.5 * math.cos(yaw), y + 0.5 * math.sin(yaw))
    (nose,) = ax.plot([x, tip[0]], [y, tip[1]], color="black", lw=2, zorder=6)
    return [body, nose]


class Belief:
    """The left window: the graph, the estimate, and the way the robot wants to go."""

    def __init__(self, ax) -> None:
        self.ax, self.kg = ax, load_knowledge()
        self.drawn: list = []
        self.trail: list = []
        self.start = self.last = None

    def map(self, start: str) -> None:
        """Draw the map once per starting place. The robot has no world coordinates;
        only for drawing do we lay the starting place where it lies in the world."""
        from project.drive import places

        self.ax.clear()
        prepare(self.ax, "Wat de robot denkt: plaatsen, verbindingen, schatting")
        self.drawn, self.start = [], start
        world = places()[start]
        self.origin = Hint(world.x, world.y, world.yaw)
        self.at = layout(self.kg, start, self.origin)
        self.lines = {}
        for edge in edges(self.kg):
            if edge.authored:
                a, b = self.at[name(edge.source)], self.at[name(edge.target)]
                (line,) = self.ax.plot([a.x, b.x], [a.y, b.y], color="0.7", zorder=1)
                self.lines[name(edge.iri)] = line
        for place, p in self.at.items():
            self.ax.plot(p.x, p.y, "o", color="0.4", ms=5, zorder=2)
            self.ax.annotate(
                place, (p.x, p.y), (4, 4), textcoords="offset points", fontsize=7
            )

    def update(self) -> None:
        try:
            text = BELIEF.read_text()
        except FileNotFoundError:
            return
        if text == self.last:
            return
        self.last, b = text, json.loads(text)
        fresh = self.trail and math.dist(self.trail[-1], b["pose"][:2]) > 1.0
        if b["source"] != self.start or fresh:
            self.trail = []
            self.map(b["source"])
        for artist in self.drawn:
            artist.remove()
        for iri, line in self.lines.items():
            shut = iri in b["blocked"]
            line.set(color="red" if shut else "0.7", ls="--" if shut else "-")
        here, aim = (compose(self.origin, Hint(*b[k])) for k in ("pose", "aim"))
        self.trail.append(b["pose"][:2])
        path = [compose(self.origin, Hint(x, y, 0)) for x, y in self.trail]
        way = [here, *(self.at[p] for p in b["route"])]
        self.drawn = [
            *self.ax.plot([p.x for p in path], [p.y for p in path], "C0-", lw=1),
            *self.ax.plot(
                [p.x for p in way], [p.y for p in way], "C2-", lw=3, alpha=0.6
            ),
            *self.ax.plot(aim.x, aim.y, "x", color="C3", ms=10, mew=3, zorder=7),
            *robot(self.ax, here.x, here.y, here.yaw, "C0"),
            self.ax.text(
                0.01,
                0.01,
                f"van {b['source']} naar {b['target']}, laatst bereikt: {b['at']}\n"
                "groen: route   kruis: waar hij nu heen rijdt   rood: geblokkeerd",
                transform=self.ax.transAxes,
                fontsize=8,
            ),
        ]


class Reality:
    """The right window: walls, furniture and where the robot really is."""

    def __init__(self, ax) -> None:
        self.ax, self.drawn, self.trail = ax, [], []
        prepare(ax, "De echte wereld: muren, meubels, echte positie")
        for wall in json.loads((DATA / "world.json").read_text())["walls"]:
            box(ax, wall["x"], wall["y"], wall["yaw"], wall["size"], color="0.25")
        for kind, x, y, yaw, size in furniture():
            box(ax, x, y, yaw, size, fc="#e3c9a0", ec="#8a6d3b")
            ax.text(x, y, kind, fontsize=6, ha="center", va="center")

    def update(self) -> None:
        try:
            rows = TRUTH.read_text().splitlines()[1:]
        except FileNotFoundError:
            return
        boxes = RUNS / "boxes.csv"
        lines = boxes.read_text().splitlines() if boxes.exists() else []
        rows = [r.split(",") for r in rows if r.count(",") == COMMAS]
        if not rows or not rows[-1][3]:
            return
        x, y, yaw = map(float, rows[-1][1:4])
        path = [(float(r[1]), float(r[2])) for r in rows[::5]]
        touching = rows[-1][4] not in ("", "0")
        for artist in self.drawn:
            artist.remove()
        self.drawn = [
            *(self._crate(*map(float, line.split())) for line in lines),
            *self.ax.plot(*zip(*path), "C1-", lw=1),
            *robot(self.ax, x, y, yaw, "red" if touching else "C1"),
            self.ax.text(
                0.01,
                0.01,
                "robot raakt iets aan" if touching else "robot raakt niets aan",
                transform=self.ax.transAxes,
                fontsize=8,
            ),
        ]

    def _crate(self, x, y, width, depth):
        return box(self.ax, x, y, 0.0, (width, depth), fc="#c0392b", ec="black")


def prepare(ax, title: str) -> None:
    ax.set(title=title, xlim=(-13.2, 0.6), ylim=(-13.5, 0.4), aspect="equal")
    ax.tick_params(labelsize=7)


def main() -> None:
    import matplotlib.pyplot as plt

    windows = []
    for i, (title, view) in enumerate((("Robot", Belief), ("Wereld", Reality))):
        figure, ax = plt.subplots(num=title, figsize=(7.5, 7.5), layout="constrained")
        shown = view(ax)
        if hasattr(figure.canvas.manager, "window"):
            figure.canvas.manager.window.wm_geometry(f"+{40 + i * 780}+60")
        timer = figure.canvas.new_timer(EVERY)

        def tick(shown=shown, figure=figure):
            shown.update()
            figure.canvas.draw_idle()

        timer.add_callback(tick)
        timer.start()
        windows.append(timer)  # a timer nobody holds stops
    plt.show()


if __name__ == "__main__":
    main()
