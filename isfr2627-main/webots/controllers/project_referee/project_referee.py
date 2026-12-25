"""Write where TIAGo really is, and whether it touches anything but the floor,
and where, to project/runs/truth.csv, for our measurements.

Webots runs this, not our program. The robot's own code never reads the file:
it only knows its wheels and sensors, as a real robot would.

When project/runs/reset appears, the simulation starts over with the robot at the
pose on its first line, "x y yaw", so every measurement starts from the same state.
Each further line puts a box there, "x y width depth" (two at most), or takes a drink
away, "take DRINK_1". The boxes are written to project/runs/boxes.csv for the window
that shows the real world. The single line "reload" loads the world file again, without
opening a new window.

When project/runs/nudge appears, the drink it names slides 12 cm aside: that makes the
hand close on nothing.

While project/runs/film exists, Webots films the robot from above into the file named in
it, and the camera follows. This needs a Webots that draws, so without --no-rendering.

project/runs/drinks.csv tells where the drinks really are, and how far each has tipped
over. What the robot holds is no collision, so touching a drink does not count as one.
"""

import math
from pathlib import Path

from controller import Supervisor

EVERY = 0.096  # simulated seconds between two lines
FLOOR = 0.03  # a contact above this height, in metres, is a collision
BOTTLE = 0.04, 0.24  # a little more than its radius and height, in metres

referee = Supervisor()
step = int(referee.getBasicTimeStep())
tiago = referee.getFromDef("TIAGO")
height = tiago.getField("translation").getSFVec3f()[2]
runs = Path(__file__).resolve().parents[3] / "project" / "runs"
runs.mkdir(exist_ok=True)
reset, nudge, film = runs / "reset", runs / "nudge", runs / "film"
drinks = {name: referee.getFromDef(name) for name in ("DRINK_1", "DRINK_2")}


class Film:
    """The camera: 5 m from the robot, looking 60 degrees down, over the walls."""

    AWAY, DOWN = 5.0, math.radians(60)

    def __init__(self) -> None:
        self.on, self.at = False, None
        view = referee.getRoot().getField("children")
        nodes = (view.getMFNode(i) for i in range(view.getCount()))
        self.view = next(n for n in nodes if n.getTypeName() == "Viewpoint")

    def update(self) -> None:
        if film.exists() != self.on:
            self.on = not self.on
            if self.on:
                # Looking along +y and down: a quarter turn around z, then around y.
                half, down = math.radians(45), self.DOWN / 2
                q = (
                    math.cos(half) * math.cos(down),
                    -math.sin(half) * math.sin(down),
                    math.cos(half) * math.sin(down),
                    math.sin(half) * math.cos(down),
                )
                s = math.sqrt(1 - q[0] ** 2)
                turn = [v / s for v in q[1:]] + [2 * math.acos(q[0])]
                self.view.getField("orientation").setSFRotation(turn)
                name = film.read_text().strip()
                referee.movieStartRecording(name, 1280, 720, 0, 90, 1, False)
            else:
                referee.movieStopRecording()
        if self.on:
            x, y, _ = tiago.getPosition()
            goal = x, y - self.AWAY * math.cos(self.DOWN)
            self.at = self.at or goal
            self.at = tuple(a + 0.05 * (g - a) for a, g in zip(self.at, goal))
            height = 0.8 + self.AWAY * math.sin(self.DOWN)
            self.view.getField("position").setSFVec3f([*self.at, height])


def on_a_drink(point) -> bool:
    """Whether this contact is on one of the drinks."""
    for drink in drinks.values():
        m = drink.getOrientation()
        away = [p - q for p, q in zip(point, drink.getPosition())]
        x, y, z = (
            sum(away[i] * m[3 * i + axis] for i in range(3)) for axis in range(3)
        )
        if math.hypot(x, y) < BOTTLE[0] and -0.01 < z < BOTTLE[1]:
            return True
    return False


def start_over(pose: list[float], boxes: list[list[float]], taken) -> None:
    x, y, yaw = pose
    referee.simulationReset()
    referee.step(step)
    for name in taken:
        drinks[name].getField("translation").setSFVec3f([-15, -6, 0])
    for name, (at_x, at_y, width, depth) in zip(("BOX_1", "BOX_2"), boxes):
        box = referee.getFromDef(name)
        z = box.getField("translation").getSFVec3f()[2]
        box.getField("size").setSFVec3f([width, depth, 2 * z])
        box.getField("translation").setSFVec3f([at_x, at_y, z])
    tiago.getField("translation").setSFVec3f([x, y, height])
    tiago.getField("rotation").setSFRotation([0, 0, 1, yaw])
    tiago.resetPhysics()
    tiago.restartController()


def watch(out, drinks_out) -> bool:
    """Write lines until a reset is asked for. False when Webots stops."""
    tiago.enableContactPointsTracking(step, True)
    out.write("time,x,y,yaw,touching,where\n")
    drinks_out.write("time,name,x,y,z,tipped\n")
    last, touching, where = -EVERY, 0, ""
    while referee.step(step) != -1:
        if reset.exists():
            return True
        camera.update()
        if nudge.exists():
            name, *spot = nudge.read_text().split()
            place = drinks[name].getField("translation")
            x, y, z = place.getSFVec3f()
            place.setSFVec3f([float(v) for v in spot] or [x + 0.12, y, z])
            nudge.unlink()
        points = tiago.getContactPoints(True)
        hits = [p.point for p in points if p.point[2] > FLOOR]
        hits = [p for p in hits if not on_a_drink(p)]
        touching = max(touching, len(hits))
        if hits:
            where = " ".join(f"{v:.2f}" for v in hits[0])
        now = referee.getTime()
        if now - last < EVERY - 1e-6:
            continue
        x, y, _ = tiago.getPosition()
        m = tiago.getOrientation()
        yaw = math.atan2(m[3], m[0])
        out.write(f"{now:.3f},{x:.4f},{y:.4f},{yaw:.4f},{touching},{where}\n")
        out.flush()
        for name, drink in drinks.items():
            x, y, z = drink.getPosition()
            tipped = math.degrees(math.acos(max(-1, min(1, drink.getOrientation()[8]))))
            drinks_out.write(f"{now:.3f},{name},{x:.4f},{y:.4f},{z:.4f},{tipped:.1f}\n")
        drinks_out.flush()
        last, touching, where = now, 0, ""
    return False


camera = Film()
again = True
while again:
    truth, bottles = (runs / name for name in ("truth.csv", "drinks.csv"))
    with truth.open("w") as out, bottles.open("w") as drinks_out:
        again = watch(out, drinks_out)
    if again:
        lines = reset.read_text().splitlines()
        if lines == ["reload"]:
            reset.unlink()
            referee.worldReload()
            while referee.step(step) != -1:
                pass  # until Webots stops this program
            break
        taken = [line.split()[1] for line in lines if line.startswith("take")]
        lines = [line for line in lines if not line.startswith("take")]
        pose, *boxes = [[float(v) for v in line.split()] for line in lines]
        (runs / "boxes.csv").write_text("\n".join(lines[1:]))
        (runs / "truth.csv").unlink()  # the old run must not pass for the new one
        reset.unlink()
        start_over(pose, boxes, taken)
