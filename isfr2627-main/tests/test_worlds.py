"""The placement world's three starts are three files. They must stay identical
but for Tiago's translation and rotation."""

import re
from pathlib import Path

import pytest

WORLDS = Path(__file__).resolve().parents[1] / "webots" / "worlds"
STARTS = {
    "isfr_placement.wbt": ("0 0 0.095", "0 0 1 0"),
    "isfr_placement_B.wbt": ("0.3 -1.2 0.095", "0 0 1 0.64"),
    "isfr_placement_C.wbt": ("0.5 1.6 0.095", "0 0 1 -0.85"),
}


def tiago_pose(text: str) -> tuple[str, str]:
    m = re.search(
        r"^Tiago \{\n  translation (.+)\n  rotation (.+)\n", text, re.MULTILINE
    )
    assert m, "no Tiago node with translation and rotation first"
    return m.group(1), m.group(2)


def without_pose(text: str) -> list[str]:
    body = re.sub(
        r"^(Tiago \{\n)  translation .+\n  rotation .+\n",
        r"\1",
        text,
        flags=re.MULTILINE,
    )
    return [line for line in body.splitlines() if not line.startswith("#")]


@pytest.mark.parametrize("name", sorted(STARTS))
def test_start_pose(name):
    assert tiago_pose((WORLDS / name).read_text()) == STARTS[name]


@pytest.mark.parametrize("name", ["isfr_placement_B.wbt", "isfr_placement_C.wbt"])
def test_same_world_but_the_pose(name):
    a = without_pose((WORLDS / "isfr_placement.wbt").read_text())
    assert without_pose((WORLDS / name).read_text()) == a


def test_the_blocked_obstacle_world_is_the_open_one_plus_the_plug():
    def body(name):
        text = (WORLDS / name).read_text()
        return [line for line in text.splitlines() if line and not line.startswith("#")]

    a = body("isfr_obstacles.wbt")
    b = body("isfr_obstacles_blocked.wbt")
    assert b[: len(a)] == a
    extra = "\n".join(b[len(a) :])
    assert extra.startswith("SolidBox {") and 'name "plug"' in extra
    assert tiago_pose((WORLDS / "isfr_obstacles.wbt").read_text()) == (
        "0 0 0.095",
        "0 0 1 0",
    )
