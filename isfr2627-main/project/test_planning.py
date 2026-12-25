"""From settings file to plan, with no simulator."""

import json
from pathlib import Path

import pytest

from isfr.knowledge.ontology import ISFR
from project.knowledge import load_knowledge, load_order
from project.planning import make_plan
from project.state import State

SETTINGS = json.loads(Path(__file__).with_name("task.json").read_text())
KITCHEN = ["kitchen_door__sink_place", "kitchen_door__round_table_place"]


@pytest.fixture
def load(tmp_path):
    def make(**changes):
        path = tmp_path / "task.json"
        path.write_text(json.dumps({**SETTINGS, **changes}))
        kg = load_knowledge()
        return kg, load_order(path, kg)

    return make


def drink_in(steps):
    return next(str(s.arguments[0]).split("#")[1] for s in steps if s.skill == "grasp")


def test_the_order_becomes_six_steps(load):
    kg, order = load()
    steps = make_plan(State(kg, order))
    assert [s.skill for s in steps] == [
        "navigate-to",
        "place-base-for",
        "reach-to",
        "grasp",
        "navigate-to",
        "hand-over",
    ]
    assert drink_in(steps) == SETTINGS["drinks"][0]


def test_a_drink_that_is_gone_is_replaced_by_the_next(load):
    kg, order = load()
    kg.belief.remove((order.drinks[0], ISFR.objectAt, None))
    assert drink_in(make_plan(State(kg, order))) == SETTINGS["drinks"][1]


def test_a_drink_behind_blocked_edges_is_replaced_by_the_next(load):
    kg, order = load(blocked=KITCHEN)
    assert drink_in(make_plan(State(kg, order))) == SETTINGS["drinks"][1]


def test_no_reachable_drink_means_no_plan(load):
    kg, order = load(drinks=SETTINGS["drinks"][:1], blocked=KITCHEN)
    assert make_plan(State(kg, order)) is None


@pytest.mark.parametrize(
    "change",
    [
        {"start": "nowhere"},
        {"place": "nowhere"},
        {"drinks": ["nothing"]},
        {"drinks": []},
        {"blocked": ["nothing"]},
    ],
)
def test_a_typo_in_the_settings_is_an_error(load, change):
    with pytest.raises(ValueError, match=next(iter(change))):
        load(**change)
