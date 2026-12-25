"""`fetch` as one action: chosen when it fits, expanded before it runs."""

import logging
from pathlib import Path

import pytest

from isfr.skills.catalogue import default_registry
from project.execution import execute
from project.knowledge import load_knowledge, load_order
from project.meta_actions import meta_actions
from project.planning import make_plan
from project.simulation import SimulatedWorld
from project.state import State


@pytest.fixture
def state():
    kg = load_knowledge()
    return State(kg, load_order(Path(__file__).with_name("task.json"), kg))


def chosen(caplog) -> list[str]:
    marker = "planner chose: "
    lines = [r.getMessage() for r in caplog.records]
    return [x.removeprefix(marker) for x in lines if x.startswith(marker)]


def test_only_fetch_is_loaded_with_its_derived_contract():
    (fetch,) = meta_actions()
    assert (len(fetch.steps), len(fetch.preconditions), len(fetch.effects)) == (
        6,
        6,
        11,
    )


def test_the_planner_picks_fetch_and_the_executor_gets_plain_skills(state, caplog):
    caplog.set_level(logging.INFO, "project")
    steps = make_plan(state)
    assert chosen(caplog)[0].startswith("(fetch ")
    assert len(steps) == 6
    assert all(s.skill in default_registry() for s in steps)


def test_a_repair_halfway_a_fetch_uses_only_the_steps_still_needed(state, caplog):
    caplog.set_level(logging.INFO, "project")
    result = execute(state, SimulatedWorld(state, fail={"grasp": 1}).make_skill)
    first, second = chosen(caplog)
    assert result.delivered
    assert first.startswith("(fetch ") and "fetch" not in second
    assert second.startswith("(place-base-for ")
