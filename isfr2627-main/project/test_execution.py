"""The executor against a pretend world: every fault is repaired or explained."""

from pathlib import Path

import pytest
from rdflib import URIRef

from isfr.knowledge.ontology import ISFR
from isfr.planning.plans import Step, replay
from isfr.skills.base import Atom, Termination
from isfr.skills.catalogue import default_registry
from isfr.testing import Scripted
from project import execution
from project.execution import execute
from project.knowledge import APARTMENT, load_knowledge, load_order
from project.main import KITCHEN, SINK_EDGE
from project.planning import make_plan
from project.simulation import SimulatedWorld
from project.state import State

TASK = Path(__file__).with_name("task.json")


@pytest.fixture
def state():
    kg = load_knowledge()
    return State(kg, load_order(TASK, kg))


def has(state, drink):
    return Atom("has", (state.order.person, str(drink))) in state.atoms()


def run(state, **faults):
    world = SimulatedWorld(state, **faults)
    return execute(state, world.make_skill), world


def test_without_faults_one_plan_is_enough(state):
    result, world = run(state)
    assert result.delivered and result.plans == 1
    assert len(world.ran) == 6
    assert has(state, state.order.drinks[0])


def test_the_state_follows_the_catalogue_exactly(state):
    steps, before = make_plan(state), state.atoms()
    run(state)
    after = {(a.predicate, a.args) for a in state.atoms()}
    assert after == replay(before, steps, default_registry()).state


def test_a_detour_is_repaired_by_driving_without_a_new_plan(state):
    result, _ = run(state, shut=(SINK_EDGE,))
    assert result.delivered and result.plans == 1
    assert state.kg.is_blocked(URIRef(APARTMENT + SINK_EDGE))
    assert has(state, state.order.drinks[0])


def test_a_closed_kitchen_needs_a_new_plan_for_another_drink(state):
    result, _ = run(state, shut=KITCHEN)
    assert result.delivered and result.plans == 2
    assert has(state, state.order.drinks[1])


def test_a_missing_drink_is_unlearned_and_another_is_fetched(state):
    first, second = state.order.drinks
    result, _ = run(state, gone=(first,))
    assert result.delivered and has(state, second)
    assert state.kg.belief.value(first, ISFR.objectAt) is None


def test_a_drink_lost_on_the_way_is_replaced_by_another(state):
    """The robot finds its hand empty at the table: `hand-over` says so."""
    first, second = state.order.drinks
    world = SimulatedWorld(state)
    make, dropped = world.make_skill, []

    def drop_once(step):
        if step.skill == "hand-over" and not dropped:
            dropped.append(step.arguments[0])
            return Scripted(verdict=Termination.failed(execution.LOST))
        return make(step)

    result = execute(state, drop_once)
    assert dropped == [first] and result.delivered and has(state, second)
    assert state.kg.belief.value(first, ISFR.objectAt) is None


def test_a_failed_grasp_positions_the_base_again(state):
    result, world = run(state, fail={"grasp": 1})
    assert result.delivered and has(state, state.order.drinks[0])
    assert world.ran.count("place-base-for") == 2
    assert world.ran.count("navigate-to") == 2


def test_after_two_failed_grasps_the_next_drink_is_fetched(state):
    first, second = state.order.drinks
    result, _ = run(state, fail={"grasp": 2})
    assert result.delivered and has(state, second)
    # It is still believed to be there: it was seen, only not grasped.
    assert state.kg.belief.value(first, ISFR.objectAt) is not None


def test_no_drink_at_all_stops_with_a_reason(state):
    result, _ = run(state, gone=state.order.drinks)
    assert not result.delivered and "no plan" in result.reason
    assert not state.delivered


def test_a_failed_hand_over_never_releases_the_drink_elsewhere(state):
    result, world = run(state, fail={"hand-over": 9})
    assert not result.delivered
    assert state.held == state.order.drinks[0]
    assert "release" not in world.ran


def test_a_lost_robot_stops(state):
    class Lost(Scripted):
        place = None

    result = execute(state, lambda step: Lost(verdict=Termination.failed("lost")))
    assert not result.delivered and result.reason == "the robot is lost"


def test_a_step_whose_precondition_broke_is_not_started(state):
    """The way back closes while the robot is grasping."""
    world = SimulatedWorld(state)

    def make_skill(step: Step):
        if step.skill == "grasp":
            for name in KITCHEN:
                state.kg.block(URIRef(APARTMENT + name))
        return world.make_skill(step)

    result = execute(state, make_skill)
    assert not result.delivered and "no plan" in result.reason
    assert world.ran.count("navigate-to") == 1


def test_a_skill_that_keeps_failing_cannot_loop_forever(state):
    class Stuck(Scripted):
        place = state.order.start

    result = execute(state, lambda step: Stuck(verdict=Termination.failed("stuck")))
    assert not result.delivered and result.plans == execution.MAX_PLANS
