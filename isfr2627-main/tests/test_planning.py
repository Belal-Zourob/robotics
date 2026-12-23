"""P1.5: PDDL from the registry and the graph (week 6 spec, 5.1 to 5.4).

Published with week 7, with isfr/planning/: until then generating the
domain and the problem is the week 6 micro-project.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest
from rdflib import RDF, URIRef
from unified_planning.io import PDDLReader

import isfr
from isfr.knowledge.graph import KnowledgeGraph
from isfr.knowledge.ontology import ISFR
from isfr.planning.pddl import Delivery, Task, domain, problem, write
from isfr.planning.plans import Composite, Replay, Step, cost, expand, replay
from isfr.planning.solve import solve
from isfr.skills.base import Atom
from isfr.skills.catalogue import default_registry
from isfr.skills.registry import Registry, SkillSpec
from isfr.testing import SMALL

T = lambda name: URIRef(SMALL + name)
PLANNABLE = {
    "navigate-to",
    "place-base-for",
    "reach-to",
    "grasp",
    "release",
    "hand-over",
}

A = lambda predicate, *args, negated=False: Atom(predicate, args, negated)
FETCH = Composite(
    "fetch",
    (
        ("?from", ISFR.Place),
        ("?src", ISFR.Place),
        ("?drink", ISFR.Drink),
        ("?dst", ISFR.Place),
        ("?person", ISFR.Person),
    ),
    (
        A("at", "?from"),
        A("reachable", "?from", "?src"),
        A("object-at", "?drink", "?src"),
        A("gripper-empty"),
        A("reachable", "?src", "?dst"),
        A("person-at", "?person", "?dst"),
    ),
    (
        A("at", "?dst"),
        A("has", "?person", "?drink"),
        A("gripper-empty"),
        A("at", "?from", negated=True),
        A("gripper-at", "?drink", negated=True),
        A("base-placed-for", "?drink", negated=True),
        A("object-at", "?drink", "?src", negated=True),
        A("at", "?src", negated=True),
        A("base-placed", negated=True),
        A("arm-placed", negated=True),
        A("holding", "?drink", negated=True),
    ),
    (
        "(navigate-to ?from ?src)",
        "(place-base-for ?drink ?src)",
        "(reach-to ?drink)",
        "(grasp ?drink ?src)",
        "(navigate-to ?src ?dst)",
        "(hand-over ?drink ?person ?dst)",
    ),
)


@pytest.fixture
def stocked(small_kg):
    small_kg.belief.add((T("bottle_1"), RDF.type, ISFR.Bottle))
    small_kg.belief.add((T("bottle_1"), ISFR.objectAt, T("sink_place")))
    return small_kg


def _task(*blocked: str) -> Task:
    return Task(
        T("sofa_place"),
        (Delivery("ann", T("sofa_place"), T("bottle_1")),),
        tuple(T(b) for b in blocked),
    )


def _true(prob) -> set[tuple[str, tuple[str, ...]]]:
    return {
        (k.fluent().name, tuple(a.object().name for a in k.args))
        for k, v in prob.explicit_initial_values.items()
        if v.bool_constant_value()
    }


def test_the_domain_holds_exactly_the_plannable_skills():
    d = domain(default_registry())
    assert {a.name for a in d.actions} == PLANNABLE
    assert set(d.fluents) == {
        "at",
        "reachable",
        "object-at",
        "base-placed-for",
        "base-placed",
        "arm-placed",
        "gripper-empty",
        "gripper-at",
        "holding",
        "has",
        "person-at",
    }


def test_the_initial_state_is_closed_world(stocked):
    encoded = problem(stocked, _task(), default_registry())
    places = ("kitchen_door", "lounge_door", "sink_place", "sofa_place")
    expected = {("reachable", (p, q)) for p in places for q in places}
    expected |= {
        ("at", ("sofa_place",)),
        ("object-at", ("bottle_1", "sink_place")),
        ("person-at", ("ann", "sofa_place")),
        ("gripper-empty", ()),
    }
    assert _true(encoded.problem) == expected
    assert encoded.objects["bottle_1"] == T("bottle_1")
    assert encoded.objects["ann"] == "ann"


def test_blocked_edges_apply_to_a_copy(stocked):
    encoded = problem(stocked, _task("hatch", "e2"), default_registry())
    assert ("reachable", ("sofa_place", "sink_place")) not in _true(encoded.problem)
    assert not stocked.is_blocked(T("hatch"))


@pytest.mark.parametrize(
    "task, field",
    [
        (Task(T("nowhere"), ()), "start"),
        (
            Task(T("sofa_place"), (Delivery("ann", T("sofa_place"), T("ghost")),)),
            "drink",
        ),
        (Task(T("sofa_place"), (), (T("no_such_edge"),)), "blocked"),
    ],
)
def test_a_task_naming_something_absent_is_rejected(stocked, task, field):
    with pytest.raises(ValueError, match=f"task field '{field}'"):
        problem(stocked, task, default_registry())


def test_a_task_loads_from_json(tmp_path):
    path = tmp_path / "t.json"
    path.write_text(
        json.dumps(
            {
                "start": SMALL + "sofa_place",
                "deliveries": [
                    {
                        "person": "ann",
                        "person_place": SMALL + "sofa_place",
                        "drink": SMALL + "bottle_1",
                    }
                ],
                "blocked": [SMALL + "hatch"],
            }
        )
    )
    assert Task.load(path) == _task("hatch")


def test_the_written_files_parse(stocked, tmp_path):
    domain_path, problem_path = write(
        problem(stocked, _task(), default_registry()), tmp_path
    )
    parsed = PDDLReader().parse_problem(str(domain_path), str(problem_path))
    assert {a.name for a in parsed.actions} == PLANNABLE


def test_import_isfr_planning_is_light():
    code = (
        "import sys, isfr.planning, isfr.planning.pddl;"
        "print(sorted(m for m in ('mujoco', 'torch', 'zmq', 'ultralytics') if m in sys.modules))"
    )
    out = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        check=True,
        cwd=Path(isfr.__file__).resolve().parents[1],
    )
    assert out.stdout.strip() == "[]"


def test_a_fetch_is_six_registered_steps(stocked):
    steps = solve(problem(stocked, _task(), default_registry()), "fast-downward-opt")
    assert [s.skill for s in steps] == [
        "navigate-to",
        "place-base-for",
        "reach-to",
        "grasp",
        "navigate-to",
        "hand-over",
    ]
    assert steps[0] == Step("navigate-to", (T("sofa_place"), T("sink_place")))
    assert steps[3] == Step("grasp", (T("bottle_1"), T("sink_place")))
    assert steps[-1].arguments == (T("bottle_1"), "ann", T("sofa_place"))
    registry = default_registry()
    for step in steps:
        assert len(step.arguments) == len(registry.spec(step.skill).parameters)


def test_no_route_to_the_drink_is_no_plan(stocked):
    assert solve(problem(stocked, _task("e1", "hatch"), default_registry())) is None


@pytest.fixture
def two_bottles(stocked):
    stocked.belief.add((T("bottle_2"), RDF.type, ISFR.Bottle))
    stocked.belief.add((T("bottle_2"), ISFR.objectAt, T("lounge_door")))
    return stocked


def _class_task(*blocked: str) -> Task:
    return Task(
        T("sofa_place"),
        (Delivery("ann", T("sofa_place"), drink_class=ISFR.Bottle),),
        tuple(T(b) for b in blocked),
    )


def test_a_class_goal_fetches_a_reachable_drink_of_the_class(two_bottles):
    encoded = problem(two_bottles, _class_task("e1", "hatch"), default_registry())
    plan = solve(encoded)
    handed = [s for s in plan if s.skill == "hand-over"]
    assert handed and handed[0].arguments[0] == T("bottle_2")


def test_a_named_drink_problem_has_no_wanted_fluent(stocked):
    prob = problem(stocked, _task(), default_registry()).problem
    assert "wanted" not in {f.name for f in prob.fluents}


def test_a_class_with_no_grounded_drink_is_rejected(stocked):
    task = Task(
        T("sofa_place"), (Delivery("ann", T("sofa_place"), drink_class=ISFR.WineGlass),)
    )
    with pytest.raises(ValueError, match="drink_class"):
        problem(stocked, task, default_registry())


def test_pyperplan_refuses_a_class_goal(two_bottles):
    encoded = problem(two_bottles, _class_task(), default_registry())
    with pytest.raises(ValueError, match="pyperplan.*drink_class"):
        solve(encoded, "pyperplan")


@pytest.mark.parametrize(
    "delivery",
    (
        {"person": "ann", "person_place": SMALL + "sofa_place"},
        {
            "person": "ann",
            "person_place": SMALL + "sofa_place",
            "drink": SMALL + "bottle_1",
            "drink_class": str(ISFR.Bottle),
        },
    ),
)
def test_a_delivery_names_exactly_one_drink_field(tmp_path, delivery):
    path = tmp_path / "task.json"
    path.write_text(
        json.dumps({"start": SMALL + "sofa_place", "deliveries": [delivery]})
    )
    with pytest.raises(ValueError, match="exactly one"):
        Task.load(path)


def test_a_task_file_may_name_a_drink_class(tmp_path):
    path = tmp_path / "task.json"
    delivery = {
        "person": "ann",
        "person_place": SMALL + "sofa_place",
        "drink_class": str(ISFR.Bottle),
    }
    path.write_text(
        json.dumps({"start": SMALL + "sofa_place", "deliveries": [delivery]})
    )
    assert Task.load(path).deliveries[0] == Delivery(
        "ann", T("sofa_place"), None, ISFR.Bottle
    )


def test_two_class_deliveries_for_one_person_are_rejected(two_bottles):
    task = Task(
        T("sofa_place"),
        (
            Delivery("ann", T("sofa_place"), drink_class=ISFR.Bottle),
            Delivery("ann", T("sofa_place"), drink_class=ISFR.Bottle),
        ),
    )
    with pytest.raises(ValueError, match="drink_class"):
        problem(two_bottles, task, default_registry())


def _fetch(**changes) -> Composite:
    return Composite(**{**FETCH.__dict__, **changes})


def test_domain_emits_an_action_per_composite():
    d = domain(default_registry(), (FETCH,))
    action = next(a for a in d.actions if a.name == "fetch")
    assert [p.name for p in action.parameters] == [
        "from",
        "src",
        "drink",
        "dst",
        "person",
    ]
    assert [p.type.name for p in action.parameters] == [
        "place",
        "place",
        "drink",
        "place",
        "person",
    ]


def test_a_composite_carries_exactly_the_annotations_it_was_given():
    d = domain(default_registry(), (FETCH,))
    action = next(a for a in d.actions if a.name == "fetch")
    assert len(action.preconditions) == len(FETCH.preconditions) == 6
    assert len(action.effects) == len(FETCH.effects) == 11
    assert {str(p) for p in action.preconditions} == {
        "at(from)",
        "reachable(from, src)",
        "object-at(drink, src)",
        "gripper-empty",
        "reachable(src, dst)",
        "person-at(person, dst)",
    }
    assert sorted(
        (
            e.fluent.fluent().name,
            tuple(x.parameter().name for x in e.fluent.args),
            e.value.is_true(),
        )
        for e in action.effects
    ) == sorted(
        (a.predicate, tuple(x.removeprefix("?") for x in a.args), not a.negated)
        for a in FETCH.effects
    )


def test_a_composite_shares_the_skills_fluents():
    d = domain(default_registry(), (FETCH,))
    names = {a.name for a in d.actions}
    assert {"navigate-to", "fetch"} <= names
    at = d.fluents["at"]
    for name in ("navigate-to", "fetch"):
        action = next(a for a in d.actions if a.name == name)
        used = {e.fluent.fluent() for e in action.effects} | {
            f.fluent() for p in action.preconditions for f in _fluents(p)
        }
        assert at in used


def _fluents(expression):
    if expression.is_fluent_exp():
        yield expression
    for arg in expression.args:
        yield from _fluents(arg)


def test_domain_without_composites_is_unchanged():
    one = domain(default_registry())
    two = domain(default_registry(), ())
    assert one.actions == two.actions
    assert one.fluents == two.fluents


def test_an_untyped_composite_parameter_raises():
    bad = _fetch(parameters=FETCH.parameters[:4] + (("?person", None),))
    with pytest.raises(ValueError, match=r"fetch.*\?person"):
        domain(default_registry(), (bad,))


def test_an_unmapped_parameter_class_raises():
    bad = _fetch(parameters=(("?from", ISFR.Room),) + FETCH.parameters[1:])
    with pytest.raises(ValueError, match="Room"):
        domain(default_registry(), (bad,))


def test_a_composite_named_after_a_skill_raises():
    with pytest.raises(ValueError, match="grasp"):
        domain(default_registry(), (_fetch(name="grasp"),))


def test_a_composite_parameter_no_step_uses_raises():
    extra = _fetch(parameters=FETCH.parameters + (("?spare", ISFR.Place),))
    with pytest.raises(ValueError, match=r"fetch.*\?spare"):
        domain(default_registry(), (extra,))


PICK_FROM = Composite(
    "pick-from",
    (("?obj", ISFR.Container), ("?place", ISFR.Place)),
    (A("at", "?place"), A("object-at", "?obj", "?place"), A("gripper-empty")),
    (
        A("holding", "?obj"),
        A("base-placed"),
        A("arm-placed"),
        A("gripper-empty", negated=True),
        A("gripper-at", "?obj", negated=True),
        A("base-placed-for", "?obj", negated=True),
        A("object-at", "?obj", "?place", negated=True),
    ),
    (
        "(place-base-for ?obj ?place)",
        "(reach-to ?obj)",
        "(grasp ?obj ?place)",
    ),
)


def _action(encoded, name):
    return next(a for a in encoded.problem.actions if a.name == name)


def test_cost_counts_primitive_steps():
    assert cost(FETCH) == 6


def test_cost_of_a_nested_composite_counts_through():
    outer = Composite(
        "outer",
        FETCH.parameters,
        FETCH.preconditions,
        FETCH.effects,
        (
            "(fetch ?from ?src ?drink ?dst ?person)",
            "(release ?drink ?dst)",
        ),
    )
    assert cost(outer, (FETCH,)) == 7
    assert cost(outer) == 2


def test_a_composite_with_no_steps_has_no_cost():
    with pytest.raises(ValueError, match="empty-one"):
        cost(_fetch(name="empty-one", steps=()))


def test_the_problem_carries_a_cost_metric(stocked):
    e = problem(stocked, _task(), default_registry(), (PICK_FROM,))
    metric = e.problem.quality_metrics[0]
    assert metric.get_action_cost(_action(e, "grasp")).constant_value() == 1
    assert metric.get_action_cost(_action(e, "pick-from")).constant_value() == 3


def test_the_written_domain_declares_action_costs(stocked, tmp_path):
    e = problem(stocked, _task(), default_registry(), (PICK_FROM,))
    domain_path, problem_path = write(e, tmp_path)
    assert "action-costs" in domain_path.read_text()
    assert "total-cost" in problem_path.read_text()


def test_problem_without_composites_has_the_same_actions_as_before(stocked):
    e = problem(stocked, _task(), default_registry())
    assert {a.name for a in e.problem.actions} == PLANNABLE


def test_a_plan_may_use_a_composite(stocked):
    e = problem(stocked, _task(), default_registry(), (PICK_FROM,))
    steps = solve(e, "fast-downward")
    assert "pick-from" in [s.skill for s in steps]


def test_problem_without_composites_carries_no_metric(stocked):
    e = problem(stocked, _task(), default_registry())
    assert e.problem.quality_metrics == []


FETCH_PLAN = [Step("fetch", ("p1", "p2", "b", "p3", "ann"))]
START = (
    A("at", "p1"),
    A("reachable", "p1", "p2"),
    A("reachable", "p2", "p3"),
    A("object-at", "b", "p2"),
    A("person-at", "ann", "p3"),
    A("gripper-empty"),
)


def _calls(name, steps):
    return Composite(name, (("?a", ISFR.Place),), (), (), steps)


def test_expand_replaces_a_composite_by_its_steps():
    out = expand(FETCH_PLAN, (FETCH,), default_registry())
    assert [s.skill for s in out] == [
        "navigate-to",
        "place-base-for",
        "reach-to",
        "grasp",
        "navigate-to",
        "hand-over",
    ]
    assert out[0].arguments == ("p1", "p2")
    assert out[5].arguments == ("b", "ann", "p3")


def test_expand_recurses_through_a_nested_composite():
    outer = Composite(
        "outer",
        FETCH.parameters,
        FETCH.preconditions,
        FETCH.effects,
        ("(fetch ?from ?src ?drink ?dst ?person)", "(release ?drink)"),
    )
    out = expand(
        [Step("outer", ("p1", "p2", "b", "p3", "ann"))],
        (outer, FETCH),
        default_registry(),
    )
    assert [s.skill for s in out][-2:] == ["hand-over", "release"]
    assert len(out) == 7
    assert all(s.skill not in ("outer", "fetch") for s in out)


def test_expand_leaves_a_flat_plan_alone():
    plan = [Step("navigate-to", ("p1", "p2")), Step("reach-to", ("b",))]
    assert expand(plan, (FETCH,), default_registry()) == plan


def test_expand_rejects_a_cycle():
    ping = _calls("ping", ("(pong ?a)",))
    pong = _calls("pong", ("(ping ?a)",))
    with pytest.raises(ValueError, match=r"ping.*pong"):
        expand([Step("ping", ("p1",))], (ping, pong), default_registry())


def test_cost_rejects_a_cycle_by_name():
    ping = _calls("ping", ("(pong ?a)",))
    pong = _calls("pong", ("(ping ?a)",))
    with pytest.raises(ValueError, match=r"ping.*pong"):
        cost(ping, (ping, pong))


def test_expand_rejects_an_unknown_call():
    bad = _calls("bad", ("(navigate-to ?a ?a)", "(fly ?a)"))
    with pytest.raises(ValueError, match=r"bad.*step 1.*fly"):
        expand([Step("bad", ("p1",))], (bad,), default_registry())


def test_replay_reaches_the_goal_for_an_expanded_fetch_plan():
    registry = default_registry()
    result = replay(START, expand(FETCH_PLAN, (FETCH,), registry), registry)
    assert isinstance(result, Replay)
    assert result.failed is None
    assert ("has", ("ann", "b")) in result.state
    assert ("at", ("p3",)) in result.state
    assert ("holding", ("b",)) not in result.state


def test_replay_reports_the_first_failing_step():
    registry = default_registry()
    without = [a for a in START if a.predicate != "gripper-empty"]
    result = replay(without, expand(FETCH_PLAN, (FETCH,), registry), registry)
    assert result.failed == (2, Atom("gripper-empty"))


def test_replay_binds_a_precondition_to_the_step_arguments():
    registry = default_registry()
    result = replay([A("at", "p1")], [Step("navigate-to", ("p1", "p2"))], registry)
    assert result.failed == (0, A("reachable", "p1", "p2"))


def test_replay_checks_a_negated_precondition():
    spec = SkillSpec("probe", ("obj",), (A("holding", "?obj", negated=True),), ())
    probe = Registry()
    probe.register(spec)
    assert replay([], [Step("probe", ("b",))], probe).failed is None
    held = replay([A("holding", "b")], [Step("probe", ("b",))], probe)
    assert held.failed == (0, A("holding", "b", negated=True))


def test_expand_and_replay_reject_a_wrong_argument_count():
    registry = default_registry()
    with pytest.raises(ValueError, match="fetch.*5"):
        expand([Step("fetch", ("p1",))], (FETCH,), registry)
    with pytest.raises(ValueError, match="navigate-to.*2"):
        replay([], [Step("navigate-to", ("p1",))], registry)


def test_replay_applies_deletes_before_adds():
    registry = default_registry()
    atoms = [A("at", "p"), A("reachable", "p", "p")]
    result = replay(atoms, [Step("navigate-to", ("p", "p"))], registry)
    assert result.failed is None
    assert ("at", ("p",)) in result.state


def test_a_weakened_precondition_plans_but_fails_the_replay():
    apartment = "https://isfr.tsiogkas.me/apartment#"
    data = Path(isfr.__file__).parent.parent / "data" / "apartment"
    kg = KnowledgeGraph.load(data / "map.ttl")
    kg.belief.parse(data / "beliefs.ttl", format="turtle")
    task = Task(
        URIRef(apartment + "sofa2_place"),
        (
            Delivery(
                "ann",
                URIRef(apartment + "sofa_place"),
                URIRef("https://isfr.tsiogkas.me/belief#worktop_place-bottle-1"),
            ),
        ),
        (URIRef(apartment + "sofa2_place__corridor_opening"),),
    )
    registry = default_registry()
    weak = _fetch(
        preconditions=tuple(
            p for p in FETCH.preconditions if A("reachable", "?from", "?src") != p
        )
    )

    assert solve(problem(kg, task, registry)) is None
    plan = solve(problem(kg, task, registry, (weak,)))
    assert [s.skill for s in plan] == ["fetch"]

    result = replay(
        [A("at", "sofa2_place"), A("gripper-empty")],
        expand(
            [
                Step(
                    "fetch",
                    tuple(str(a).rsplit("#", 1)[-1] for a in plan[0].arguments),
                )
            ],
            (weak,),
            registry,
        ),
        registry,
    )
    assert result.failed == (0, A("reachable", "sofa2_place", "worktop_place"))


def test_isfr_planning_imports_nothing_heavy():
    code = (
        "import sys, isfr.planning, isfr.planning.pddl, isfr.planning.plans, "
        "isfr.planning.solve\n"
        "banned = ['isfr.knowledge.meta_actions', 'torch', 'mujoco', 'zmq', 'ultralytics']\n"
        "print([m for m in banned if m in sys.modules])"
    )
    out = subprocess.run(
        [sys.executable, "-c", code],
        capture_output=True,
        text=True,
        check=True,
        cwd=Path(isfr.__file__).parent.parent,
    )
    assert out.stdout.strip() == "[]"
