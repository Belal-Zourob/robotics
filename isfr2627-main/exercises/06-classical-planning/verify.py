"""Assert the exercise targets, including replay and IRI conversion."""

import json

from check import EXPECTED, HERE, PLANNABLE, load_graph, main, show
from rdflib import URIRef
from unified_planning.io import PDDLReader

from isfr.skills.catalogue import default_registry


def verify():
    report = main()
    show(report)
    registry = default_registry()
    assert set(report.actions) == set(PLANNABLE)
    for name, outcome in report.tasks.items():
        assert not outcome.error, outcome.error
        assert outcome.length == EXPECTED[name], (name, outcome.length)
        assert not outcome.replay, outcome.replay
        assert len(outcome.steps) == (outcome.length or 0)
        task = json.loads((HERE / "tasks" / f"{name}.json").read_text())
        people = {d["person"] for d in task["deliveries"]}
        kg = load_graph()
        for skill, arguments in outcome.steps:
            spec = registry.spec(skill)
            assert len(arguments) == len(spec.parameters)
            for parameter, arg in zip(spec.parameters, arguments):
                if parameter == "person":
                    assert type(arg) is str and arg in people
                else:
                    assert isinstance(arg, URIRef)
                    assert any(kg.asserted().triples((arg, None, None)))
        directory = HERE / "out" / name
        parsed = PDDLReader().parse_problem(
            str(directory / "domain.pddl"), str(directory / "problem.pddl")
        )
        drinks = [o for o in parsed.all_objects if o.type.name == "drink"]
        assert len(drinks) == 7
    print(
        "\nPASS: six skills, seven containers, lengths 6/5/None/12, valid replays and IRIs."
    )


if __name__ == "__main__":
    verify()
