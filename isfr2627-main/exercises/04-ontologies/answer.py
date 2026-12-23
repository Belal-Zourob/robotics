"""Run your competency questions before and after reasoning.

    PYTHONPATH=. python3 exercises/04-ontologies/answer.py

Loads the base ontology and apartment.ttl, computes the OWL 2 RL closure with
owlrl, and runs every queries/*.rq twice: on what you wrote, and on what you
wrote plus what the reasoner concluded. Rows the reasoner added are marked +.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

from isfr.knowledge.ontology import Closure, load, reason
from isfr.knowledge.queries import select

HERE = Path(__file__).resolve().parent


@dataclass
class Answer:
    name: str
    question: str
    before: list[tuple]
    after: list[tuple]
    error: str | None = None


def _question(text: str) -> str:
    lines = [ln.lstrip("# ").strip() for ln in text.splitlines() if ln.startswith("#")]
    return " ".join(ln for ln in lines if ln)


def inconsistent(closure: Closure) -> list[str]:
    """Members of owl:Nothing, and the messages owlrl records for clashes."""
    nothing = select(
        closure.graph,
        "SELECT ?x WHERE { ?x a <http://www.w3.org/2002/07/owl#Nothing> }",
    )
    messages = select(
        closure.graph,
        "SELECT ?text WHERE {"
        " ?m a <http://www.daml.org/2002/03/agents/agent-ont#ErrorMessage> ;"
        " <http://www.daml.org/2002/03/agents/agent-ont#error> ?text }",
    )
    return sorted({r[0] for r in nothing + messages})


def run(ttl: Path, queries: Path) -> list[Answer]:
    asserted = load(ttl)
    closure = reason(asserted)
    answers = []
    for path in sorted(queries.glob("*.rq")):
        text = path.read_text()
        try:
            before = select(asserted, text)
            after = select(closure.graph, text)
        except Exception as exc:  # noqa: BLE001 - rdflib raises bare Exception for an unknown prefix
            error = " ".join(str(exc).split()) or type(exc).__name__
            answers.append(Answer(path.stem, _question(text), [], [], error))
            continue
        answers.append(Answer(path.stem, _question(text), before, after))
    return answers


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ttl", type=Path, default=HERE / "apartment.ttl")
    parser.add_argument("--queries", type=Path, default=HERE / "queries")
    args = parser.parse_args()
    closure = reason(load(args.ttl))
    print(
        f"closure: {len(closure.inferred)} triples inferred in {closure.seconds:.2f} s"
    )
    bad = inconsistent(closure)
    print("inconsistent: " + ("\n  ".join(["", *bad]) if bad else "nothing"))
    print("Rows are shown once each, as if every query said SELECT DISTINCT.\n")
    for answer in run(args.ttl, args.queries):
        if answer.error:
            print(f"{answer.name}.rq: {answer.error}\n")
            continue
        print(f"{answer.name}: {answer.question}")
        print(
            f"  before reasoning: {len(answer.before)} rows; after: {len(answer.after)} rows"
        )
        before = set(answer.before)
        for row in answer.after:
            mark = " " if row in before else "+"
            print(f"  {mark} " + " | ".join(row))
        print()


if __name__ == "__main__":
    main()
