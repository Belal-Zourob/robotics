"""Week 4 example: one small graph, queried before and after reasoning.

    PYTHONPATH=. python3 examples/04-ontologies/main.py

A studio flat, a fruit taxonomy, and one person who prefers citrus. Three
questions are asked of what was written, then of what owlrl concluded.
Rows the reasoner added are marked +.
"""

from __future__ import annotations

from pathlib import Path

from isfr.knowledge.ontology import load, reason
from isfr.knowledge.queries import select

HERE = Path(__file__).resolve().parent
PREFIXES = """
PREFIX isfr: <https://isfr.tsiogkas.me/ontology/isfr#>
PREFIX :     <https://isfr.tsiogkas.me/ontology/studio#>
"""

QUERIES = {
    "Which rooms are kitchens?": "SELECT ?room WHERE { ?room a isfr:Kitchen }",
    "Which things are fruit?": "SELECT ?thing WHERE { ?thing a :Fruit }",
    "Which fruit is in a kitchen?": """
        SELECT ?thing WHERE { ?room a isfr:Kitchen ; isfr:contains ?thing . ?thing a :Fruit . }
    """,
}


def main() -> None:
    asserted = load(HERE / "studio.ttl")
    closure = reason(asserted)
    print(f"asserted: {len(asserted)} triples")
    print(
        f"closure: {len(closure.inferred)} triples inferred in {closure.seconds:.3f} s\n"
    )
    for question, body in QUERIES.items():
        before = set(select(asserted, PREFIXES + body))
        after = select(closure.graph, PREFIXES + body)
        print(question)
        print(f"  before reasoning: {len(before)} rows; after: {len(after)} rows")
        for row in after:
            print(f"  {' ' if row in before else '+'} " + " | ".join(row))
        print()


if __name__ == "__main__":
    main()
