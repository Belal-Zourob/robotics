# 04 — Reasoning over an ontology, end to end

Queries a small graph before and after OWL 2 RL reasoning. A studio flat with
a fruit taxonomy shows how `owlrl` infers new knowledge. The example runs three
queries. The first asks which rooms are kitchens, and the reasoner infers one
from the kitchen sink it contains. The second asks which things are fruit, and
the reasoner infers the apple and the orange from subclass chains. The third
asks which fruit is in a kitchen, and its answer needs both inferences.

The example shows how the parts of `isfr.knowledge` fit together: loading an
ontology and asserting facts, running the reasoner, and querying the closure
(asserted facts plus inferred facts). It does not show good practices for
ontology design. That is your task in the micro-project, and this example is
what to build from.

## Run it

```
PYTHONPATH=. python3 examples/04-ontologies/main.py
```

`PYTHONPATH=.` from the repository root is required, as in week 2.

## Expected outcome

The reasoner infers the kitchen from the sink it contains, the concrete fruit
instances from the fruit taxonomy, and the fruit in the kitchen from the
containment chain. Inferred rows are marked `+`.

```
asserted: 131 triples
closure: 423 triples inferred in 0.087 s

Which rooms are kitchens?
  before reasoning: 0 rows; after: 1 rows
  + studio kitchen

Which things are fruit?
  before reasoning: 0 rows; after: 2 rows
  + an apple
  + an orange

Which fruit is in a kitchen?
  before reasoning: 0 rows; after: 1 rows
  + an orange
```

Reasoning time is about 90 ms on the instructor's laptop and varies by machine.

## What you should see

Before reasoning, all three queries return nothing. The kitchen is never
asserted as a fact, and neither is any `isfr:contains` triple. Orange and Apple
are never asserted as instances of Fruit. Only the subclass relationships are
asserted.

After the reasoner runs, the base ontology's property chain gives
`isfr:contains`. A place's room and an object's place give the room that
contains the object. The counter is in the kitchen corner, and the sink and the
orange are at the counter, so the kitchen corner contains both. The base
ontology also says that any room containing a KitchenSink is a Kitchen, so the
studio kitchen is inferred a Kitchen. That axiom is an inclusion and never an
equivalence, so a Kitchen need not contain a KitchenSink. The apple and the
orange are inferred as Fruit through the `rdfs:subClassOf` chains from Orange to
Citrus to Fruit and from Apple to Fruit. The orange is the fruit in a kitchen,
because the kitchen corner contains it.

## What to take into the micro-project

- `load(*paths)` returns a graph loaded from files. Relative paths are
  relative to the working directory.
- `reason(graph)` returns a `Closure` with `graph` (asserted plus inferred
  facts), `inferred` (just the new facts), and `seconds` (reasoning time).
- `select(graph, sparql)` returns query rows in a canonical order: sorted and
  de-duplicated. Row elements are rendered as `rdfs:label` if present, otherwise
  as the IRI's local name (the part after the last `#` or `/`). PREFIX lines
  are optional, since `select` uses the graph's bound prefixes, but writing them
  makes a query self-contained and is good practice.
- The base ontology declares common types (`Room`, `KitchenSink`, `Bed`,
  `PhysicalObject`, `Person`) and relations (`inRoom`, `objectAt`, `contains`,
  `prefers`). `contains` is derived from `inRoom` and `objectAt` by a property
  chain.
  Its namespace is `https://isfr.tsiogkas.me/ontology/isfr#`, prefix `isfr:`.
