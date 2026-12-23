# 05 — A map, a route and a grounded kitchen

A small flat as a topological map. The example finds a route between two places, blocks an edge and finds the route again. It then stands a stub detector at two places, grounds what the detector sees, and asks the reasoner which rooms have a type.

The flat has a hall and two corners, four places and four edges. `flat.ttl` holds the map. `flat_world.json` holds the objects and walls that the stub detector sees. The coordinates in the world file and in `POSES` never enter a graph.

The example shows how `isfr.knowledge` and `isfr.perception` fit together. It has no meta-action and no derivation, and it does not use the apartment. Those are your task in the micro-project.

## Run it

```
PYTHONPATH=. python3 examples/05-topological-map/main.py
```

`PYTHONPATH=.` from the repository root is required, as in week 2.

## Expected outcome

```
edges:
  arch -> bed place: x 1.38 m, y 0.60 m, yaw -1.57 rad
  bed place -> arch: x 0.60 m, y -1.38 m, yaw 1.57 rad (derived)
  hall door -> arch: x 0.00 m, y -2.50 m, yaw 0.00 rad
  arch -> hall door: x 0.00 m, y 2.50 m, yaw 0.00 rad (derived)
  hall door -> counter place: x 2.00 m, y 0.00 m, yaw 0.00 rad
  counter place -> hall door: x -2.00 m, y 0.00 m, yaw 0.00 rad (derived)
  bed place -> counter place: x -1.90 m, y 0.62 m, yaw 1.57 rad
  counter place -> bed place: x -0.62 m, y -1.90 m, yaw -1.57 rad (derived)
route: bed place -> counter place
after blocking the hatch: bed place -> arch -> hall door -> counter place

at the counter place the stub sees:
  bottle: 0.80 m ahead, 0.30 m left
  sink: 1.00 m ahead, -0.30 m left
grounded as:
  counter_place-bottle-1: Bottle
  counter_place-sink-1: KitchenSink

at the bed place the stub sees:
  bed: 1.10 m ahead, 0.00 m left
grounded as:
  bed_place-bed-1: Bed

Which rooms have a type beyond Room?
  before reasoning: 0 rows; after: 1 rows
  + kitchen corner | Kitchen
closure took 0.134 s
```

The closure takes about 0.1 s on the instructor's laptop and varies by machine.

## What you should see

The map lists four edges and each is authored in one direction. The file never writes the other four. `edges` derives each reverse by inverting the hint, so the two directions cannot disagree. Compare `bed place -> arch` with `arch -> bed place`.

The route from the bed place to the counter place crosses the serving hatch, a single edge of 2.0 m. The way round, through the arch and the hall door, is 6.0 m. After `kg.block` closes the hatch, the same call to `route` returns the way round. Blocking an edge writes one triple to the belief graph. The map graph does not change. The reverse edge shares the hatch's IRI, so it closes in both directions.

The stub sees the sink and the bottle from the counter place and the bed from the bed place. It does not see the sink from the bed place, because the sink lies behind the robot there. `ground` types each detection. The counter place is anchored by a kitchen sink, so the sink the detector sees takes that class. The bottle takes the most general class that carries its COCO name.

Before reasoning, no room has a type beyond `isfr:Room`. The map asserts both corners as rooms and nothing more. Grounding puts a `isfr:KitchenSink` at the counter place, and the counter place is in the kitchen corner. After `kg.close()`, the base ontology's chain makes the kitchen corner contain the sink, and its axiom makes a room that contains a kitchen sink a kitchen. The sleeping corner stays a room, since the base ontology has no axiom for a bed.

## What to take into the micro-project

- `KnowledgeGraph.load(*paths)` loads the base ontology and your files into the map graph. The belief graph holds grounded individuals and blocked edges. `close()` computes the closure into the inferred graph, and `union()` returns all three together.
- `edges(kg)` returns every edge in both directions. `route(kg, start, goal)` returns the cheapest unblocked list of edges, or `None`.
- `StubDetector(world).detect(x, y, yaw)` returns what the camera sees from a world pose. It sees a bottle only from within 1.0 m.
- `ground(kg, place, detections)` returns the individuals it created or matched, and the detections no class explains.
- `select(graph, sparql)` returns rows with labels, as in week 4.
