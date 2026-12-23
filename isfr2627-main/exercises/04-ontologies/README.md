# 04 — Model the apartment

You model the apartment the fetch robot works in. You extend the base ontology
with a drink taxonomy, room types, rooms, furniture, drinks and a household,
then answer six questions about it with SPARQL. A reasoner supplies facts you
never wrote, and the questions show which ones.

Nothing here needs Webots. Everything runs from the files in this directory.

## What you are given

The base ontology, `data/ontology/isfr-base.ttl`, is loaded with your file. It
declares:

- Space: `isfr:Room`, `isfr:Place`, and `isfr:inRoom`, which puts a place in a room.
- Objects: furniture and appliances, `isfr:objectAt` to put an object at a place, and
  `isfr:contains`, which a room has for every object at one of its places.
- Containers and drinks: `isfr:Bottle`, `isfr:Can`, `isfr:Carafe` and the glasses, and the
  class `isfr:Drink`.
- People: `isfr:Person`, with `isfr:prefers` and `isfr:avoids`. Their value is a drink class,
  as in `:ana isfr:prefers :Water`.
- One room type: a room that contains a `isfr:KitchenSink` is an `isfr:Kitchen`.

`floorplan.svg` is a plan of the apartment. `inventory.md` lists every object
with its class, its room and the furniture it stands on. Both were generated
from the Webots world.

`answer.py` loads the base and `apartment.ttl`, computes the OWL 2 RL closure
with `owlrl`, and runs every `queries/*.rq` twice. The first run sees only what
you wrote. The second sees what you wrote plus what the reasoner concluded. It
marks the rows reasoning added with `+`.

```
PYTHONPATH=. python3 exercises/04-ontologies/answer.py
```

`queries/` holds one stub per question. `apartment.ttl` holds the prefixes, one
worked room, and a TODO for each part of the model.

## The household

Five people live here or are visiting.

- Ana prefers water.
- Ben prefers beer.
- Chloé prefers non-alcoholic drinks and avoids fizzy ones.
- Eve prefers wine. The apartment holds wine glasses and no wine.
- Dev is a guest who has stated nothing.

The drinks are three bottles of beer and a can of cola on `table(5)` in
`living_room_1`, a bottle of water on the round table in the `kitchen`, and a
carafe of water and a carafe of orange juice on `table(1)` in `living_room_2`.
Rooms are named as `inventory.md` names them.

## Task

**Part 1. The model.** Write `apartment.ttl`.

- A taxonomy of drink contents under `isfr:Drink`. Beer and cola are both
  fizzy. Beer is alcoholic. Water, orange juice and cola are not.
- Room types for bathrooms and bedrooms, modelled on the base's kitchen axiom. A
  bathroom contains a toilet and a bedroom contains a bed.
- The nine rooms on the floor plan, a place in each room where something stands, and the
  fixtures the questions need.
- The seven drinks. Each is an individual with a container class, which a
  detector could ground, and a content class, which only you can supply.
- The five people with what they prefer and avoid.

Assert every room as an `isfr:Room` and nothing more. The reasoner has to
conclude what kind of room each one is.

**Part 2. The questions.** Write one query for each in `queries/`.

1. Which rooms are kitchens, bathrooms and bedrooms?
2. Where is each drink, by place and room?
3. Which alcoholic drinks are in the apartment?
4. What could the robot bring Chloé?
5. Who has no preferred drink anywhere in the apartment?
6. What could the robot bring Dev?

Question 6 has two readings. Ask it as the drinks Dev prefers, in `cq6.rq`, and
as the drinks Dev does not avoid, in `cq6b.rq`. Then write two sentences in
`notes.md`. They say which answer the robot should act on, and what each
reading assumes about a preference nobody recorded.

**Part 3. Optional.** Think of one question the household raises that the six
do not ask. Write it as a comment and a query in `queries/cq7.rq`.

## Expected outcome

`answer.py` reports no inconsistency and prints each question's rows, with `+`
on the rows reasoning added. The closure takes about 0.15 s on the
instructor's laptop (Apple M4 Max, Python 3.14, `rdflib` 7.6.0, `owlrl` 7.6.2).
Expect more on a slower machine.

## Self Check

- `answer.py` runs and reports no inconsistency.
- No room has an asserted type other than `isfr:Room`.
- CQ 1 returns the kitchen, the bathroom, the WC and both bedrooms, and returns
  nothing before reasoning.
- CQ 2 returns seven drinks, each with a place and a room.
- CQ 3 returns the three beers, and returns nothing before reasoning.
- CQ 4 returns the bottled water and both carafes, without the cola, and
  returns nothing before reasoning.
- CQ 5 returns Eve and Dev.
- CQ 6 returns nothing for the first reading and all seven drinks for the second.
- The two sentences in `notes.md` name the assumption each reading makes about
  what was not recorded.

These are targets. The exercise is not graded.

## Reference answer

The instructor's model is published in `data/reference/week-04/` after the
deadline.
