# 05 — The topological map and grounding detections

## Uitgewerkte oplossing starten (Windows)

Vanuit `isfr2627-main` in PowerShell:

```powershell
$env:PYTHONPATH = (Get-Location).Path
.\.venv\Scripts\python exercises/05-topological-map/check.py
```

Webots hoeft niet open. Voor de aanvullende automatische controles:

```powershell
.\.venv\Scripts\python exercises/05-topological-map/verify.py
```

Gecontroleerd op 29 november 2026: alle vier routes bestaan, geen vreemde
kaartpredicaten, alleen `kitchen | Kitchen` als gespecialiseerd kamertype en
alle zes flessen gezien in hun juiste kamer. De verificatie controleert ook
dat elke plaats precies een anker heeft en dat heen- en terughints overeenkomen
met `approach.csv`.

De oplossing bevat tien plaatsen en negen verbindingen. De salontafel heeft
meerdere kijkplaatsen omdat de camera maar 1 rad breed kijkt en flessen alleen
binnen 1 m ziet. Een extra plaats aan de oostkant verbindt de kijkplaatsen rond
de tafel. De opening tussen de woonkamers gebruikt het onderste vrije deel:
ongeveer y = -3,33 tot -2,50, rekening houdend met tafel en stoelen; het
middelpunt is y = -2,915 en de geschatte breedte 0,83 m.

Wereldposes staan uitsluitend in `approach.csv`. Voor elke verbinding is
`dx = doel.x - bron.x`, `dy = doel.y - bron.y` en vervolgens:

```text
hint.x   =  cos(bron.yaw) * dx + sin(bron.yaw) * dy
hint.y   = -sin(bron.yaw) * dx + cos(bron.yaw) * dy
hint.yaw = wrap(doel.yaw - bron.yaw)
```

De omgekeerde verbinding wordt automatisch afgeleid. Dit is een topologische
route met benaderende hints, geen getest botsingsvrij rijtraject in Webots.
De stubdetector gebruikt bekende objectposities en muurzichtbaarheid; echte
cameradetectie en fysieke navigatie volgen bij de integratie.

De query toont `Bottle`: de camera herkent de verpakking, niet of er bier of
water in zit. De namen onderaan de uitvoer komen uit de inventaris waarmee de
stub gecontroleerd wordt. De inhoud wordt niet automatisch aan de kennisgraaf
toegevoegd. Deze inventaris bevat vijf bierflessen en verschilt dus van oefening 04.

This week the knowledge graph gains the map the robot navigates. You write the map of the kitchen and the two living rooms. The room types of the apartment then come out of what the robot sees from the places you chose.

Nothing here needs Webots. Everything runs from the files in this directory.

## What you have

| File | What it holds |
|---|---|
| `floorplan.svg`, `inventory.md` | The apartment. The plan shows ten doorways in red, and `inventory.md` has a doorway table beside the objects. |
| `map.ttl` | One gap place, one object place and one edge with a zero hint. |
| `approach.csv` | Where the robot stands at each place, in world coordinates. Only the stub detector reads it. |
| `queries/` | Two stubs, `rooms.rq` and `drinks.rq`. |
| `check.py` | Runs everything. |

Run it from the repository root, with your virtual environment active.

```
PYTHONPATH=. python3 exercises/05-topological-map/check.py
```

Each part reports on its own, so an unfinished part does not hide the others.

## Rules of the map

- A place has one anchor, either a gap or an object class.
- A gap place sits at the midpoint of the opening, with its x axis along the doorway's yaw. It belongs to the first region its gap joins. Where furniture blocks part of an opening, the gap is the free part, and its place sits at the midpoint of that part.
- An object place names the class of its anchoring object with `isfr:anchorClass`. It belongs to that object's room, and its frame looks at the object.
- A hint is the target's frame in the source's frame. You author each edge in one direction only. The reverse is derived.
- No world coordinate goes into `map.ttl`.

## Part 1: the map

Map the kitchen and both living rooms. Four places are required, with these names.

- `round_table_place`
- `coffee_table_place`
- `dining_table_place`
- `sofa_place`

Add the places you need between them, such as the kitchen sink and the opening between the living rooms. Expect 8 to 12 places in all.

Put each place's approach pose in `approach.csv`. Read the poses from `inventory.md` and the floor plan. A table may need more than one place, since the detector sees a bottle only from within 1.0 m. Its field of view is 1.0 rad wide, so the drinks must also lie ahead of the robot. An object place's frame looks roughly at its object. A few tenths of a radian off is acceptable when that is what lets the camera see the drinks.

Compute each hint from the two poses. Rotate the world-frame difference by minus the source's yaw, and subtract the source's yaw from the target's.

## Part 2: what the robot sees

`check.py` stands the robot at each row of `approach.csv`, runs the stub detector and grounds each detection at that place. A detection the place's anchor explains takes the anchor's class. Any other detection takes the most general class that carries its COCO name. Then the graph is closed.

Write `queries/rooms.rq` and `queries/drinks.rq`. The first returns each room with its type. The second returns each container the robot has seen with its class, the place it was seen from and that place's room.

## Expected outcome

`check.py` prints a route for each of the four required pairs. It reports no predicate outside the map vocabulary.

The kitchen is inferred a kitchen from the sink seen at its place. The water bottle and the five beer bottles are grounded in their rooms.

The closure takes about 0.3 s on the instructor's laptop (Apple M4 Max). Expect more on a slower machine.

## Self Check

- Every required pair has a route.
- `check.py` reports no predicate outside the map vocabulary.
- The kitchen is inferred a kitchen, and no other room is.
- The water bottle and the five beer bottles are each grounded at least once, at a place in their inventory room.

These are targets. The exercise is not graded.
