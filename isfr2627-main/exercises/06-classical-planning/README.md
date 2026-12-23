# 06 — Classical planning

## Uitgewerkte oplossing starten (Windows)

Vanuit `isfr2627-main` in PowerShell:

```powershell
$env:PYTHONPATH = (Get-Location).Path
.\.venv\Scripts\python exercises/06-classical-planning/check.py
```

Webots is niet nodig. De planner maakt een volgorde zoals: naar de fles rijden,
basis positioneren, arm uitstrekken, grijpen, naar de persoon rijden en afgeven.
De checker speelt deze acties symbolisch na; hij stuurt geen robot aan.

Lokaal gecontroleerd: a = 6 stappen, b = 5, c = geen plan, d = 12.
Alle plannen bereiken hun doel zonder geschonden skillvoorwaarden. Voor de
extra controles op aantallen, IRIs en oorspronkelijke persoonsnamen:

```powershell
.\.venv\Scripts\python exercises/06-classical-planning/verify.py
```

`planner.py` leest de zes plannable skills rechtstreeks uit de registry,
inclusief alle preconditions en toevoeg-/verwijder-effecten. Het probleem bevat
alle zeven gegronde containers, de personen en de bereikbare plaatsparen na
blokkades. Elke taak krijgt in `check.py` een verse kennisgraaf. Objectnamen
krijgen een typeprefix en worden terugvertaald naar hun oorspronkelijke IRI.
Een enginefout wordt gemeld als fout, niet als bewijs dat er geen plan bestaat.

De gemaakte PDDL-bestanden en verificatie-uitvoer staan in `out/`.
De zoekvergelijking staat in `ANSWERS.md`; opnieuw meten kan met:

```powershell
.\.venv\Scripts\python exercises/06-classical-planning/compare.py
```

Elke configuratie krijgt maximaal 120 seconden. De plannerpakketten zijn in
de lokale `.venv` geïnstalleerd: `unified-planning`, `up-pyperplan` en
`up-fast-downward`. Een nieuwe omgeving heeft die ook nodig.

This week the graph becomes a planning problem. You write the domain from the skill catalogue and the problem from the map and what the robot has seen. You solve a fetch, and you measure what a heuristic buys.

Nothing here needs Webots. Everything runs from the files in this directory and in `data/apartment/`.

## What you have

| File | What it holds |
|---|---|
| `data/apartment/map.ttl` | The map of the whole apartment, 22 places. |
| `data/apartment/beliefs.ttl` | The drinks and fixtures the robot grounded from each place. |
| `tasks/` | Four tasks as JSON, `a.json` to `d.json`. |
| `planner.py` | Four functions to write: `domain`, `problem`, `solve` and `steps`. |
| `check.py` | Calls your functions on each task, writes the PDDL files and replays each plan. |
| `compare.py` | Runs four search configurations on the files `check.py` wrote. |
| `ANSWERS.md` | Your table from part 3 and your three answers. |

Run it from the repository root, with your virtual environment active.

```
PYTHONPATH=. python3 exercises/06-classical-planning/check.py
```

`check.py` writes your domain and problems to `out/<task>/domain.pddl` and `problem.pddl`. Each task reports on its own, so an unfinished function does not hide the others.

## The tasks

| Task | What it asks | Robot starts at | Blocked |
|---|---|---|---|
| a | One bottle from the worktop place to a person at the sofa. | `sofa2_place` | Nothing. |
| b | Task a, with the robot already at the bottle's place. | `worktop_place` | Nothing. |
| c | Task a, with the kitchen shut off. | `sofa2_place` | Three edges, listed in `c.json`, that lead into the kitchen. |
| d | Two bottles to two people in different rooms. | `sofa2_place` | Nothing. |

## Part 1: the domain

Write `domain(registry)`. It returns PDDL text with one action for each plannable skill. The catalogue is `isfr/skills/catalogue.py`, and `SkillSpec.plannable` marks six skills.

- `navigate-to`
- `place-base-for`
- `reach-to`
- `grasp`
- `release`
- `hand-over`

Keep the catalogue's skill names, parameter names and predicate names, so that `check.py` can replay your plans. A skill with `plannable` false stays out.

Declare three types, `place`, `drink` and `person`. Give each parameter its type by name. The parameters `from`, `to` and `place` are places, `obj` is a drink and `person` is a person.

Each action takes its preconditions and effects from the skill. Write them as the skill declares them. An action that drops a precondition lets the planner build plans the robot cannot run.

## Part 2: the problem and the plan

Write `problem(kg, task, registry)`. It returns the PDDL problem for one task over your domain. The initial state holds these atoms.

- Where the robot is, from `task["start"]`.
- Which places are reachable from which. Block the task's `blocked` edges with `kg.block(URIRef(edge))`, `URIRef` from `rdflib`, then call `isfr.knowledge.topology.reachable(kg)`. It returns every ordered pair joined by a route of unblocked edges, including each place with itself.
- Where each drink is. A drink is any grounded container in `kg.belief`, and the position is its `isfr:objectAt`. Six bottles and one wine glass are grounded.
- Where each person waits, from the task's deliveries.
- That the gripper is empty.

The goal is one `has` atom for each delivery.

Every atom you leave out is false.

Then write `solve(domain, problem, planner)`. It returns the plan as pairs of an action name and its object names, in order, or `None` when no plan exists. Task c must give `None`.

Last, write `steps(plan, kg, task)`. It maps each plan step back to a skill name and its arguments as IRIs. A person has no IRI, so you keep the name the task gives.

`check.py` replays each plan against the catalogue's own preconditions and effects, starting from the initial state your problem file states. It reports the first step whose precondition fails and whether the goal holds at the end.

`check.py` solves with `fast-downward-opt`, A* with the LM-cut heuristic, which guarantees a shortest plan, so the lengths it reports are the shortest. If `up_fast_downward` does not install on your machine, run `check.py --planner pyperplan-opt`, which also guarantees a shortest plan, and leave the fast-downward rows of part 3's table empty.

## Part 3: search

Run `compare.py` after `check.py` has written the files for tasks a and d.

```
PYTHONPATH=. python3 exercises/06-classical-planning/compare.py
```

It runs four configurations on tasks a and d and prints the plan length, the number of nodes expanded and the seconds taken, grounding included. Each run stops after 120 s.

| Configuration | Search | Shortest plan guaranteed |
|---|---|---|
| blind | breadth-first | Yes, with unit costs. |
| admissible | A* with h_max | Yes. |
| greedy | greedy best-first with h_FF | No. |
| fast-downward | Fast Downward, `lama-first` | No. |

Fill the table in `ANSWERS.md`, then answer the three questions there.

1. Why does blind search's expansion count grow so much from task a to task d?
2. Which configurations guarantee the shortest plan, and did the others find it anyway?
3. Which closed-world fact made task c unsolvable, and what should a robot do when it discovers the blockage during a run instead of before it?

## Expected outcome

`check.py` finds plans of 6, 5 and 12 steps for tasks a, b and d under `fast-downward-opt`, and reports no plan for task c.

On tasks a and d, `compare.py` gave these plan lengths on the instructor's laptop.

| Configuration | Task a | Task d |
|---|---|---|
| blind | 6 | 12 |
| admissible | 6 | 12 |
| greedy | 6 | 13 |
| fast-downward | 7 | 16 |

Expansions differ by orders of magnitude. Blind search expands a few thousand nodes on task a and tens of thousands on task d. The other three configurations expand about ten nodes on task a. On task d the admissible search expands a few thousand and takes the longest of the four. The greedy and Fast Downward searches expand a few dozen. No configuration reached the 120 s limit.

Counts and times depend on your encoding and your machine. These came from one Apple M4 Max.

## Self Check

- The domain has exactly the six plannable skills.
- `check.py` parses every file you wrote.
- Tasks a, b and d give plans of 6, 5 and 12 steps, and each replays with no failed precondition.
- Task c reports no plan and does not raise an error.
- Every step names a registered skill with its number of arguments.
- Your table is filled, and no configuration's plan is shorter than the admissible one's.
- Your answers to the three questions are in `ANSWERS.md`.

These are targets. The exercise is not graded.

After the deadline, `data/reference/week-06/` holds the instructor's version.
