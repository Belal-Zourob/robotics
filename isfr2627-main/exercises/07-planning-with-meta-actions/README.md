# 07 — Planning with meta-actions

## Uitgewerkte oplossing starten (Windows)

Vanuit `isfr2627-main` in PowerShell, zonder Webots:

```powershell
$env:PYTHONPATH = (Get-Location).Path
.\.venv\Scripts\python exercises/07-planning-with-meta-actions/check.py
.\.venv\Scripts\python exercises/07-planning-with-meta-actions/compare.py
```

`fetch` bundelt rijden, basis positioneren, reiken, grijpen, terugrijden en
afgeven. De voorwaarden en effecten worden automatisch uit de skillcontracten
afgeleid. `grasp-twice` wordt bewust afgekeurd; die foutmelding is verwacht.

Lokaal gecontroleerd op 30 november 2026: zes voorwaarden en elf effecten
voor fetch; alle acht plannen uit de vergelijking slagen bij het uitklappen
en naspelen. Eén fetch wordt zes stappen; twee fetches worden twaalf stappen.
Metingen en uitleg staan in `ANSWERS.md` en `out/comparison.json`.

Gerichte tests voor verkeerde variabelen, onbekende calls, argumentaantallen,
cycli, geneste calls, aliassen en negatieve voorwaarden:

```powershell
.\.venv\Scripts\python -m pytest exercises/07-planning-with-meta-actions/test_derive.py -q
```

Dit test symbolische plannen. Het start geen fysieke armbeweging of aflevering
in Webots; die koppeling hoort bij het geïntegreerde project.

This week a meta-action becomes an action the planner can choose. You write the derivation that gives a meta-action its preconditions and effects, and you author `fetch`. Then you measure what the planner gains from it.

Nothing here needs Webots. Everything runs from the files in this directory and in `data/apartment/`.

## What you have

| File | What it holds |
|---|---|
| `derive.py` | `validate` and `derive` to write. The types and `parse_call` are given. |
| `meta_actions.ttl` | `grasp-twice`, which you leave as it is, and a gap where `fetch` goes. |
| `tasks/` | Tasks a and d as JSON, the same two as week 6. |
| `check.py` | Part 1. Calls your functions on each meta-action and reports. |
| `compare.py` | Part 2. Plans each task with and without your `fetch` and prints a table. |
| `ANSWERS.md` | Your table from part 2 and your three answers. |

Run both scripts from the repository root, with your virtual environment active.

## Part 1: the derivation

Write `validate` and `derive` in `derive.py`.

`validate` raises `MetaActionError` when a meta-action breaks one of three rules.

- Every variable a step uses is one of the meta-action's parameters.
- Every step calls a registered skill or another meta-action, with as many arguments as it takes.
- Calls between meta-actions form no cycle.

`derive` returns the preconditions and effects of a meta-action from its steps, in order. A precondition of a step that an earlier step has not already made true becomes a precondition of the whole. An effect of a step replaces any earlier effect on the same atom. Within one step, the deletes apply before the adds. `derive` raises `Inconsistent` when a step needs an atom that an earlier step made false. Its message names the step and the atom.

Then author `fetch` in `meta_actions.ttl`, in the shape of `grasp-twice`. It has five parameters and six steps.

| Parameter | Class |
|---|---|
| `?from` | `isfr:Place` |
| `?src` | `isfr:Place` |
| `?drink` | `isfr:Drink` |
| `?dst` | `isfr:Place` |
| `?person` | `isfr:Person` |

```
(navigate-to ?from ?src)    (place-base-for ?drink ?src)    (reach-to ?drink)
(grasp ?drink ?src)         (navigate-to ?src ?dst)         (hand-over ?drink ?person ?dst)
```

Every meta-action parameter carries an `isfr:parameterClass`, as the two parameters of `grasp-twice` do. Part 2 reads the classes to type the planner's action, and a parameter without one is reported.

A meta-action declares no preconditions or effects of its own. The loader in `check.py` rejects one that does.

```
PYTHONPATH=. python3 exercises/07-planning-with-meta-actions/check.py
```

It prints one line for each meta-action. A rejected meta-action prints its reason. A derived one prints its preconditions and effects. A failure in one meta-action does not hide the others.

## Part 2: the comparison

Run `compare.py` once `fetch` derives.

```
PYTHONPATH=. python3 exercises/07-planning-with-meta-actions/compare.py
```

It plans tasks a and d twice. The flat domain holds the skills alone. The macro domain adds your `fetch`, with the preconditions and effects your `derive` returned, at a cost equal to its number of steps. The macro problems minimise total cost. The flat problems need no metric, since every action in them costs 1.

Each task runs under two engines, and both are Fast Downward configurations.

| Engine | Search | Shortest plan guaranteed |
|---|---|---|
| `fast-downward-opt` | A* with LM-cut | Yes. |
| `fast-downward` | `lama-first` | No. |

The two engines treat the metric differently. `fast-downward-opt` minimises the total cost, so for it the macro can change only the effort of finding a plan. `fast-downward` reads the metric and then searches as if every action cost 1, so to it `fetch` is one cheap step whatever its price. Its gain from the macro is a real measurement, made under a different objective, so it is not the same fair comparison.

`pyperplan` is absent. Its PDDL parser rejects the `(:functions (total-cost))` declaration that the metric needs.

Every plan is replayed in its expanded form, with each meta-action replaced by its steps, against the skills' own preconditions and effects, and the final state is checked against the goal. Each row gives the plan length as returned, the length once expanded, the number of search nodes expanded (`expansions`) and the seconds the whole planner call took, translation included. The `expanded` column counts plan steps after meta-actions are replaced by their steps, and the `expansions` column counts search nodes. They measure different things. Each run stops after 120 s.

A wrong derivation shows up in one of three ways. The plan fails the replay, the plan is longer than it should be, or there is no plan. Which of the three you see depends on your derivation and on the engine. Do not expect every configuration to catch a mistake. A row with no plan prints the status the planner returned. `UNSUPPORTED_PROBLEM` means the engine refused the problem.

Fill the table in `ANSWERS.md`, then answer the three questions there.

1. What changes when `?from` and `?src` are bound to one place?
2. When would adding a meta-action make the search slower rather than faster?
3. `fetch` deletes `(object-at ?drink ?src)`. Why does that matter to a task with two deliveries?

## Expected outcome

`check.py` rejects `grasp-twice` and derives `fetch` with six preconditions and eleven effects.

On task a the macro plan is one step that expands to six. On task d it is two steps that expand to twelve. Under `fast-downward-opt` the flat plans have the same expanded lengths, 6 and 12. Under `fast-downward` the flat plans are longer, 7 on task a and 13 on task d, since that engine does not guarantee a shortest plan.

The macro domain expands far fewer nodes than the flat one on both tasks. It takes about as long as the flat one or longer, probably because `fetch` enlarges the grounding. Counts and times depend on your encoding and your machine.

## Self Check

- `check.py` reports `grasp-twice` as rejected, naming the step and an atom that an earlier step made false.
- `fetch` derives six preconditions and eleven effects.
- Every plan of part 2 passes the replay in expanded form.
- Under `fast-downward-opt`, the flat and macro configurations return plans of equal expanded length: 6 and 6 on task a, 12 and 12 on task d. Under `fast-downward` the flat plan is longer, 7 against 6 on task a and 13 against 12 on task d.
- Part 2's table is filled, with expansions and seconds for both configurations on both tasks.

These are targets. The exercise is not graded.

After the deadline, `data/reference/week-07/` holds a reference version.
