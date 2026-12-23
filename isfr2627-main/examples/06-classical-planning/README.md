# 06 — Gripper, blind against heuristic search, and a robot that is nowhere

A classic planning domain, Gripper, solved three ways. A robot with two grippers carries balls from one room to another. The example prints a plan for two balls, then compares blind search with two heuristic searches as the number of balls grows. Last, it removes the one fact that places the robot in a room and asks for a plan again.

`gripper.pddl` holds the domain, after the 1998 planning competition. `main.py` builds the problems and runs the searches. The example does not use the fetch domain. Building that domain from skills is your task in the micro-project.

## Run it

```
PYTHONPATH=. python3 examples/06-classical-planning/main.py
```

`PYTHONPATH=.` from the repository root is required, as in week 2. The run takes about 22 s. Pass `--limit SECONDS` to stop the table earlier or later. The table ends after the first row in which any search takes longer than the limit, which is 10 s by default.

## Expected outcome

```
plan for 2 balls, 5 steps:
  pick ball1 rooma left
  pick ball2 rooma right
  move rooma roomb
  drop ball1 roomb left
  drop ball2 roomb right

balls  search    length  expanded  seconds
    2  blind          5        25     0.00
    2  admissible     5        12     0.00
    2  greedy         5         6     0.00
    4  blind         11       253     0.00
    4  admissible    11       208     0.02
    4  greedy        13        26     0.00
    6  blind         17      1853     0.01
    6  admissible    17      1760     0.24
    6  greedy        21        54     0.01
    8  blind         23     11773     0.08
    8  admissible    23     11616     2.34
    8  greedy        29        90     0.03
   10  blind         29     68605     0.59
   10  admissible    29     68368    17.73
   10  greedy        37       134     0.07

without (at-robby rooma): no plan
```

The node counts are the same on every machine. Seconds vary by machine.

## What you should see

The plan has five steps. The robot picks up two balls, one in each gripper, moves to the other room and drops them. A plan for more balls repeats this trip, so the plan grows by six steps for every two balls.

Blind search expands every state it reaches in order of depth. From 4 balls on, the nodes it expands grow by a factor of 5.8 to 7.3 each time two balls are added. It spends the least time per node, since it computes no heuristic.

The admissible search uses h_max. It expands almost as many nodes as blind search. Bonet and Geffner report that the HSP planners with h_max in place of h_add show the same exponential growth on Gripper as Graphplan-based planners, since h_max is almost useless where the subgoals are mostly independent. Each of its nodes costs more than a blind node, so it takes the most time. It is the reason the table stops where it does. It still returns the shortest plan.

The greedy search uses the FF heuristic. It expands at most 134 nodes, and its count grows slowly with the number of balls. It pays for that in plan length. For 10 balls it returns 37 steps where the shortest plan has 29.

The last line removes `(at-robby rooma)` from the problem. Fast Downward reports no plan. No action can make the robot appear in a room, so the planner never moves, picks or drops anything. A planner treats what the problem does not state as false. If the robot's place is missing from what it knows, no plan exists, however easy the task looks.

## What to take into the micro-project

- A PDDL domain and problem are plain text. Parse them with `PDDLReader().parse_problem_string(domain, problem)` and solve them with `OneshotPlanner(name="fast-downward")`.
- The plan is `result.plan.actions`. Each step has an `action` and `actual_parameters`.
- `pyperplan.planner.search_plan` takes a search and an optional heuristic and logs the nodes it expanded.
- Compare configurations by nodes expanded and plan length, as well as by seconds.
