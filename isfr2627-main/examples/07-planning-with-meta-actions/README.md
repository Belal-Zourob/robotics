# 07 — Gripper with a macro, under two engines

The Gripper domain of week 6, planned flat and with a macro. The flat domain has the three actions `move`, `pick` and `drop`. The second domain adds `carry-two`, a macro that picks two balls, moves, and drops them. Both engines of Fast Downward plan every problem, and the table gives four numbers for each run.

`gripper.pddl` and `gripper-macro.pddl` hold the domains. `main.py` builds the problems and runs the engines. The example does not use the fetch domain. Building that domain from skills is your task in the micro-project.

This `gripper.pddl` differs from week 6's in two respects. It declares the grippers `left` and `right` as constants, so that the macro can name them and keep four parameters. It also declares `:action-costs` and the `total-cost` function, and every action increases the total cost by 1.

## Run it

```
PYTHONPATH=. python3 examples/07-planning-with-meta-actions/main.py
```

`PYTHONPATH=.` from the repository root is required, as in week 2. The run takes about 28 s. Pass `--limit SECONDS` to stop the table earlier or later. The table ends after the first number of balls in which any run takes longer than the limit, which is 10 s by default.

## Expected outcome

Measured on 2026-11-05 on an Apple M4 Max with 16 cores, one Fast Downward run at a time.

```
balls  domain     engine             length expanded   states  seconds
    2  flat       fast-downward-opt       5        5        9     0.09
    2  flat       fast-downward           5        5        7     0.08
    2  macro      fast-downward-opt       1        5        5     0.09
    2  macro      fast-downward           1        5        2     0.09
    3  flat       fast-downward-opt       9        9       55     0.09
    3  flat       fast-downward           9        9       13     0.09
    3  macro      fast-downward-opt       5        9       55     0.09
    3  macro      fast-downward           5        9        7     0.09
    4  flat       fast-downward-opt      11       11      108     0.09
    4  flat       fast-downward          11       11       16     0.09
    4  macro      fast-downward-opt       3       11       97     0.09
    4  macro      fast-downward           3       11        3     0.09
    5  flat       fast-downward-opt      15       15      612     0.09
    5  flat       fast-downward          15       15       22     0.09
    5  macro      fast-downward-opt       7       15      612     0.10
    5  macro      fast-downward           7       15       13     0.09
    6  flat       fast-downward-opt      17       17     1339     0.09
    6  flat       fast-downward          17       17       25     0.09
    6  macro      fast-downward-opt       5       17     1328     0.11
    6  macro      fast-downward           5       17        5     0.10
    7  flat       fast-downward-opt      21       21     4557     0.11
    7  flat       fast-downward          21       21       31     0.09
    7  macro      fast-downward-opt       9       21     4557     0.15
    7  macro      fast-downward           9       21       15     0.10
    8  flat       fast-downward-opt      23       23    10538     0.15
    8  flat       fast-downward          23       23       34     0.09
    8  macro      fast-downward-opt       7       23    10527     0.25
    8  macro      fast-downward           7       23        7     0.10
    9  flat       fast-downward-opt      27       27    28378     0.28
    9  flat       fast-downward          27       27       40     0.09
    9  macro      fast-downward-opt      11       27    28378     0.56
    9  macro      fast-downward          11       27       17     0.11
   10  flat       fast-downward-opt      29       29    66177     0.55
   10  flat       fast-downward          29       29       43     0.09
   10  macro      fast-downward-opt       9       29    66166     1.45
   10  macro      fast-downward           9       29        9     0.11
   11  flat       fast-downward-opt      33       33   161355     1.32
   11  flat       fast-downward          33       33       49     0.09
   11  macro      fast-downward-opt      13       33   161355     3.97
   11  macro      fast-downward          13       33       19     0.12
   12  flat       fast-downward-opt      35       35   372616     3.20
   12  flat       fast-downward          35       35       52     0.09
   12  macro      fast-downward-opt      11       35   372605    11.32
   12  macro      fast-downward          11       35       11     0.12
```

The `length` column is the plan as returned. The `expanded` column is the same plan with every `carry-two` replaced by its five steps. The `states` column is the number of states the search expanded. The state counts are the same on every machine. Seconds vary by machine.

Both domains solve the same problems under the same metric, `(:metric minimize (total-cost))`. Every primitive action costs 1 and `carry-two` costs 5, the cost of its steps. A macro priced below its steps would win on plan cost because of how it is priced, and the table would measure the price. `fast-downward-opt` minimises that cost. `fast-downward` reads the metric and then searches as if every action cost 1, so to it `carry-two` is one cheap step whatever its price. That is a likely reason for its gain below.

## What you should see

The two engines disagree about the macro.

The satisficing engine gains from `carry-two` at every number of balls. For 12 balls it expands 11 states against 52 flat, and its plan has 11 steps against 35. The expanded plan is the same 35 primitive steps, so it gains the shorter search and the shorter plan to read, and loses nothing in cost.

From three balls up the optimal engine gains almost nothing. It expands the same number of states at every odd number of balls and 11 fewer at every even number from four. For 12 balls it expands 372605 states with the macro against 372616 flat. Only at two balls does it gain visibly, 5 states against 9. The likely reason is that it must still prove that no cheaper plan exists, over a state space the macro does not shrink. The macro adds edges to that space and no shortcuts through it, since going the long way costs what the macro costs.

The seconds show that cost. At 11 balls the optimal engine takes 4.0 s with the macro against 1.3 s flat, three times as long, for the same 161355 expansions. The extra ground actions likely cost translation time and search time, and at that size they buy no reduction. The satisficing engine stays near 0.1 s in every row, which is the time Fast Downward spends translating the problem before it searches.

Read the `states` and `length` columns for the argument. The seconds are reported and explained above, and they are too small for the satisficing engine to serve as a verdict.

Pricing sets the optimal engine's result. Give `carry-two` a cost of 4 and the optimal engine expands 31716 states against 66177 flat for 10 balls. The plan it returns then costs 1 less per pair of balls than any flat plan, so you have changed the problem and not only the search.

## What to take into the micro-project

- Compare a plan by its length as returned and by its length with every meta-action replaced by its steps.
- A macro does not pay for every engine. Check the engine you plan with before you claim a gain.
- Price a meta-action at the cost of its steps unless you have a reason to price it otherwise, and say which you chose.
- A macro needs the guards its steps need. `carry-two` has `(not (= ?b1 ?b2))`. Without it the planner finds `carry-two` on one ball twice, which the five steps cannot do, since the second `pick` needs a ball the first one removed from the room.
- Read the state count first and the seconds second. At small sizes the seconds are mostly translation.
