# 02 — Wrap a learned policy in the skill contract

## Onze oplossing starten (Windows)

Deze oefening heeft **geen Webots-wereld nodig**. De pendulum wordt met
Gymnasium gesimuleerd. SAC leert hoeveel draaikracht nodig is om hem omhoog
te zwaaien en rechtop te houden. De skill beslist daarna of het resultaat
goed genoeg is voor een toekomstige planner.

Vanuit `C:\Users\sammy\Desktop\ROBOTICS\isfr2627-main`:

```powershell
$env:PYTHONPATH = (Get-Location).Path

# Eenmalig trainen, of opnieuw wanneer je de training aanpast:
.\.venv\Scripts\python exercises/02-skill-model/main.py --train

# De opgeslagen policy testen en de eerste acht pogingen bekijken:
.\.venv\Scripts\python exercises/02-skill-model/main.py --run --watch

# Vergelijken met willekeurige acties:
.\.venv\Scripts\python exercises/02-skill-model/main.py --run-untrained --watch

# Grafieken bewaren in plaats van een animatievenster openen:
.\.venv\Scripts\python exercises/02-skill-model/main.py --run --plot
```

`--watch` toont de episodes nadat de twintig evaluaties afgelopen zijn.
`pendulum-policy.zip` wordt in de repositorymap opgeslagen. Bij `--run`
wordt dit bestand geladen; er wordt dan niet opnieuw getraind.

### Gekozen succes- en faalcriteria

- Hoek maximaal **12 graden** van rechtop: ruim binnen de circa 24 graden
  waarbinnen de motor de staaf volgens het meegeleverde voorbeeld kan houden.
- Draaisnelheid maximaal **0,8 rad/s**: snel bovenaan passeren telt niet als balans.
- Beide voorwaarden moeten **20 opeenvolgende stappen** gelden, dus één
  seconde bij de 0,05 s-tijdstap van Pendulum. Een overschrijding zet de teller terug.
- Na **200 stappen** zonder die balans volgt `FAILURE` met het tickbudget als reden.
  Een geslaagde hold op de laatste stap telt wel als succes.
- Een start die al rechtop is, blijft behouden en moet dezelfde hold aantonen.
  We gooien geen gunstige of ongunstige beginstanden weg.

`sense()` geeft naast de observatie ook de symbolische feiten terug.
`(pendulum-ready)` is de precondition; `(balanced)` ontstaat pas na de
gecontroleerde hold en is het effect. Alleen `is_done()` aanroepen verandert
geen tellers: twintig keer dezelfde meting lezen mag geen succes opleveren.

Training gebruikt seed 0 en 10.000 SAC-stappen op CPU. Evaluatie gebruikt
seeds 1000 tot en met 1019, voor zowel geleerd als willekeurig. De willekeurige
acties hebben hun eigen seed 0. Versies en hardware kunnen trainingsresultaten
beïnvloeden; de echte controle is minstens 18 successen op 20 pogingen.

De lokale logische tests draaien met:

```powershell
.\.venv\Scripts\python -m pytest exercises/02-skill-model/test_skill_model.py -q
```

De oorspronkelijke opdracht staat hieronder.

### Gemeten resultaat — 28 november 2026

De policy is al getraind en staat als `pendulum-policy.zip` in de repositorymap.
Je kunt dus direct `--run --watch` gebruiken.

| Controle | Resultaat |
| --- | --- |
| SAC-training | 10.000 stappen, seed 0, 213 seconden |
| Opgeslagen en herladen policy | 20/20 successen |
| Willekeurige policy, dezelfde beginstanden | 0/20 successen; 20 keer tickbudget 200 |
| Skilllogica en symbolische feiten | 7 tests geslaagd |
| Ruff lint en formattering | Geslaagd |
| CartPole-voorbeeld | Opgeslagen en herladen, gemiddelde score 500 |

Grafieken: `pendulum-run.png` en `pendulum-run-untrained.png` in de repositorymap.
Omgeving: Python 3.13, Gymnasium 1.4.0, Stable-Baselines3 2.9.2 en PyTorch 2.15.0.
De resultaten gelden voor de beschreven seeds; ze zijn geen garantie voor elke
mogelijke beginstand. Het aparte Webots-voorbeeld `02-grasp-skill` is nog niet
uitgevoerd in deze werkronde.

Train a policy that swings a pendulum up and holds it there. Then make it a
`Skill`. A skill can be dispatched by name, knows when it may start, and
reports whether it succeeded or failed when it stops.

No robot, no Webots, no world. Everything here runs on your laptop.

## Task

**Part A — train.** Implement `train()` and `load_policy()`. Use
`stable_baselines3.SAC` on `Pendulum-v1` for 10 000 steps and save the
result. Training takes about
50 s on a laptop. SAC reaches a working swing-up in those 10 000 steps. PPO,
tuned, scores −217 ± 128 after 100 000 steps, which is too unreliable to
wrap. SAC is off-policy and built for continuous actions such as a torque,
and the [week 2 notes](../../site/lectures/02-skill-model.html) explain why
that matters.

**Part B — wrap.** Implement `SwingUpSkill`. Four of the five methods are
mechanical. One is not.

`is_done` is the design work. Gymnasium never terminates `Pendulum-v1`. It
truncates at 200 steps whether the pendulum is balanced or still swinging,
so there is no flag to forward. You decide four things:

- How far from vertical still counts as upright. That is an angle
  threshold.
- Whether the pendulum must be balanced, or may pass through the top at
  speed. Balanced needs a rate threshold as well.
- How long it must stay upright before you call it success.
- What failure is. Nothing fails on its own here, so something has to run
  out.

`go-to` has the same problem in the apartment. Nothing in the world tells
the robot it has arrived, so its `is_done` has to decide as well.

**Part C — annotate and register.** Implement `spec()`, returning a
`SkillSpec` whose `preconditions` and `effects` are `Atom`s in PDDL shape,
the same shape `isfr/skills/catalogue.py` uses for `grasp` and
`go-to`. Register it, then resolve your class back out of the
registry with `registry.load("swing-up")`. That string-to-class step is
exactly what the planner will do in week 6.

## A trap worth knowing about

`Pendulum-v1` resets to a uniformly random angle, so some starts are
already upright. Such a start lies inside the region your `is_done` calls
success, and probably outside your initiation set.

If your `can_start` rejects it, `run_to_completion` returns
`FAILURE("initiation set not satisfied")` on roughly one episode in
sixteen, and it will look like your policy is broken when it is not.

Decide what you want to do about it in `reset()`. There is more than one
defensible answer.

## Run it

```
PYTHONPATH=. python3 exercises/02-skill-model/main.py --train
PYTHONPATH=. python3 exercises/02-skill-model/main.py --run
PYTHONPATH=. python3 exercises/02-skill-model/main.py --run-untrained
```

`PYTHONPATH=.` from the repository root is required. `python3 <script>.py`
puts the script's own directory on `sys.path`, not the current one, so the
bare form fails with `ModuleNotFoundError: No module named 'isfr'` no
matter where you start it.

## Look at it

Add `--plot` or `--watch` to either run to draw the episodes it just
printed.

```
PYTHONPATH=. python3 exercises/02-skill-model/main.py --run --plot
PYTHONPATH=. python3 exercises/02-skill-model/main.py --run-untrained --watch
```

`--plot` writes `pendulum-run.png` or `pendulum-run-untrained.png`. It
shows the angle and the rate against ticks, one line per episode, green
where your `is_done` returned success and red where it returned failure.
Each line ends in a dot on the tick where `is_done` decided. The grey band
is the 24 degrees either side of upright within which the motor can hold
the rod. `--watch` opens a window and animates the first eight episodes.

Both draw what the pendulum did and the verdict your skill returned. They
do not know your thresholds. Check each dot against them: a success should
end inside your angle and rate thresholds, after your hold time. A random
policy sometimes passes close to upright. Find such an episode and check
what your `is_done` said about it.

Both record the environment your skill was given in `__init__`. If your
skill makes its own, they have nothing to draw and stop with an error that
says so.

## Expected outcome

`--train` writes a policy file and prints how long it took.

`--run` runs twenty episodes and prints, for each, the verdict and its
reason. At least 18 should read `SUCCESS`.

`--run-untrained` runs the same skill with a random policy. Every episode
should read `FAILURE`, with a reason your `is_done` wrote that names the
tick budget. A traceback means something else is wrong.

## What to notice

`grasp` fails when the fingers close on nothing. Yours fails when it runs
out of ticks. Neither is an error, and neither raises. A `bool` could only
say that the skill stopped. `is_done` returns a `Termination` so the caller
also learns whether it succeeded and why, and in week 8 a failure is what
triggers replanning.

Notice also what you had to invent. Nobody defined upright for you. You
chose a number, and your skill's success is now defined by it. Write down
what you chose and why.

## Self Check

- [ ] `--train` writes a policy file and prints the training time.
- [ ] `--run` prints `SUCCESS` and the reason your `is_done` gave.
- [ ] The skill reaches upright in at least 18 of 20 episodes.
- [ ] `--run-untrained` prints `FAILURE` for every episode, the reason
      names your tick budget, and no traceback appears.
- [ ] `registry.load("swing-up")` returns your class, resolved from the
      `"module:attr"` string alone.
- [ ] Your `SkillSpec`'s preconditions hold at the start state, and its
      effects do not.
- [ ] After a successful run, an effect `Atom` holds that did not hold
      before.
- [ ] You can state in one sentence what your `is_done` threshold means
      physically.
- [ ] Everything runs with no Webots installed and no world open.

The 18-of-20 gate counts successes and ignores reward. In the lecture's
measurement, two twenty-episode evaluations of the same SAC configuration
scored −153.0 ± 79.3 and −135.3 ± 88.2. A reward gate that noisy would fail
code that is already correct.

After the deadline, the instructor's own version of this micro-project appears in
`data/reference/week-02/`, with a note on how it was produced and what to notice about it. Read it
once you are done.
