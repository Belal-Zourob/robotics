# Week 3 results

## Webots-controle — 29 november 2026

`webots-chain --start A` uitgevoerd na de verbindingsaanpassing. Normaal beëindigd
zonder traceback. Voorgestelde wereldpose: `(0.861, 0.496, -0.149)`;
bereikte wereldpose volgens odometrie: `(0.835, 0.533, -0.070)`.
Afwijking volgens odometrie: **4,6 cm en 4,6°**, simulatieduur **27,8 s**.
IK-verdict: **success True**, residual **0,003 m**, stand-off **0,982 m**,
clearance **0,300 m**. De echte scene-tree-eindpose is nog niet geregistreerd;
dit resultaat bevestigt geen fysieke grijppoging. Starts B en C blijven open.

De runner gebruikt nu één CPU-thread voor policyvoorspelling, een commando-timeout
van 5 s en maakt het kinematicamodel vóór synchrone modus aan. Bij normaal einde
stopt hij de basis en schakelt hij terug naar vrije simulatie. Een wereldreset
tijdens een lopend script verbreekt nog altijd de verbinding; reset vóór de proef.

## Lokale uitvoering — 28 november 2026

De volledige run is lokaal gestart met `run_local.py --workers 4`. De actuele
fase staat in `out/training-status.json`; iedere fase heeft een eigen `.log`.
De volledige metingen worden na afloop automatisch onderaan dit bestand
toegevoegd. De lege oorspronkelijke tabellen hieronder zijn de cursustemplate,
geen gemeten nullen. Webots-metingen blijven open tot de fysieke proeven gedaan zijn.

Vooraf gecontroleerd: 2.000 placement-trainingsstappen in 51 s, herladen van de
policy, vergelijking van vier methodes op drie scènes, tolerance op drie scènes
en vijf gerichte tests. Dit zijn proefruns, geen eindresultaten.

Fill in every table. Rates are counts out of the total, as a percentage,
with the 95% interval where the table asks for one.

## Part 1. Placement

Your design, in one or two sentences each.

- Observation: 64 lidar-minima, begrensd op 3 m, plus objectpositie en tafelgeometrie
  in het robotframe: centrum, cos/sin van yaw en afmetingen. In totaal 74 float32-
  waarden, genormaliseerd en begrensd tot [-1, 1]. Geen verborgen wereldtoestand.
- Reward: botsing -5; onbereikbaar -1 min tweemaal de begrensde IK-residual.
  Bereikbaar krijgt +3 met aftrek voor afstand tot de gekozen stand-off van 0,75 m,
  rijafstand, draaiing en onvoldoende obstakelafstand ten opzichte van 10 cm.
  De stand-off is een ontwerpkeuze die de evaluatie nog moet onderbouwen.

Training: workers ___, seed ___, steps ___, minutes ___.

Evaluation on 200 fresh scenes, each seeded `EVAL_SEED + i`:

| Placement | Success | 95% interval | 0 walls | 1 wall | 2 walls | Time per decision |
|---|---|---|---|---|---|---|
| Your design | | | | | | |
| Your design, then `slide_in` | | | | | | |
| Naive design (80.5% with seeds 0 and 1, or your own run) | | | | | | |
| Sampler, first accepted | | | | | | |
| Sampler, nearest accepted | | | | | | |

Travel on the scenes all four solved, ___ of 200:

| Placement | Distance, median (m) | Distance, interquartile range (m) | Turning, median (°) | Stand-off, median (m) | Within 10 cm |
|---|---|---|---|---|---|
| Your design | | | | | |
| Your design, then `slide_in` | | | | | |
| Sampler, first accepted | | | | | |
| Sampler, nearest accepted | | | | | |

Does your design's 95% interval separate from the naive one's? Why, or why
not?

> Your paragraph.

The nearest sampler succeeds more often and turns the robot less, at a
higher cost per decision. Where in the fetch system does that cost matter,
and what would your reward need in order to trade success against travel?

> Your paragraph.

Does your placement use `slide_in`? Compare the stand-off it gains with
what it costs per decision, and say which you chose.

> Your paragraph.

Webots, `webots-placement`. Poses in the world frame: x and y in metres, yaw
in radians.

| Start | Proposed | Reached, by odometry | Reached, from the scene tree | IK success | IK residual |
|---|---|---|---|---|---|
| A | | | | | |
| B | | | | | |
| C | | | | | |

## Part 2. Docking

Your reward, in two or three sentences:

> Docking krijgt +20 bij succes en -20 bij botsing. Elke andere stap krijgt -0,05
> plus 6 maal de vooruitgang in afstand en 0,5 maal de verbetering van de absolute
> yaw-fout. Timeout krijgt geen aparte beloning, omdat PPO die toestand bootstrapt.

Training: workers ___, steps ___, time ___.

Evaluation on 200 episodes, each seeded `EVAL_SEED + i`:

| Policy | Success | Collision | Timeout |
|---|---|---|---|
| `goto_empty.zip` | | | |
| Your `docking-policy.zip` | | | |

Tolerance, on 100 scenes:

| Placement pose | IK success |
|---|---|
| Unmoved | |
| Moved 5 cm | |
| Moved 10 cm | |
| Moved 20 cm | |
| Turned 5° | |
| Turned 10° | |

Webots. Off by is the distance and turn between the proposed pose and the
pose reached, from the scene tree if you read it, otherwise by odometry.
Say which. The `drive_to` rows come from part 1's `webots-placement` trials.

| Start | Drive | Off by (cm, °) | From | Time (s) | IK success |
|---|---|---|---|---|---|
| A | `webots-chain` | | | | |
| A | `drive_to`, part 1 | | | | |
| B | `webots-chain` | | | | |
| B | `drive_to`, part 1 | | | | |
| C | `webots-chain` | | | | |
| C | `drive_to`, part 1 | | | | |

What does your reward make optimal? Estimate what an episode earns if it
succeeds, if it collides, and if the policy gives up, remembering that a
timeout is bootstrapped (README, part 2). Which ending is cheapest when
success looks unlikely, and what would a policy that learned this do? Name any other behaviour your reward pays for that you
did not intend.

> Voor docking met gamma 0,99 kost blijven stilstaan zonder vooruitgang ongeveer
> -0,05/(1-0,99) = -5. Succes op stap T levert zonder shaping
> -5(1-0,99^(T-1)) + 20*0,99^(T-1); een botsing vervangt +20 door -20.
> Op stap 100 is dat ongeveer +4,24 voor succes en -10,55 voor een botsing.
> Meteen botsen geeft -20. Als succes onmogelijk lijkt, is wachten dus goedkoper
> dan botsen; deze reward kan time-outs verkiezen boven een riskante benadering.
> De tijdslimiet wordt niet als echte terminale toestand geteld en een eenmalige
> timeoutstraf zou dat probleem niet oplossen. Vooruitgangsshaping kan bovendien
> door meetruis of heen-en-weerbeweging kleine onbedoelde opbrengsten geven:
> afstandsverschillen zijn hier geen strikt gamma-gecorrigeerde potential shaping.
> De uiteindelijke succes-, botsings- en time-outrates moeten uitwijzen wat de
> geleerde policy daadwerkelijk doet; de formule alleen bewijst geen goede policy.

<!-- LOCAL_RESULTS -->
## Automatisch gemeten lokale resultaten

Volledige lokale run; ruwe data, versies en logs staan in `out/`.

| Stap | Duur (min) |
|---|---:|
| train-placement | 70.4 |
| eval-placement | 3.6 |
| tolerance | 0.3 |
| baseline-docking | 0.0 |
| train-docking | 217.1 |
| eval-docking | 31.3 |

| Placement | Succes | Wilson 95% | 0/1/2 muren | Mediaan (ms) |
|---|---:|---|---|---:|
| policy | 178/200 (89.0%) | 83.9–92.6% | 76/87, 67/76, 35/37 | 0.55 |
| policy_slide_in | 177/200 (88.5%) | 83.3–92.2% | 79/87, 63/76, 35/37 | 142.44 |
| sampler_first | 200/200 (100.0%) | 98.1–100.0% | 87/87, 76/76, 37/37 | 34.30 |
| sampler_nearest | 200/200 (100.0%) | 98.1–100.0% | 87/87, 76/76, 37/37 | 816.75 |

Gemeenschappelijke successen: 173/200.

| Methode | Afstand mediaan (m) | Afstand Q1–Q3 (m) | Draaien (°) | Stand-off (m) | Binnen 10 cm |
|---|---:|---|---:|---:|---:|
| policy | 1.209 | 0.800–1.692 | 92.1 | 0.918 | 13 |
| policy_slide_in | 1.298 | 0.821–1.707 | 88.2 | 0.800 | 13 |
| sampler_first | 1.693 | 1.160–2.313 | 124.2 | 0.851 | 39 |
| sampler_nearest | 1.108 | 0.817–1.400 | 49.9 | 0.914 | 52 |

Het eigen 95%-interval overlapt met het gepubliceerde naïeve interval van 74,5–85,4%. Dit is een vergelijking met het cursusresultaat, geen eigen hertraining van de naïeve policy.

| Dockingpolicy | Succes | Botsing | Timeout | Instabiel |
|---|---:|---:|---:|---:|
| goto_empty | 34.5% | 28.5% | 37.0% | 0.0% |
| docking-policy | 60.5% | 18.0% | 21.5% | 0.0% |

Verschil: +26.0 procentpunten; de richtwaarde van +10 is gehaald.

Tolerance: 100/100 scènes hadden een aanvaarde placement; percentages gebruiken dat aantal als noemer.

| Afwijking | IK-succes |
|---|---:|
| unmoved | 91.0% |
| move_5cm | 86.0% |
| move_10cm | 80.0% |
| move_20cm | 56.0% |
| turn_5deg | 85.0% |
| turn_10deg | 88.0% |

**Nog uit te voeren:** Webots-starts A, B en C voor placement en docking, met echte scene-tree-posities. Lokale training bewijst geen overdracht naar Webots.
