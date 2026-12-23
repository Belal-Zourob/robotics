# Week 3 results

Getraind en gemeten op 23 december 2026 op één Linux-pc (Intel i7-12650H, CPU),
met `main.py` en `design.py` uit deze map. Versies: mujoco 4.2.0,
torch 2.16.0, stable-baselines3 2.9.2, gymnasium 1.4.0. Ruwe metingen en instellingen staan
in `out/`. De policybestanden staan in de hoofdmap van de cursuscode en worden door
`.gitignore` niet mee gecommit.

Dit vervangt de run van 28 november 2026. De modellen van toen zijn niet bewaard;
hun cijfers (placement 89,0%, docking 60,5%, baseline 34,5%) staan in de
git-geschiedenis. De Webots-meting van 29 november is vervangen omdat
`isfr_placement.wbt` een verschoven tafel en blikje bevatte. De wereld is
teruggezet naar de cursusversie voordat deze metingen begonnen.

`goto_empty.zip` haalt hier 33.5% in plaats van de 39,0% uit de opdracht. De seeds
zijn die uit de opdracht (`EVAL_SEED + i`). De oorzaak is niet gevonden; een andere
CPU of bibliotheekversie is mogelijk. Beide dockingpolicies zijn op dezelfde 200
episodes gemeten: het verschil is +41.5 procentpunten, boven de richtwaarde van +10.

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

Training: workers 4, seed 0, steps 200 000, minutes 44.2 (tegelijk met de dockingtraining).

Evaluation on 200 fresh scenes, each seeded `EVAL_SEED + i`:

| Placement | Success | 95% interval | 0 walls | 1 wall | 2 walls | Time per decision |
|---|---|---|---|---|---|---|
| Your design | 172/200 (86.0%) | 80.5–90.1% | 75/87 (86.2%) | 64/76 (84.2%) | 33/37 (89.2%) | 0.51 ms |
| Your design, then `slide_in` | 170/200 (85.0%) | 79.4–89.3% | 76/87 (87.4%) | 61/76 (80.3%) | 33/37 (89.2%) | 71.43 ms |
| Naive design (cursuscijfer, seeds 0 en 1; niet zelf getraind) | 161/200 (80.5%) | 74.5–85.4% | niet gemeten | niet gemeten | niet gemeten | niet gemeten |
| Sampler, first accepted | 200/200 (100.0%) | 98.1–100.0% | 87/87 (100.0%) | 76/76 (100.0%) | 37/37 (100.0%) | 18.05 ms |
| Sampler, nearest accepted | 200/200 (100.0%) | 98.1–100.0% | 87/87 (100.0%) | 76/76 (100.0%) | 37/37 (100.0%) | 418.53 ms |

Travel on the scenes all four solved, 165 of 200:

| Placement | Distance, median (m) | Distance, interquartile range (m) | Turning, median (°) | Stand-off, median (m) | Within 10 cm |
|---|---|---|---|---|---|
| Your design | 1.32 | 0.91–1.99 | 103.6 | 0.95 | 5 |
| Your design, then `slide_in` | 1.41 | 1.00–1.99 | 97.4 | 0.80 | 5 |
| Sampler, first accepted | 1.69 | 1.19–2.33 | 127.5 | 0.85 | 33 |
| Sampler, nearest accepted | 1.11 | 0.83–1.53 | 48.7 | 0.91 | 49 |

Does your design's 95% interval separate from the naive one's? Why, or why
not?

> Nee. Ons interval (80,5–90,1%) overlapt met dat van het naïeve ontwerp
> (74,5–85,4%). We scoren 5,5 procentpunten hoger, maar met 200 scènes is dat
> te weinig om toeval uit te sluiten. Het naïeve cijfer komt uit de cursus; we
> hebben dat ontwerp niet zelf getraind.
> De vaste actie lost al een groot deel op: elke voorgestelde pose staat 0,3 tot
> 1,2 m van het blikje en kijkt er ongeveer naar. Onze observatie voegt de tafel
> en de lidar toe, en dat kan alleen helpen waar een obstakel in de weg staat.
> Daar zit ook onze grootste restfout: van de 28 mislukte scènes zijn er 19 een
> botsende basispose en 9 een pose waarvoor de IK geen oplossing vindt.

The nearest sampler succeeds more often and turns the robot less, at a
higher cost per decision. Where in the fetch system does that cost matter,
and what would your reward need in order to trade success against travel?

> De keuze valt één keer per grijppoging, in de stap `place-base-for`. Een
> mediaan van 419 ms is klein tegenover de 7 tot 30 s die de rit in onze
> Webots-proeven duurde. De kost telt pas mee als er vaak gekozen moet worden,
> bijvoorbeeld bij herplannen of bij veel kandidaatplaatsen. Onze policy beslist
> in 0,51 ms, maar faalt in 14% van de scènes waar de sampler altijd slaagt.
> Onze reward trekt 0,2 per meter en 0,05 per radiaal af, tegenover +3 voor een
> bereikbare pose. Succes weegt dus veel zwaarder dan afstand, en dat zie je: de
> policy draait mediaan 104° en de nearest sampler 49°. Om minder te rijden
> moeten die twee gewichten omhoog, vooral dat voor draaien. Ze moeten wel klein
> blijven tegenover het verschil tussen succes en falen, anders kiest de policy
> dichtbije poses die de arm niet haalt.

Does your placement use `slide_in`? Compare the stand-off it gains with
what it costs per decision, and say which you chose.

> Nee, we gebruiken `slide_in` niet, ook niet in de Webots-proeven. Het brengt
> de mediane stand-off van 0,95 naar 0,80 m, dus verder van de grens van het
> armbereik, en kost 71 ms in plaats van 0,51 ms per beslissing. Het succes
> steeg niet: 170 tegenover 172 van de 200 scènes. In 5 scènes hielp het en in 7
> ging een goede pose verloren. De kortere afstand kan nuttig zijn als de basis
> onnauwkeurig aankomt, maar dat hebben we niet apart gemeten.

Webots, `webots-placement`. Poses in the world frame: x and y in metres, yaw
in radians.

| Start | Proposed | Reached, by odometry | Reached, from the scene tree | IK success | IK residual |
|---|---|---|---|---|---|
| A | (0.731, -0.108, 0.477) | (0.893, -0.096, 0.390) | (0.900, -0.097, 0.390) | ja | 0.005 m |
| B | (0.774, -0.212, 0.836) | (0.810, -0.172, 0.922) | (0.819, -0.171, 0.920) | ja | 0.001 m |
| C | (0.627, -0.053, 0.239) | (0.622, -0.241, 0.156) | (0.636, -0.261, 0.154) | ja | 0.004 m |

## Part 2. Docking

Your reward, in two or three sentences:

> Docking krijgt +20 bij succes en -20 bij botsing. Elke andere stap krijgt -0,05
> plus 6 maal de vooruitgang in afstand en 0,5 maal de verbetering van de absolute
> yaw-fout. Timeout krijgt geen aparte beloning, omdat PPO die toestand bootstrapt.

Training: workers 6, steps 1 806 336, time 59.2 min (tegelijk met de placementtraining).

Evaluation on 200 episodes, each seeded `EVAL_SEED + i`:

| Policy | Success | Collision | Timeout |
|---|---|---|---|
| `goto_empty.zip` | 33.5% | 30.0% | 36.5% |
| Your `docking-policy.zip` | 75.0% | 17.0% | 8.0% |

Tolerance, on 100 scenes:

| Placement pose | IK success |
|---|---|
| Unmoved | 91.0% |
| Moved 5 cm | 86.0% |
| Moved 10 cm | 80.0% |
| Moved 20 cm | 56.0% |
| Turned 5° | 85.0% |
| Turned 10° | 88.0% |

Webots. Off by is the distance and turn between the proposed pose and the
pose reached, from the scene tree if you read it, otherwise by odometry.
Say which. The `drive_to` rows come from part 1's `webots-placement` trials.

| Start | Drive | Off by (cm, °) | From | Time (s) | IK success |
|---|---|---|---|---|---|
| A | `webots-chain` | 6.5 cm, 5.6° | scene tree | 30.0 | ja |
| A | `drive_to`, part 1 | 16.9 cm, 5.0° | scene tree | 7.4 | ja |
| B | `webots-chain` | 8.6 cm, 1.6° | scene tree | 30.0 | ja |
| B | `drive_to`, part 1 | 6.1 cm, 4.8° | scene tree | 8.4 | ja |
| C | `webots-chain` | 3.7 cm, 4.0° | scene tree | 23.1 | ja |
| C | `drive_to`, part 1 | 20.8 cm, 4.9° | scene tree | 13.2 | ja |

Elke rij is één proef vanaf een verse wereld. De scene-tree-pose is uitgelezen met
een aparte supervisor in een kopie van de wereld, die niets aanstuurt. Tafel en
blikje bleven in alle proeven op hun plaats.

We hebben elke proef één keer herhaald. Over de zes proeven per methode:

| Drive | Off by, scene tree (cm) | Off by (°) | Time (s) | Binnen 5 cm en 5° (odometrie) | IK success |
|---|---|---|---|---|---|
| `webots-chain` | 3.7–9.1, mediaan 6.7 | 1.6–7.5 | 23.1–30.0 | 2/6 | 6/6 |
| `drive_to` | 6.1–20.8, mediaan 16.9 | 4.8–5.0 | 7.4–13.2 | 0/6 | 6/6 |

Wanneer `webots-chain` 30 s duurt, is de tijdslimiet bereikt voordat de basis binnen
5 cm en 5° stilstond. Dat de IK dan toch slaagt, past bij de tolerantietabel: een
kleine afwijking kost meestal niet de bereikbaarheid. IK-succes is geen bewezen
greep; de arm heeft het blikje in deze proeven niet vastgenomen.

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
> Zonder shaping loont doorrijden alleen als de kans op succes groot genoeg is:
> op stap T is het verschil met wachten 0,99^(T-1)(40p-15), dus positief vanaf
> een slaagkans p van 37,5%. Bij een lagere kans is stilstaan het goedkoopst.
> In de evaluatie zien we 8% time-outs en 17% botsingen. Dat lijkt niet op een
> policy die massaal opgeeft, maar het bewijst niet dat de valkuil weg is.
