# Zoekvergelijking en antwoorden

Gemeten op 29 november 2026 op deze Windows-computer, met de gegenereerde
PDDL en `compare.py` (PYTHONHASHSEED=0; limiet 120 s per run).
Tijd omvat grounding; eenmalige metingen, geen gemiddelde.
Versies: unified-planning 1.3.0, up-pyperplan 1.1.0, pyperplan 2.1,
up-fast-downward 1.0.0. Ruwe uitvoer: `out/comparison.txt`.

| task | configuration | length | expanded | seconds |
|---|---|---:|---:|---:|
| a | blind | 6 | 2311 | 0.26 |
| a | admissible | 6 | 7 | 0.10 |
| a | greedy | 6 | 7 | 0.11 |
| a | fast-downward | 7 | 11 | 0.82 |
| d | blind | 12 | 101011 | 9.98 |
| d | admissible | 12 | 3268 | 36.09 |
| d | greedy | 14 | 21 | 0.26 |
| d | fast-downward | 13 | 33 | 0.83 |

De optimale checker vindt voor a/b/d respectievelijk 6/5/12 stappen;
alle replays slagen. Taak c is bewezen onoplosbaar. De getallen verschillen
van de voorbeeldmetingen in de opdracht door onder meer encoding,
objectvolgorde, softwareversies en machine; er is geen timeout geweest.

## 1. Waarom groeit blind search zo sterk van a naar d?

Bij d zijn er twee afleverdoelen in verschillende kamers. De planner moet
meer actiereeksen en volgordes verkennen, inclusief tussenstaten met de ene
fles al afgeleverd en de andere nog niet. Breadth-first search verkent alle
ondiepere toestanden voordat het een doel op diepte 12 bereikt, zonder te
weten welke actie dichter bij een aflevering komt. Het aantal uitgebreide
nodes stijgt hier van 2311 naar 101011, ongeveer 44 keer zoveel.

## 2. Wie garandeert het kortste plan, en wat vonden de anderen?

Blind breadth-first search bij gelijke actiekosten en A* met de admissibele
h_max-heuristiek garanderen de kortste planlengte. De aparte checker gebruikt
Fast Downward optimaal met LM-cut en vindt eveneens de kortste plannen.
Dat optimaliseert het aantal symbolische acties, niet de fysieke rijafstand:
een navigate-to kan meerdere kaartverbindingen omvatten.

Greedy h_FF en Fast Downward lama-first uit de vergelijking bieden die
garantie niet. Greedy vindt voor a wel het optimum (6), maar voor d 14 in
plaats van 12. Lama-first vindt 7 en 13, beide langer dan het optimum.
Geen plan is korter dan het admissibele resultaat. Minder uitgebreide nodes
betekent bovendien niet altijd minder tijd: h_max kost hier genoeg rekenwerk
dat A* op d ondanks minder nodes langer duurt dan blind search.

## 3. Welke ontbrekende fact maakt c onmogelijk, en wat bij een nieuwe blokkade?

Na het blokkeren van de drie keukenverbindingen ontbreken de reachable-atomen
van buiten de keuken naar de plaatsen binnen de keuken, waaronder de
worktop_place met de gevraagde fles. Onder de geslotenwereldaanname zijn die
bereikbaarheidsfeiten dus false. navigate-to kan de robot niet tot bij de
fles brengen, en zonder die fles kan het has-doel voor Ann niet waar worden.

Ontdekt de robot de blokkade onderweg, dan moet hij de huidige navigatie
stoppen, de geblokkeerde verbinding in de belief-graaf markeren, bereikbaarheid
opnieuw berekenen en herplannen vanuit zijn werkelijk bekende toestand,
inclusief locatie en wat hij vasthoudt. Is er geen alternatieve route, dan
meldt hij dat de opdracht momenteel niet uitvoerbaar is; hij mag geen succes
of fictieve bereikbaarheid registreren.
