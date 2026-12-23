# Intelligent Robotics — van oefeningen naar één intelligente robot

## Afgevinkt — eerdere oefeningen en voorbereiding

Alle eerder afgevinkte taken staan hieronder, met hun oorspronkelijke tekst. De statusnotities en beperkingen blijven bij de fases verderop staan; een afsluiting op gebruikersbevestiging blijft daarvan onderscheiden.

### 0. Alles werkend krijgen

- [x] De repositorystructuur bekijken: `isfr/`, `examples/`, `exercises/`, `webots/`, `data/` en `tests/`.
- [x] Webots R2025a en Python 3.10+ voorzien volgens de repository-README.
- [x] Algemene `python -m pytest -q` uitgevoerd op 30 november 2026: 521 geslaagd, 4 gefaald. Dit is een controle na de oefeningen, geen bewaarde beginmeting; details bij fase 8.
- [x] De C++-controller `isfr_bridge` bouwen en controleren dat Webots hem effectief start. Verbinding gecontroleerd: 37 devices, tijdstap 32 ms en oplopende simulatietijd.
- [x] Een werkende startprocedure voor Windows vastleggen. De meegeleverde `.sh`-scripts zijn Bash-scripts; bepaal hoe je die gebruikt of hoe je de controller met de Webots-toolchain bouwt.

### 1. Robot aansturen en sensoren uitlezen

- [x] `examples/01-robot-devices/main.py` lezen en uitvoeren in `isfr_devices.wbt`.
- [x] Rijden, camera, arm en grijper afzonderlijk herkennen in de code en in Webots.
- [x] Ook `--sync` proberen vanuit dezelfde beginstaat; het verschil tussen simulatietijd en echte tijd begrijpen.
- [x] In `exercises/01-introduction/main.py` de functies `drive_square()` en `closure_error()` invullen.
- [x] Deel A uitvoeren in `isfr_motor_test.wbt`: vier zijden van 1 meter en vier rechte bochten, met poses aan start en hoeken.
- [x] De eerste sluitfout bewaren en de aansturing verbeteren tot een herkenbaar vierkant met een sluitfout onder 0,3 m.
- [x] De echte begin- en eindpositie uit de Webots-scene tree vergelijken met de odometrie; het verschil noteren.
- [x] `capture_frame()` implementeren, inclusief PNG-opslag en controle op schrijffouten.
- [x] Deel B uitvoeren in `isfr_devices.wbt`.
- [x] De PNG openen: het blikje moet zichtbaar zijn. Een extra sensorwaarde uitlezen en controleren dat die verandert na beweging.
- [x] Beide delen opnieuw uitvoeren en de Self Check afwerken.

### 2. Een geleerde policy als skill gebruiken

- [x] Het CartPole-voorbeeld draaien: PPO-training, evaluatie, opslaan en opnieuw laden volgen. Dit heeft geen Webots nodig.
- [x] Het grasp-voorbeeld draaien in `isfr_devices.wbt` en de registry, preconditions, effects en termination bekijken.
- [x] Controleren dat grijpen zonder object `FAILURE` geeft en openen `SUCCESS`: dat zijn normale skillresultaten.
- [x] In oefening 02 `train()` en `load_policy()` implementeren: SAC op `Pendulum-v1`, 10.000 trainingsstappen.
- [x] `SwingUpSkill` invullen met de voorziene skillinterface en de meegegeven omgeving gebruiken.
- [x] Grenzen voor hoek, draaisnelheid, vasthoudtijd en tickbudget kiezen en kort motiveren.
- [x] Vastleggen wat er gebeurt wanneer de pendulum bij de start al rechtop staat.
- [x] `spec()` schrijven met `Atom`-preconditions en effects; registreren en laden via `registry.load("swing-up")`.
- [x] `--train`, `--run` en `--run-untrained` uitvoeren.
- [x] Met `--plot` of `--watch` controleren of de verdicts fysiek kloppen: even bovenaan passeren telt niet automatisch als balanceren.
- [x] Controleren dat de geleerde skill minstens 18 van 20 episodes slaagt en de ongetrainde variant telkens faalt met het tickbudget als reden.
- [x] Controleren dat een effect na succes waar is dat vóór uitvoering niet waar was.

### 3. Placement en docking leren en testen

- [x] **Oefening 03 afgesloten op verzoek van de gebruiker (29 november 2026).** Training en evaluatie klaar: placement 89%, docking 60,5% tegenover baseline 34,5%. Webots-chain A door gebruiker bevestigd met succesvol IK-verdict. Niet-bevestigde deelproeven hieronder blijven herkenbaar; B/C en echte scene-tree-poses zijn niet gecontroleerd.
- [x] Het onderscheid begrijpen: placement kiest een bereikbare pose; docking rijdt er nauwkeurig naartoe.
- [x] `RESULTS.md` openen en vooraf bekijken welke metingen nodig zijn.
- [x] In `design.py` de functies `observe`, `reward` en `OBSERVATION_SPACE` invullen.
- [x] Alleen waarneembare informatie gebruiken als input, zodat dezelfde observatie ook in Webots bruikbaar is.
- [x] In de reward rekening houden met bereikbaarheid en minstens 10 cm obstakelafstand, met marge voor aankomstfouten.
- [x] Eerst een korte proeftraining doen om shapes, rewards en opslaan/laden te controleren; daarna de voorziene training uitvoeren.
- [x] `evaluate_placement` implementeren op 200 nieuwe scènes, met vaste evaluatieseeds en deterministische acties.
- [x] Succespercentage, Wilson-interval van 95% en resultaten per aantal muren rapporteren.
- [x] Vergelijken: eigen policy, eigen policy met `slide_in`, klassieke sampler en sampler met `nearest=True`; per methode ook de mediane beslistijd meten.
- [x] Voor de scènes die alle vier oplossen afstand, draaiing, stand-off en poses binnen 10 cm van obstakels vergelijken. Voor iedere sampler dezelfde scène resetten.
- [x] `evaluate_docking` schrijven en eerst de meegeleverde `goto_empty.zip` evalueren op 200 episodes.
- [x] De baseline controleren: de README noemt 39% succes; bij afwijking eerst seeds en evaluatie-instellingen nakijken.
- [x] `docking_reward` ontwerpen en de bestaande policy verder trainen met `train-docking`.
- [x] De eindpolicy evalueren op dezelfde episodes: succes, botsingen en time-outs rapporteren.
- [x] De self-checkrichtwaarde van minstens 10 procentpunten verbetering controleren; afwijkingen onderzoeken en eerlijk rapporteren.
- [x] `tolerance` implementeren: 0, 5, 10 en 20 cm positieafwijking, plus 5° en 10° draaiing.
- [x] De dockingreward doorrekenen voor succes, botsing en opgeven, inclusief het effect van truncation en de gedisconteerde blijvende stapkost.
- [x] Training en evaluatie duidelijk gescheiden houden, zodat een evaluatierun niet onbedoeld opnieuw traint.
- [x] Opslaan/laden en een korte evaluatie opnieuw controleren; een volledige training alleen herhalen als gedrag of trainingslogica veranderd is.

### 4. Het appartement modelleren met een ontologie

- [x] Het voorbeeld draaien en queryresultaten vóór en na OWL 2 RL-reasoning vergelijken.
- [x] `inventory.md`, `floorplan.svg` en de basisontologie bekijken.
- [x] In `apartment.ttl` de dranktaxonomie, kamerregels, negen kamers, plaatsen, meubels, zeven dranken en vijf personen modelleren.
- [x] Kamers alleen expliciet als `isfr:Room` typeren; het kamertype laten afleiden.
- [x] Het verschil bewaken tussen de verpakking die een detector kan herkennen en de inhoud die extra kennis vereist.
- [x] De zes SPARQL-vragen in `queries/` uitwerken, inclusief beide lezingen voor Dev via `cq6.rq` en het nieuwe `cq6b.rq`.
- [x] In `notes.md` de aannames achter die twee lezingen uitleggen en aangeven waarop de robot mag handelen.
- [x] `answer.py` uitvoeren: geen inconsistenties, correcte afleidingen en antwoorden volgens de Self Check.

### 5. Een topologische kaart en grounding maken

- [x] Het voorbeeld uitvoeren: routes, geblokkeerde verbindingen, stubdetecties en grounding volgen.
- [x] De keuken en beide woonkamers modelleren in `map.ttl`, met ongeveer 8–12 plaatsen.
- [x] De verplichte plaatsen opnemen: `round_table_place`, `coffee_table_place`, `dining_table_place` en `sofa_place`.
- [x] Elke plaats één gap- of objectanker geven, met het juiste lokaal referentiekader en de juiste kamer.
- [x] Approach-poses invullen in `approach.csv`, rekening houdend met kijkrichting en detectiebereik.
- [x] Relatieve edge-hints berekenen vanuit bron- en doelpose. Elke verbinding één richting geven; de omgekeerde wordt afgeleid.
- [x] Controleren dat `map.ttl` geen wereldcoördinaten bevat.
- [x] `queries/rooms.rq` en `queries/drinks.rq` uitwerken.
- [x] `check.py` uitvoeren: routes voor alle vereiste paren, alleen toegelaten kaartpredicaten, juiste keukenafleiding en grounding van waterfles plus vijf bierflessen in hun correcte kamer.

### 6. Van kennisgraaf naar een uitvoerbaar symbolisch plan

- [x] Het Gripper-voorbeeld draaien: blind, admissible en greedy search vergelijken en de ontbrekende beginpositie onderzoeken.
- [x] `isfr/skills/catalogue.py` en taken `a.json` tot `d.json` lezen.
- [x] In `planner.py` de functie `domain(registry)` invullen met exact de zes plannable skills, hun types, preconditions en effects.
- [x] `problem(kg, task, registry)` invullen met startplaats, bereikbaarheid, objecten, personen, lege grijper en afleverdoelen.
- [x] Geblokkeerde edges verwerken vóór bereikbaarheid wordt berekend.
- [x] `solve(...)` implementeren, inclusief `None` wanneer geen plan bestaat.
- [x] `steps(...)` implementeren: acties terugvertalen naar geregistreerde skills en argumenten als IRIs waar vereist.
- [x] `check.py` draaien: a, b en d hebben onder de optimale planner respectievelijk 6, 5 en 12 stappen; c heeft geen plan.
- [x] Controleren dat elke planreplay slaagt zonder geschonden preconditions en het doel bereikt.
- [x] `compare.py` uitvoeren nadat de PDDL-bestanden gemaakt zijn; planlengte, zoeknodes en tijd invullen in `ANSWERS.md` en de drie vragen beantwoorden.
- [x] Als Fast Downward niet installeert: de beschreven `--planner pyperplan-opt`-fallback voor `check.py` gebruiken en ontbrekende vergelijkingsmetingen expliciet aangeven.

### 7. Skills combineren tot meta-acties

- [x] Het voorbeeld draaien en het verschil tussen macroplanlengte, uitgeklapte stappen en onderzochte zoeknodes begrijpen.
- [x] `validate` in `derive.py` schrijven: variabelen, bestaande skills/meta-acties, aantal argumenten en cycli controleren.
- [x] `derive` schrijven: preconditions en effects over de stappen afleiden, deletes vóór adds toepassen en tegenstrijdigheden met stap en atom melden.
- [x] `fetch` schrijven in `meta_actions.ttl`: vijf getypeerde parameters en de zes voorgeschreven stappen. Preconditions en effects worden afgeleid.
- [x] `grasp-twice` ongewijzigd laten en controleren dat die terecht wordt afgekeurd.
- [x] `check.py` uitvoeren: `fetch` heeft zes preconditions en elf effects.
- [x] `compare.py` uitvoeren met beide Fast Downward-engines; iedere macro uitklappen en de volledige replay controleren.
- [x] Onder de optimale engine dezelfde uitgeklapte lengte controleren: 6 voor taak a en 12 voor taak d, zowel zonder als met macro.
- [x] Tabellen en drie antwoorden in `ANSWERS.md` afwerken; verschillen in zoekdoel tussen de engines benoemen.
- [x] Bij ontbrekende Fast Downward-ondersteuning de vergelijkingsstap als open blokkade noteren: de pyperplan-fallback van oefening 06 ondersteunt hier de benodigde kostenmetric niet.

### 8. Controle vóór het grote project

- [x] Per oefening de code, resultaten, commando's en beperkingen terug kunnen vinden: README/RUN, RESULTS/ANSWERS en lokale testbestanden.
- [x] Aangeleverde cursustekst en gebruikerskeuzes op 1 december 2026 verwerkt in de projectscope. De gedetailleerde rubric ontbreekt nog, maar blokkeert de afgesproken aanpak niet.
- [x] Open problemen en hun gevolgen voor integratie vastgelegd in de audit hieronder.
- [x] Bronbestanden van de oefeningen bewaard en ZIP-integriteit gecontroleerd: `backups/exercises-before-project-20261130-190347.zip` (54 bestanden). Policybestanden blijven in de root; hun SHA-256-hashes zitten in het archief. Dit vervangt geen Git-versiebeheer.

---

## Open taken, context en verdere planning

Eerst de voorbeelden begrijpen en alle oefeningen apart afwerken. Daarna de werkende onderdelen samenbrengen in één project. Code cleanen doen we wanneer dat hergebruik, debugging of de eindoplevering echt helpt.

Deze lijst volgt de oefeningen en de aangeleverde cursustekst: het eindproject is een fetch-robot, met code, kort verslag en presentatie. Scope vastgelegd op 1 december 2026: hetzelfde appartement/floorplan, eerst een drankje voor een ontvanger, obstakels ontwijken en verdergaan. De concrete werkpakketten zijn onze aanpak, geen aanvullende officiele rubric.

**Voortgang 30 november 2026:** oefeningen 01-07 zijn afgesloten; 07 is nu eveneens getest. Nog niet uitgevoerde Webots-metingen, de algemene basistest en versiebeheer blijven hieronder open. Volgende fase: controle voor de projectintegratie (fase 8).

## Werkwijze

- Werk de fases hieronder in volgorde af: voorbeeld → oefening → self-check → resultaten bewaren.
- Vink een taak af wanneer het resultaat gecontroleerd is. Vermeld bij de status of dit lokaal getest is of door de gebruiker bevestigd werd.
- De oefeningen zijn volgens de cursus onafhankelijk. Bij een blokkade: noteer wat ontbreekt en werk eventueel verder aan de volgende oefening. Start de projectintegratie pas na de controle in fase 8.
- Gebruik de volledige Self Check in elke gelinkte README als controle; de criteria hieronder helpen je om overzicht te houden.
- Bewaar per oefening het startcommando, relevante instellingen/seeds, resultaten en gekende beperkingen. Gebruik bestaande bestanden zoals `RESULTS.md` en `ANSWERS.md` waar die voorzien zijn.
- Bekijk de docentversie in `data/reference/week-NN/` pas na je eigen poging, wanneer die beschikbaar is.

## 0. Alles werkend krijgen

Bron: [installatie en werking](README.md).

- [ ] Een virtual environment maken en `requirements.txt` installeren.
- [ ] Simulator en Python-script in aparte processen starten en de verbinding controleren met voorbeeld 01.
- [ ] Versiebeheer voorzien en een beginversie bewaren.

Voor Python-commando's in PowerShell, vanuit deze repositorymap:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
$env:PYTHONPATH = (Get-Location).Path
python examples/01-robot-devices/main.py
```

Dit vervangt voor Python de Bash-notatie `PYTHONPATH=. python3 ...` uit de cursus. Het bouwt of start de Webots-controller niet. Zet `PYTHONPATH` opnieuw wanneer je een nieuwe terminal opent.

**Klaar wanneer:** de basistests gecontroleerd zijn en voorbeeld 01 met een draaiende simulator communiceert zonder `BridgeError`.

## 1. Robot aansturen en sensoren uitlezen

Bronnen: [voorbeeld 01](examples/01-robot-devices/README.md) · [oefening 01](exercises/01-introduction/README.md).


**Klaar wanneer:** het vierkant, de posevergelijking, het camerabeeld en de sensorwaarde aantoonbaar werken.

**Status 28 november 2026:** volledig afgerond en afgevinkt op bevestiging van de gebruiker. De vierkantrit is door de gebruiker in Webots uitgevoerd; de lokale codecontroles en bridgeverbinding zijn eerder door Codex getest.

## 2. Een geleerde policy als skill gebruiken

Bronnen: [RL-voorbeeld](examples/02-rl-fundamentals/README.md) · [grasp-voorbeeld](examples/02-grasp-skill/README.md) · [oefening 02](exercises/02-skill-model/README.md).


**Klaar wanneer:** de skill via haar naam geladen wordt en correct succes of falen met een reden rapporteert. In het eindproject hergebruiken we dit skillcontract; de pendulum zelf hoort niet bij de appartementrobot.

**Status 28 november 2026:** oefening 02 geïmplementeerd en getest. SAC: 10.000 stappen in 213 s, 20/20 successen; willekeurige policy: 0/20 successen, telkens gestopt op tickbudget 200. Zeven tests en Ruff geslaagd. Model: pendulum-policy.zip; grafieken: pendulum-run.png en pendulum-run-untrained.png. CartPole-voorbeeld uitgevoerd, opgeslagen en herladen met score 500. Volledige fase 02 afgevinkt op verzoek van de gebruiker; het losse graspvoorbeeld is niet door Codex uitgevoerd.

## 3. Placement en docking leren en testen

Bronnen: [voorbeeld 03](examples/03-training-policies/README.md) · [oefening 03](exercises/03-training-policies/README.md).


### 3A. Eerst de baseline begrijpen

- [ ] Het trainingsvoorbeeld draaien en de naïeve policy vergelijken met de klassieke sampler.
- [ ] De Webots-modus van het voorbeeld proberen in `isfr_placement.wbt`.

### 3B. Placement

- [ ] In `RESULTS.md` uitleggen of het interval verschilt van dat van de naïeve baseline onder vergelijkbare trainingsinstellingen. De korte example-run is niet dezelfde benchmark.
- [ ] `webots-placement --start A`, `B` en `C` uitvoeren in de bijbehorende placement-werelden.
- [ ] Voorgestelde pose, bereikte odometriepose, echte scene-tree-pose en verdict bewaren.

### 3C. Docking

- [ ] `webots-chain` uitvoeren voor start A, B en C en vergelijken met placement gevolgd door `drive_to`.
- [ ] Alle tabellen en de rewardbespreking in `RESULTS.md` afwerken; policybestanden en trainingsinstellingen bewaren.

**Klaar wanneer:** beide policies opgeslagen en geëvalueerd zijn, alle Webots-proeven uitgevoerd zijn en de resultaten verklaard zijn. Trainen gebeurt hier in MuJoCo; overdracht wordt in Webots gemeten. De oefening geeft geen slaagdrempel voor placement of de Webots-proeven.

### Clean-upmoment 1 — na de experimenten

- [ ] Alleen duplicatie opruimen die tijdens training en evaluatie is ontstaan: seeds, paden, instellingen en herhaalde meetcode.
- [ ] Tijdelijke debugprints en ongebruikte probeercode verwijderen; noodzakelijke meetlogs bewaren.
- [ ] De werkende oefenversies bewaren in versiebeheer.

## 4. Het appartement modelleren met een ontologie

Bronnen: [voorbeeld 04](examples/04-ontologies/README.md) · [oefening 04](exercises/04-ontologies/README.md). Geen Webots nodig.

- [ ] Optioneel: een eigen zevende vraag toevoegen als `queries/cq7.rq`.

**Status 29 november 2026:** uitgevoerd; alle verplichte queryresultaten kloppen en geen inconsistenties. Startinstructies: `exercises/04-ontologies/RUN.md`.

**Klaar wanneer:** alle verplichte vragen de verwachte resultaten geven en je kan uitleggen welke kennis afgeleid is en welke expliciet ingevoerd werd.

## 5. Een topologische kaart en grounding maken

Bronnen: [voorbeeld 05](examples/05-topological-map/README.md) · [oefening 05](exercises/05-topological-map/README.md). Geen Webots nodig.


**Status 29 november 2026:** uitgewerkt en lokaal gecontroleerd: 10 plaatsen, 9 verbindingen, alle vier routes gevonden, alleen de keuken als Kitchen afgeleid en alle zes flessen in de juiste kamer gegrond. `verify.py` controleert ook ankers en relatieve hints in beide richtingen. Geen Webots-proef nodig voor deze oefening.

**Klaar wanneer:** kaart, routes en gegronde objecten samen de Self Check halen. De inventaris verschilt van oefening 04; neem die niet blind over.

## 6. Van kennisgraaf naar een uitvoerbaar symbolisch plan

Bronnen: [voorbeeld 06](examples/06-classical-planning/README.md) · [oefening 06](exercises/06-classical-planning/README.md). Geen Webots nodig.


**Status 29 november 2026:** alle vier taken getest met Fast Downward optimaal: 6/5/geen plan/12 stappen; replays en IRI-controles geslaagd. Voorbeeld uitgevoerd, alle acht vergelijkingsruns voltooid en `ANSWERS.md` ingevuld. Fast Downward installeerde op Windows; fallback niet nodig. Ruff geslaagd.

**Klaar wanneer:** alle vier taken correct afgehandeld worden en de vergelijking ingevuld is. Een geslaagde symbolische replay bewijst nog niet dat alle acties fysiek in Webots uitgevoerd kunnen worden.

## 7. Skills combineren tot meta-acties

Bronnen: [voorbeeld 07](examples/07-planning-with-meta-actions/README.md) · [oefening 07](exercises/07-planning-with-meta-actions/README.md). Geen Webots nodig.


**Status 30 november 2026:** fetch afgeleid (6 preconditions, 11 effects), grasp-twice terecht afgekeurd. Acht gerichte tests en alle acht plannerreplays geslaagd. Optimale flat/macro-lengtes: 6/6 en 12/12. Voorbeeld uitgevoerd, vergelijking en antwoorden bewaard. Fast Downward beschikbaar; geen fallbackblokkade.

**Klaar wanneer:** afleiding, afkeuring van ongeldige combinaties en expanded replays kloppen, en de vergelijking uitgevoerd is.

## 8. Controle vóór het grote project

- [ ] Alle verplichte onderdelen van oefeningen 01–07 en hun Self Checks opnieuw nalopen.

**Audit 30 november 2026:** gebruiker bevestigt de volledige uitvoer van oefening 07; alle acht vergelijkingsrijen kloppen. Algemene testreeks: **521 passed, 4 failed** in 119,31 s.

- `tests/test_envs_mujoco.py::test_backend_passes_the_gymnasium_checker`: reset en step delen een observatieobject; de geïnstalleerde Gymnasium-checker vereist onafhankelijke data. Vóór nieuwe training of hergebruik van deze omgeving onderzoeken; bestaande policies zijn niet opnieuw getraind.
- Drie fouten in `tests/test_worlds.py`: wereld A heeft geen expliciete Tiago-translation/rotation en A/B/C verschillen ook buiten die pose. Eerst de wereldbestanden vergelijken en de gewenste beginstaat vastleggen vóór vergelijkende Webots-proeven. Geen wereld overschreven.
- Geen officiële volgende assignment gevonden: `exercises/` eindigt bij 07, `project/` bevat alleen `.gitkeep` en de naastliggende map `Big_project/` is leeg. De kopie heeft geen `.git`-map, dus `git pull` is hier niet beschikbaar. De officiële projectopdracht/rubric moet nog worden aangeleverd of uit een nieuwe cursuskopie worden gehaald.
- Fysieke integratie is nog onvolledig: `place-base-for`, `reach-to`, `hand-over`, `ik-solve` en `detect` hebben in de catalogus geen gekoppelde implementatie. `go-to`, `navigate-to`, `grasp` en `release` bestaan; fysieke end-to-end-aflevering is nog niet aangetoond. De navigatiepolicy `data/policies/go-to.zip` en eigen placement-/dockingpolicies zijn aanwezig.
- Volgende concrete stap: minimale projectscope bevestigen aan de hand van de officiële opdracht, daarna één navigatietraject als eerste integratiemijlpaal. Eerst de bovenstaande test-/wereldproblemen afhandelen; planning is nog geen fysieke uitvoering.

**Startvoorwaarde voor fase 9:** de oefeningen zijn afgewerkt en geverifieerd, en de scope van het eindproject is vastgelegd. Een ontbrekende meting blijft zichtbaar als open taak.

## 9. Project uitvoeren in kleine werkpakketten

De eerdere globale projectfasen zijn vervangen door de gedetailleerde [project-TODO](TODO-PROJECT.md). Dat is vanaf nu de centrale uitvoeringslijst; oefeningen en hun resultaten blijven hierboven staan.

| Volgorde | Werkpakket | Bewijs voordat we doorgaan |
|---|---|---|
| P1 | Testproblemen en projectbasis | Geen onverklaarde fouten in hergebruikte onderdelen |
| P2 | Wereld, fles, ontvanger en reset | Herhaalbare beginstaat en concrete aflevering |
| P3 | Positie en frames | Gecontroleerde heen-en-terugrit |
| P4 | A*-routeplanning | Kosten kloppen met bestaande uniform-cost planner |
| P5 | Navigatie | Naar tafel en terug zonder handmatige correctie |
| P6 | Obstakels | Uitwijken, omweg of correcte stop |
| P7 | Waarneming | Echte detectie en bruikbare 3D-objectpositie |
| P8 | Basispositionering | Bereikbare werkelijke eindpose |
| P9 | Arm, grijpen en vervoer | Fles blijft vast tijdens lift en korte rit |
| P10 | Aflevering | Fles fysiek op de afgesproken bestemming |
| P11 | Volledige keten | Een commando, daarna dezelfde keten via fetch |
| P12 | Herhaaltests en oplevering | Logs, verslag, demo en presentatie |

**Eerstvolgende taak:** P1. De wereld en cursusinfrastructuur niet blind overschrijven; oplossingen controleren voordat we fysieke integratie starten.

**Scope-update bij de audit van 30 november:** de cursustekst bevestigt inmiddels de fetch-taak. Een aparte rubric is geen blokkade voor bovenstaande scope. Open technische tests en fysieke metingen blijven wel open; nieuwe projecttaken zijn nog niet uitgevoerd.
