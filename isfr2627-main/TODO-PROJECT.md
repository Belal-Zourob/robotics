# Project: een drankje ophalen in het bestaande appartement

Scope afgesproken op 1 december 2026: hetzelfde appartement/floorplan, eerst één drankje en één vaste ontvanger. Obstakels ontwijken en verdergaan; bij een afgesloten doorgang een omweg zoeken. Als geen route bestaat, begrensd stoppen met een duidelijke reden.

De aangeleverde cursustekst bevestigt de fetch-taak, code, kort verslag en presentatie. Integratie en inzicht worden beoordeeld. De stappen hieronder zijn onze aanpak, geen officiële rubric of voorafgaande garantie. Een vinkje betekent: uitgevoerd én gecontroleerd. Bewaar per proef het commando, de beginstaat, het resultaat en relevante logs.

## P1. Projectbasis herstellen

- [ ] De vier fouten uit de algemene testreeks afzonderlijk reproduceren: één Gymnasium-observatietest en drie wereldtests.
- [ ] Voor het gedeelde observatieobject de oorzaak en passende oplossing bepalen; bijvoorbeeld een projectadapter of aantoonbaar compatibele afhankelijkheden. Geen tests uitschakelen om groen te krijgen.
- [ ] Wereld A/B/C vergelijken en lokale wijzigingen eerst back-uppen; de gewenste startpose vastleggen voordat bestanden worden aangepast.
- [ ] Betrokken tests opnieuw draaien; eventuele cursusfouten en gevolgen documenteren. De cursusinfrastructuur niet stilzwijgend aanpassen.
- [ ] Eigen implementatie onder `project/` zetten; opgeloste oefeningen als referentie behouden en Git-versiebeheer voor de eigen code voorzien.

**Controle:** geen onverklaarde fouten in de hergebruikte onderdelen. Geen lange retraining starten voor alleen een checkerprobleem.

## P2. Eén wereld, beginstaat en afleverdoel

- [ ] `webots/worlds/isfr_apartment.wbt`, het bijbehorende floorplan, `data/apartment/map.ttl` en de inventaris onderling controleren.
- [ ] De volledige bestaande appartementkaart als projectbasis nemen; de kleine kaart uit oefening 05 blijft referentie. Geen verschillende oefeninventarissen mengen en geen nieuw floorplan bouwen.
- [ ] Eén fles op één tafel/werkblad kiezen; physics, massa en botsingsgeometrie controleren zodat die echt grijpbaar is.
- [ ] Eén bekende robotstartplaats en één vaste ontvangerplaats vastleggen.
- [ ] Aflevering concreet definiëren: gecontroleerd aanbieden/loslaten of neerzetten op een afgesproken aflevervlak bij de persoon. Bewijs van succes kiezen vóór de implementatie.
- [ ] Een resetprocedure vastleggen voor robot, fles, obstakels en beliefs.
- [ ] Eén configuratie maken voor kaart, policies, start/doel, toleranties, time-outs en retrylimieten.
- [ ] Een projectstartcheck maken voor configuratie, bridge en sensoren, zonder ongevraagde beweging of training.
- [ ] Per run een log schrijven met instellingen, acties, waarnemingen, succes/falen en reden.

**Controle:** twee resets geven dezelfde beginstaat. Eén commando controleert de verbinding en schrijft een log.

## P3. Positie en referentiekaders

- [ ] De bekende beginplaats koppelen aan de werkelijke robotpose; automatische lokalisatie vanaf een onbekende start is voorlopig niet vereist.
- [ ] Wereld-, plaats-, robot-, camera- en armframes vastleggen, inclusief eenheden en rotatierichting.
- [ ] Relatieve edge-hints en odometrie op één korte rit controleren; scene-tree-poses als meetreferentie onderscheiden van robotwaarnemingen.
- [ ] Criteria voor aankomst kiezen: afstand, richting en waar beschikbaar een herkenbaar anker.
- [ ] Bij te grote positieonzekerheid stoppen of opnieuw lokaliseren; de geplande plaats niet automatisch als bereikt registreren.

**Controle:** heen-en-terugrit met geschatte pose, gemeten fout en correcte actuele kaartplaats in het log.

## P4. A* voor routes

Er bestaat al routeplanning: `isfr/knowledge/topology.py::route` gebruikt uniform-cost search, vergelijkbaar met Dijkstra. De A* uit oefening 06 plant symbolische acties, geen rijroute. De bestaande routeplanner blijft onze referentie; de nieuwe A* moet daadwerkelijk door de projectnavigatie worden gebruikt.

- [ ] Routes, kosten en onderzochte nodes van de bestaande planner vastleggen.
- [ ] A* in eigen projectcode implementeren op dezelfde plaatsen, verbindingen, afstandskosten en blokkades.
- [ ] Een geldige heuristiek kiezen en uitleggen. Mogelijkheid: vooraf berekende kortste afstanden naar het doel in de kaart zonder tijdelijke blokkades. Die blijven ondergrenzen wanneer alleen verbindingen worden geblokkeerd; bij veranderde kaart/kosten opnieuw berekenen.
- [ ] Niet zomaar Euclidische afstand gebruiken op ongecontroleerde samengestelde relatieve poses. `h=0` is een correcte referentie, maar biedt geen heuristisch voordeel.
- [ ] Start=doel, gewone route, omweg, volledige afsluiting en vrijmaken van een blokkade testen.
- [ ] Routekosten vergelijken met uniform-cost search; gelijkwaardige routes mogen verschillen. Voorbewerkingstijd en zoektijd apart rapporteren.
- [ ] A* aansluiten op de uitvoerende navigatie én op herplanning; gekozen route in het log tonen.

**Controle:** dezelfde minimale routekosten als de referentie, geldige edges en correct “geen route” bij afsluiting. Een los A*-demo-script volstaat niet.

## P5. Eerst rijden zonder extra obstakels

- [ ] Eén korte edge rijden met de bestaande `go-to`-policy en aankomst controleren.
- [ ] Een route van meerdere edges rijden met gecontroleerde overgangen tussen kaartplaatsen.
- [ ] Een bocht en een deuropening afzonderlijk testen.
- [ ] Van de startplaats naar de gekozen tafel en terug rijden, nog zonder grijpen.
- [ ] Time-out, verloren verbinding en ongeldige sensormeting afhandelen door te stoppen met een foutreden.

**Controle:** heen en terug zonder handmatige correcties of botsingen; de kaartplaats volgt de daadwerkelijke uitvoering.

## P6. Uitwijken en verdergaan

`go-to` bevat al lokale obstakelafhandeling. `navigate-to` kan een edge blokkeren en een alternatief zoeken. Eerst testen wat werkt; alleen ontbrekende integratie toevoegen.

- [ ] Een klein obstakel met vrije passage naast het traject plaatsen.
- [ ] Lidar/depth, robotbreedte en marge gebruiken om vrije passage te beoordelen.
- [ ] Controleren dat lokale besturing om het obstakel rijdt en naar het oorspronkelijke doel verdergaat.
- [ ] Een deuropening volledig blokkeren en kort vertragen onderscheiden van vastlopen; een begrensde detectietijd vastleggen.
- [ ] Een bevestigde geblokkeerde edge markeren en met A* een alternatief zoeken vanuit een betrouwbaar bekende plaats.
- [ ] Terugrijden naar de vorige plaats alleen uitvoeren als dat traject vrij is; niet blind achteruitrijden bij onzekerheid.
- [ ] Een begrensde wacht-/retrystrategie voor tijdelijke obstakels maken; oscilleren en herhaald dezelfde mislukte route kiezen voorkomen.
- [ ] Bij volledig afgesloten routes correct stoppen. Na vrijmaken alleen hervatten met bijgewerkte waarneming/blokkadestatus.

**Controle:** klein obstakel → uitwijken; dichte doorgang → omweg; geen alternatief → nette stop. Geen valse aankomst.

## P7. De fles echt waarnemen

- [ ] Hoofd/camera naar de gekozen tafel laten kijken; de fles moet werkelijk in beeld zijn.
- [ ] Een bestaand objectdetectiemodel aansluiten; geen eigen detectortraining voorzien.
- [ ] Detecties filteren op klasse, confidence en bruikbare afstand; thresholds via opgeslagen beelden controleren.
- [ ] Diepte of een andere gedocumenteerde meetmethode gebruiken voor de 3D-objectpositie; een bounding box alleen is onvoldoende.
- [ ] Camera-offsets, hoofdstand en torsohoogte meenemen in de transformatie naar robot-/plaatsframe.
- [ ] Dezelfde fles over meerdere frames herkennen zonder telkens een nieuw object in de kennisgraaf aan te maken.
- [ ] Flesinhoud apart vastleggen: visueel `Bottle` is niet automatisch bier of water.
- [ ] Eén CLI-/tekstopdracht aan drankje en ontvanger koppelen; spraak en gezichtsherkenning zijn niet nodig voor de eerste versie.
- [ ] Bij geen detectie een beperkt aantal extra kijkposes proberen; daarna stoppen zonder op een verzonnen positie te grijpen.
- [ ] Vooraf geladen oefenbeliefs onderscheiden van actuele waarnemingen en verouderde beliefs bijwerken.

**Controle:** detectie-overlay en gemeten 3D-afwijking bewaren; juiste object/plaats in de kennisgraaf. Een lege tafel geeft geen succesvolle detectie.

## P8. Basis positioneren

De catalogus bevat nog geen gekoppelde implementatie voor `place-base-for`, `reach-to`, `hand-over`, `ik-solve` en `detect`. Bestaande IK-, detectie- en policybouwstenen hergebruiken waar mogelijk; geen nieuwe lange training zonder aantoonbare noodzaak.

- [ ] Placement- en dockingpolicy met waargenomen object-/tafelgeometrie aansluiten op een projectspecifieke `place-base-for`-skill.
- [ ] Observatievorm en referentiekaders controleren vóór de policy wordt aangeroepen.
- [ ] Bereikbaarheid en obstakelmarge opnieuw controleren op de werkelijk bereikte pose.
- [ ] Bij onbereikbaarheid begrensd opnieuw positioneren of falen; de arm niet blind laten doorgaan.

**Controle:** meerdere gecontroleerde starts bij dezelfde tafel leveren een bereikbare pose of een correcte foutmelding op. Een klein IK-residu is nog geen succesvolle greep.

## P9. Reiken, grijpen en vervoeren

- [ ] De beschikbare IK-solver aansluiten op het waargenomen grijpdoel en een geschikte grijporiëntatie.
- [ ] Joint limits, tafel, robotlichaam en obstakels meenemen voor het hele armtraject; een vrij eindpunt alleen is onvoldoende.
- [ ] Eerst een pre-grasp-pose bereiken met geopende grijper, daarna de laatste gecontroleerde nadering uitvoeren.
- [ ] Werkelijke jointstanden en afstand tot het doel monitoren; time-out of contactprobleem als falen melden.
- [ ] Bestaande grasp-skill aansluiten; grijperstand/contact als eerste indicatie controleren.
- [ ] Een lift-test uitvoeren: de fles moet daadwerkelijk met de grijper meegaan. Stilgevallen vingers alleen bewijzen geen vastgehouden fles.
- [ ] `holding` pas toevoegen na bevestiging en `object-at` bij de bron na oppakken verwijderen.
- [ ] Een draaghouding kiezen die de fles behoudt en past bij de gebruikte navigatiemarge.
- [ ] Controleren of de automatische tuck-beweging van `go-to` geschikt is met een fles; zo nodig een projectadapter voor draagmodus maken.
- [ ] Een korte rit met fles uitvoeren; objectverlies detecteren, stoppen en beliefs corrigeren.

**Controle:** fysieke greep, lift en korte rit zonder objectverlies. Lege greep of gevallen fles geeft geen valse successtatus.

## P10. Werkelijk afleveren

- [ ] Met de fles naar de vaste ontvangerplaats rijden en werkelijke aankomst controleren.
- [ ] De in P2 gekozen afleverbeweging implementeren met gecontroleerd uitstrekken/neerzetten en grijper openen.
- [ ] Bevestigen dat de fles bij de ontvanger/afleverplek terechtkwam en niet nog vastzit of op de vloer ligt.
- [ ] `has` of het passende afleverpredicaat alleen na die bevestiging toevoegen; `holding` en gripperstatus actualiseren.

**Controle:** fysiek waarneembare aflevering; alleen `release` aanroepen telt niet als bewijs.

## P11. Eén volledige opdracht, eerst losse skills en daarna fetch

- [ ] Registry en kennisgraaf in het projectstartpunt laden; ontbrekende implementaties bij opstarten melden.
- [ ] Met echte beginbeliefs een primitief plan maken en elke stap met juiste IRIs/argumenten uitvoeren.
- [ ] Vóór elke stap preconditions controleren; na afloop alleen bevestigde effects verwerken.
- [ ] Bij mislukking stoppen, actuele toestand bewaren en indien zinvol begrensd herplannen; geen oude succeseffects overnemen.
- [ ] Eén complete levering zonder handmatige tussencommando's uitvoeren.
- [ ] Daarna dezelfde opdracht met `fetch` plannen, uitklappen en via dezelfde uitvoerder laten uitvoeren.
- [ ] Tijdens de levering een obstakel toevoegen en controleren dat uitwijken/herrouteren de opdracht correct voortzet.

**Controle:** één startcommando leidt tot echte aflevering of een duidelijke correcte foutstatus. Primitive-plan en fetch gebruiken dezelfde gecontroleerde skills.

### Cleanup wanneer hergebruik concreet wordt

- [ ] Alleen werkelijk gedeelde functies uit oefen-CLI's losmaken; importeren start geen training of beweging.
- [ ] Eén afspraak voor IRIs, frames, eenheden, skillresultaten en configuratie gebruiken.
- [ ] Dubbele projectcode en tijdelijke debugprints opruimen; meetlogs behouden.
- [ ] Betrokken tests na refactors herhalen; geen volledige retraining bij alleen een codeverplaatsing.

## P12. Demonstraties en oplevering

- [ ] Normale levering vanaf de vaste beginstaat testen.
- [ ] Levering vanaf een tweede bekende startplaats in hetzelfde appartement testen.
- [ ] Klein obstakel onderweg: uitwijken en levering afmaken.
- [ ] Afgesloten doorgang met alternatief: A* kiest een omweg en levering wordt afgemaakt.
- [ ] Alle routes afgesloten: begrensd stoppen met de juiste reden.
- [ ] Fles afwezig: geen verzonnen detectie of levering.
- [ ] Lege greep of objectverlies: beliefs corrigeren en niet vals afleveren.
- [ ] Ieder kernscenario driemaal vanaf reset uitvoeren als interne controle, geen officiële slaagdrempel. Per run fysiek succes, duur, botsingen, herplanningen en faalreden bewaren.
- [ ] Bij mislukking de oorzaak onderzoeken en de betrokken proef opnieuw uitvoeren; een eenmalig succes niet als algemene betrouwbaarheid presenteren.
- [ ] Kort architectuuroverzicht schrijven: sensoren → detectie → kennis → symbolisch plan → route → skills → terugkoppeling.
- [ ] A*, lokale obstakelvermijding en symbolische planning apart uitleggen; aantonen waar ze in de uitvoering worden gebruikt.
- [ ] Geleerde versus klassieke/gegeven onderdelen en aannames over startpositie, inhoud en ontvanger toelichten.
- [ ] Echte resultaten en beperkingen in het korte verslag opnemen; gewone levering en uitwijk-/omwegscenario voor de presentatie voorbereiden.
- [ ] README met installatie, wereld, start/reset, policybestanden en één democommando afwerken.
- [ ] Ruff en relevante tests draaien; algemene testreeks uitvoeren en resterende afwijkingen verklaren.
- [ ] Vanaf een verse start alleen de README volgen, de demo uitvoeren en de definitieve code/configuratie/modellen bewaren.

**Einddoel:** één reproduceerbare fetch-robot in hetzelfde appartement die een drankje werkelijk aflevert, bij obstakels uitwijkt of herrouteert, en bij onmogelijke uitvoering eerlijk stopt.

**Optioneel na de eerste complete keten:** meerdere drankjes/personen, uitgebreidere voorkeuren, spraak, onbekende startpositie of andere werelden. Deze uitbreidingen blokkeren de eerste versie niet.
