# TODO eindproject: de robot haalt een drankje

Herschreven op 23 december 2026, op basis van de mail van de lector en een controle van de code.
De vorige versie staat nog in de git-geschiedenis.

**Doel:** met één commando haalt de robot in Webots een bierfles van het werkblad in de keuken en zet die op de salontafel bij Ann. Gaat er onderweg iets mis, dan herstelt hij dat zelf.

**Regel:** vink iets pas af als je het zelf hebt zien werken. Bewaar bij elke Webots-proef het commando, het log en het resultaat.

## Wat de lector vraagt

Cijfer = 0,6 × integratie + 0,4 × begrip. Dit is een voorbeeldrubriek; een uitgebreidere versie komt nog op de website.

Voor 16 tot 20 op **integratie**:

- [ ] De opdracht loopt van begin tot eind in het appartement in Webots.
- [ ] De robot neemt de fles zelf waar (grounding), maakt zelf een plan en controleert elke stap tijdens de uitvoering.
- [ ] We tonen minstens één herstel wanneer iets niet meer klopt.
- [ ] Elke koppeling tussen twee onderdelen staat op één plaats in de code.

Met een handgeschreven probleembestand of zonder controle tijdens de uitvoering is het maximaal 14 tot 15.

Voor 16 tot 20 op **begrip**, per koppeling:

- [ ] We kunnen zeggen wat er doorgegeven wordt, waarom in die vorm, en welk alternatief we niet kozen.
- [ ] We kunnen bij een fout zeggen welke laag ze veroorzaakt en waarom die laag ze moet herstellen.

Praktisch:

- Verslag: maximaal 10 pagina's, lettergrootte 11.
- Presentatie: ongeveer 20 minuten, plus 10 minuten vragen.
- Deadline: de vrijdag voor het examen. De lector kondigt dit aan op Toledo, met een Excel om een tijdslot te kiezen.

## Stap 0. Voorbereiding

- [x] De nieuwste cursusversie nakijken op KU Leuven GitLab (23 december 2026). De laatste versie is van 16 november en stopt bij week 7. `isfr.execution` is niet gepubliceerd en de map `project/` is leeg. Onze map `isfr/` is gelijk aan die van de docent. We maken de uitvoerder dus zelf.
- [ ] Voor de start van stap 1 nog eens kijken of er iets nieuws staat: `git ls-remote https://gitlab.kuleuven.be/u0129795/isfr2627.git`. Begint de code nog met `7347dd4`, dan is er niets veranderd.
- [ ] De website en Toledo nakijken voor de volledige rubriek, de deadline en het tijdslot.
- [x] `placement-policy.zip` en `docking-policy.zip` bewaren. Kopie in `~/Documents/isfr-policies-backup-2026-12-23/` en in de bibliotheek van dit Claude-project. Git negeert ze nog altijd.
- [ ] Bij het inleveren de twee policies meegeven, anders werkt het project niet op een andere pc.
- [x] Een projectkopie van `isfr_apartment.wbt` maken (`webots/worlds/project_apartment.wbt`), met de robot op `sofa2_place`. In de cursuswereld staat hij 1,3 m van die plaats.

## Stap 1. De hele keten zonder Webots

- [x] Eén instellingenbestand: startplaats, dranken in volgorde van voorkeur, persoon, afleverplaats en geblokkeerde verbindingen.
- [x] Kaart en waarnemingen laden, en het planningsprobleem automatisch laten maken met `isfr.planning`.
- [x] `fetch` uit oefening 07 inladen en uitklappen naar losse stappen.
- [x] Uitvoerder: voorwaarden controleren, skill uitvoeren, en effecten pas na succes opslaan.
- [x] Bij een fout de kennis aanpassen en een nieuw plan maken, met een maximum aantal pogingen.
- [x] Logboek per run in `project/runs/`: stap, resultaat, reden en nieuw plan. Git negeert die map, dus bewaar logs voor het verslag apart.
- [x] Tests met nagebootste skills: alles lukt, doorgang dicht, fles weg, greep mislukt, geen plan mogelijk.

**Klaar als:** één commando de hele opdracht naspeelt en de vijf tests slagen.

**Let op:** start nooit twee programma's met de planner tegelijk vanuit dezelfde map, bijvoorbeeld de tests tijdens een demo. Fast Downward schrijft altijd naar `output.sas` in die map, en dan mislukt soms een plan.

## Stap 2. Rijden in Webots

- [x] Eén verbinding rijden met `go-to` en de aankomst vergelijken met de echte positie: `python -m project.drive sofa2_place corridor_opening`. Vijf van de vijf ritten slagen, 6 tot 9 cm en 1 tot 3° naast het doel.
- [ ] Na het vertrek schuurt de robot nog langs de fauteuil bij `sofa2_place`. Beslissen of dat mag, of een andere startplaats kiezen.
- [x] `sofa2_place` naar `worktop_place` rijden en de afwijking per plaats noteren: `python -m project.drive sofa2_place worktop_place`. Zes ritten na elkaar geslaagd, 75 tot 84 s, 5 tot 9 cm en 8 tot 9° naast het doel.
- [x] De afwijking mag niet optellen: elk doel wordt nu gemeten vanaf de plaats op de kaart, niet vanaf waar de robot stopte. De wielen zelf weken 1 tot 6 cm af, dus bijstellen met de laser is nog niet nodig.
- [x] Twee live vensters: wat de robot denkt, en de echte wereld (`python -m project.view`).
- [x] De uitvoerder uit stap 1 de echte `navigate-to` laten gebruiken: `python -m project.main --webots`. Sinds stap 4 is niets meer nagebootst.
- [x] **Herstel 1:** een doos in de keukendeur (`--fault kitchen`). De robot leert dat de deur dicht is, maakt een nieuw plan en haalt de andere fles.
- [ ] Omweg via `round_table_place` in Webots. De robot kiest hem wel, maar met een doos in de keuken blijft er te weinig plaats over. Zou lukken met een stoel aan de kant in onze kopie van de wereld. In de nagebootste wereld werkt de omweg.
- [ ] Alle wegen naar de keuken dicht: de robot stopt en meldt waarom.

**Klaar als:** heenrit, omweg en nette stop alle drie in een log staan.

## Stap 3. De fles zien

- [x] Een bestaand YOLO-model kiezen en downloaden. `yolo11n.pt` staat in `project/models/`. Git negeert het, dus lever het apart in.
- [x] Het hoofd naar het werkblad richten en de fles herkennen in het camerabeeld.
- [x] Met de dieptecamera de positie van de fles berekenen en vergelijken met de echte positie.
- [x] De waarneming met `ground()` in de kennisgraaf zetten, zonder dubbele flessen.
- [x] **Herstel 2:** de fles weghalen. De robot ziet ze niet, past zijn kennis aan en kiest een andere fles.

**Klaar als:** de fles met een gemeten afwijking in de kennisgraaf staat, en een leeg werkblad geen fles oplevert.

## Stap 4. Pakken en neerzetten

Dit is het moeilijkste deel. Het mag parallel met stap 2 en 3, in een kleine testwereld.

- [x] De grijper een bierfles laten vastnemen die al tussen de vingers staat, en optillen.
- [x] `reach-to`: met de bestaande IK eerst naar een punt voor de fles, daarna recht naar de fles.
- [x] Controleren dat de arm onderweg niets raakt.
- [x] `place-base-for`: kiest een afstand waarop de arm volgens het model past.
- [ ] Die keuze vergelijken met onze placement-policy en met `sample_placement`. Dat is nog niet gedaan.
- [x] Na het grijpen controleren dat de fles echt meekomt.
- [x] Een stuk rijden met de fles vast. `go-to` vouwt de arm altijd eerst in, en met een fles draait de pols 1,2 rad extra zodat ze niet tegen de romp stoot.
- [x] `hand-over`: de fles op de salontafel zetten, loslaten en controleren dat ze blijft staan.

**Klaar als:** pakken, rijden en neerzetten elk drie keer na elkaar lukken. Dat klopt voor de laatste drie volledige ritten (gewoon, keukendeur dicht, gewoon).

## Stap 5. Alles samen

- [x] De volledige opdracht met één commando, zonder ingrijpen.
- [x] Dezelfde opdracht met herstel 1.
- [x] Dezelfde opdracht met herstel 2, als stap 3 klaar is.
- [x] Elke demo drie keer uitvoeren en noteren wat lukt en wat niet. 12 van 12 met de laatste code, zie `project/UITLEG.md` stuk 9 (ook de mislukte ritten van ervoor).
- [x] Een video opnemen van een goede run, als reserve voor de presentatie. Staat in `project/runs/video/` (niet in git, dus zelf ergens bewaren).
- [ ] README met installatie en het democommando. Iemand anders uit de groep test die op een schone kopie.

## Stap 6. Verslag en presentatie

- [ ] Na elke stap meteen een halve pagina schrijven: wat, waarom, en welk alternatief niet.
- [ ] Het schema met de vijf koppelingen en een echt voorbeeld van een fout, van oorzaak tot herstel.
- [ ] De metingen, ook de mislukte.
- [ ] Verslag afwerken en controleren op 10 pagina's, lettergrootte 11.
- [ ] Presentatie van 20 minuten, met demo of video.
- [ ] Elkaar vragen stellen: iedereen moet elke koppeling kunnen uitleggen.

## Bewust niet

- **Eigen A\*-routezoeker over de kaart.** Niet gevraagd. (Sinds stap 5 zoekt de robot wel met A\* langs meubels, over wat hij op dat moment ziet.) De docent levert al een routezoeker die altijd de kortste weg vindt. Op deze kaart hebben 19 van de 22 verbindingen zelfs geen alternatief.
- **Nieuwe policies trainen**, tenzij een meting toont dat het nodig is.
- **Spraak, gezichtsherkenning, een onbekende startplaats of meerdere bestellingen.** Pas na stap 5, als er tijd over is.
- **De waterfles.** Die is 8,8 cm breed. De grijper is een type van 8,5 cm.
- **De ene test die nog faalt** (`test_backend_passes_the_gymnasium_checker`). Die gaat over de trainingsomgeving, niet over het uitvoeren van een opdracht. De andere 524 tests slagen.
