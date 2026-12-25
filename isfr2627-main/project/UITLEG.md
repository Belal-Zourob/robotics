# Uitleg per stuk

Voor het verslag en de mondelinge vragen. Per stuk: wat het doet, wat erdoor gaat, waarom zo, en wat we niet kozen.

## Stuk 1. Van opdracht naar plan

**Wat het doet.** De robot krijgt een opdracht in `task.json`, kijkt wat hij al weet, en maakt zelf een plan van zes stappen. Er rijdt nog niets.

| Bestand | Taak |
|---|---|
| `task.json` | De opdracht: start, dranken in volgorde van voorkeur, persoon, afleverplaats, dichte doorgangen |
| `knowledge.py` | Laadt de kaart en wat de robot gezien heeft, en controleert de opdracht op typfouten |
| `planning.py` | De enige plaats waar kennis een plan wordt |
| `main.py` | Toont het plan |

De kaart, de planner en de routezoeker komen van de docent. Wij schreven de verbinding ertussen.

### Koppeling: kennisgraaf naar planner

- **Wat gaat erdoor?** Feiten die waar of niet waar zijn, zoals "de fles is op `worktop_place`" en "`worktop_place` is bereikbaar".
- **Waarom zo?** De planner zoekt een volgorde van acties. Daarvoor moet hij weten óf hij ergens kan komen, niet hoeveel meter dat is. De route zelf zoekt `navigate-to` later.
- **Wat kozen we niet?** Zelf een probleembestand schrijven. Dat klopt niet meer zodra er iets verandert, en de rubriek geeft daarvoor maximaal 14 tot 15.

### Koppeling: planner naar uitvoerder

- **Wat gaat erdoor?** Een lijst stappen. Elke stap is de naam van een skill met zijn argumenten, bijvoorbeeld `grasp` met de fles en de plaats.
- **Waarom zo?** Zo kan de uitvoerder elke stap apart controleren. De namen verwijzen naar dezelfde dingen als in de kennisgraaf, dus er is geen vertaling nodig.
- **Wat kozen we niet?** Eén vast script "rijd, pak, rijd, zet neer". Dan is er niets om te controleren of opnieuw te plannen.

### Keuze: dranken in volgorde van voorkeur

We vroegen de planner eerst om "een fles" zonder te zeggen welke. Hij koos een fles die al op de salontafel stond, de plaats waar ze naartoe moest. Dat plan is maar vijf stappen, dus voor de planner het beste: hij telt stappen en weet niet dat Ann daar niets aan heeft. Daarom geven wij de volgorde. Is de eerste fles weg of onbereikbaar, dan neemt hij de volgende.

### Keuze: de optimale zoekmachine

In oefening 07 gaf de gewone `fast-downward` 7 stappen waar 6 genoeg zijn. We gebruiken `fast-downward-opt`, die altijd het kortste plan geeft.

### Mogelijke vragen

1. **Wat gaat er van kennis naar planner?** Alleen feiten: waar de fles staat en welke plaatsen bereikbaar zijn. Geen coördinaten of meters.
2. **Waarom geen afstanden?** De planner beslist wat er gebeurt, de routezoeker hoe je er komt. Nadeel: het plan met de minste stappen is niet altijd de kortste rit.
3. **De planner koos een fles die al bij Ann stond. Was de planner fout?** Nee. Het plan was juist voor de vraag die hij kreeg. De opdracht was te vaag, dus we herstelden de opdracht.
4. **Er komt geen plan uit. Waar zoek je?** Eerst bij de feiten: is de fles bekend, is de weg open? Pas daarna bij de acties.
5. **Waar komen de flessen vandaan?** Nu uit `beliefs.ttl` van de docent. Dat zijn nagebootste waarnemingen. Later komt de camera in de plaats.

## Stuk 2. De uitvoerder

**Wat het doet.** De uitvoerder voert het plan stap voor stap uit. Gaat er iets mis, dan past hij aan wat de robot gelooft en laat hij een nieuw plan maken. Het rijden is de echte `navigate-to` van de docent op een nagebootste robot. De andere skills doen alsof.

| Bestand | Taak |
|---|---|
| `state.py` | Wat de robot nu gelooft: waar hij staat, wat hij vasthoudt, wat hij gezien heeft |
| `execution.py` | Controleren, uitvoeren, onthouden en herstellen |
| `simulation.py` | De nagebootste wereld, met fouten die we zelf kiezen |
| `test_execution.py` | Twaalf tests, waarvan de meeste met een fout |

Elke stap gaat zo:

1. Kloppen de voorwaarden nog? Zo niet: nieuw plan.
2. Voer de skill uit.
3. Gelukt: bewaar de effecten. Mislukt: pas de kennis aan en maak een nieuw plan.

### Koppeling: uitvoerder naar skill

- **Wat gaat erdoor?** Heen: één stap uit het plan. Terug: gelukt of mislukt, met een reden. `navigate-to` zegt ook waar de robot staat.
- **Waarom zo?** De uitvoerder hoeft niet te weten hoe een skill werkt. Daarom kunnen we de nagebootste skills later vervangen door echte zonder de uitvoerder te veranderen. Eén functie, `make_skill`, maakt van een stap een skill.
- **Wat kozen we niet?** Alleen "gelukt" of "mislukt" zonder reden. Een verdwenen fles en een mislukte greep vragen een ander herstel.

### Koppeling: resultaat naar kennis

- **Wat gaat erdoor?** Na succes: de effecten uit de catalogus van de docent. Na een fout: alleen wat we uit die fout leren.
- **Waarom zo?** Een plan is een verwachting. De robot mag pas geloven dat hij de fles heeft als het grijpen gelukt is.
- **Wat kozen we niet?** Alle effecten vooraf invullen. Na een mislukte greep zou de robot dan met een lege grijper naar Ann rijden.

### Fouten: waar ontstaan ze en wie herstelt ze?

| Fout | Wie merkt het | Wie herstelt | Waarom die laag |
|---|---|---|---|
| Eén doorgang in de keuken is dicht | `navigate-to` | `navigate-to` rijdt om | Het doel blijft haalbaar. Het plan klopt nog |
| De hele keuken is dicht | `navigate-to`: "no route" | De planner kiest een andere fles | De routezoeker kan het doel niet veranderen |
| De fles is weg | `place-base-for`: "object not seen" | Uitvoerder haalt ze uit de kennis, planner kiest een andere | De kennis was fout. Opnieuw proberen helpt niet |
| De greep mislukt | `grasp` | Uitvoerder vergeet de positie, planner laat de basis opnieuw zetten | De fles staat er nog, maar de positie was misschien slecht |
| De greep mislukt twee keer | Uitvoerder telt mee | De planner kiest een andere fles | Blijven proberen heeft geen zin |
| Niets lukt nog | Planner vindt geen plan | De uitvoerder stopt en zegt waarom | Er is niets meer om te herstellen |

**De regel erachter:** de laagste laag die het doel nog kan halen, herstelt. Lukt het daar niet, dan gaat de fout één laag hoger.

### Keuze: nieuw plan in plaats van het oude oplappen

Na een fout maken we altijd een nieuw plan vanaf de huidige toestand. Dat is dezelfde functie als voor het eerste plan, dus er is geen aparte code per fout. Het plan maken kost weinig tijd tegenover het rijden.

### Mogelijke vragen

1. **Waarom maakt een dichte doorgang soms wel en soms geen nieuw plan?** Met een omweg klopt het plan nog: de robot komt gewoon aan. Zonder omweg is het doel zelf onbereikbaar, en alleen de planner kan een ander doel kiezen.
2. **Wat is het verschil tussen een fles die weg is en een fles die je niet kunt pakken?** De eerste halen we uit de kennis, want ze staat er niet. De tweede blijft in de kennis, want ze staat er wel. We proberen ze alleen niet meer.
3. **Waarom controleer je de voorwaarden opnieuw? De planner deed dat toch al?** De wereld kan intussen veranderd zijn. Voorbeeld uit onze test: tijdens het grijpen gaat de terugweg dicht. De robot begint dan niet aan de rit.
4. **Wat als de robot een fles vasthoudt en er iets misgaat?** Dan plannen we alleen nog met die fles. Een plan voor een andere fles zou beginnen met loslaten, en dan valt ze.
5. **Kan de robot eindeloos blijven proberen?** Nee. Na twee fouten met dezelfde fles kiest hij een andere, en na acht plannen stopt hij.
6. **Hoe weet je dat de toestand klopt?** Een test vergelijkt onze eindtoestand met die van de docent (`replay`). Ze zijn gelijk.
7. **Wat kan dit nog niet?** Merken dat een fles onderweg uit de grijper valt. Daarvoor moeten we de echte grijper uitlezen.

## Stuk 3. `fetch` als één grote actie

**Wat het doet.** De planner kan nu kiezen uit de losse skills en uit `fetch`, die zes stappen bundelt: rijden, basis zetten, reiken, grijpen, rijden, afgeven. Kiest hij `fetch`, dan klappen we die uit voordat de uitvoerder begint.

| Bestand | Taak |
|---|---|
| `meta_actions.py` | Laadt `fetch` uit oefening 07 |
| `planning.py` | Geeft `fetch` mee aan de planner en klapt het plan uit |

### Binnen de koppeling planner naar uitvoerder

- **Wat gaat erdoor?** Nog altijd een lijst losse skills. De uitvoerder weet niet dat `fetch` bestaat.
- **Waarom zo?** Tussen twee stappen kan iets misgaan. Alleen met losse stappen kan de uitvoerder daar controleren en herstellen.
- **Wat kozen we niet?** `fetch` als één blok uitvoeren. Als de greep dan mislukt, weet je niet hoe ver de robot was, en moet hij alles opnieuw doen.

### Keuze: voorwaarden en effecten afleiden

In de kennisgraaf staan alleen de parameters en de zes stappen van `fetch`. Wat `fetch` nodig heeft en verandert, berekent onze code uit oefening 07 uit die stappen. Met de hand opschrijven kan ook, maar dan klopt het niet meer zodra iemand een skill aanpast.

### Wat levert het op?

Gemeten met onze opdracht en `fast-downward-opt`, mediaan van vijf keer:

| Planner krijgt | Acties in het plan | Onderzochte toestanden | Tijd |
|---|---|---|---|
| Alleen losse skills | 6 | 9 | 0,16 s |
| Ook `fetch` | 1 | 3 | 0,17 s |

De planner zoekt dus minder, maar is niet sneller. Bij zo'n kleine opdracht gaat de meeste tijd niet naar het zoeken.

### Mogelijke vragen

1. **Waarom gebruik je `fetch` als het niet sneller is?** Het toont dat de planner op twee niveaus kan denken, en hij onderzoekt minder toestanden. Voor één fles is de winst klein, en dat zeggen we eerlijk.
2. **Wat gebeurt er als `fetch` halverwege mislukt?** De planner maakt een nieuw plan vanaf dat punt. `fetch` past dan niet meer, want de robot staat al bij de fles. Hij kiest de losse stappen die nog nodig zijn.
3. **Waarom blijven de losse skills beschikbaar?** Voor precies dat herstel. Met alleen `fetch` kon de robot nooit halverwege verder.
4. **Welke laag is schuldig als `fetch` een verkeerd effect heeft?** De afleiding of de catalogus, niet de planner. De planner gelooft wat er in de actie staat. De uitvoerder merkt het, omdat hij de voorwaarden van elke losse stap controleert.

## Stuk 4. Eerste rit in Webots

**Wat het doet.** De echte robot rijdt in Webots van `sofa2_place` naar `corridor_opening`. Daarna vergelijken we waar hij denkt te staan met waar hij echt staat.

| Bestand | Taak |
|---|---|
| `webots/worlds/project_apartment.wbt` | Kopie van de cursuswereld, met de robot op `sofa2_place` en een meter erbij |
| `webots/controllers/project_referee/` | De meter: schrijft de echte positie en botsingen naar `runs/truth.csv` |
| `webots.py` | Maakt de echte skills, met onze reparatie rond `go-to` |
| `drive.py` | Rijdt één route en drukt de afwijking af |

### Koppeling: uitvoerder naar echte robot

- **Wat gaat erdoor?** Een stap erin, een skill eruit die kan starten, stoppen en zijn resultaat melden.
- **Waarom zo?** `simulation.py` en `webots.py` hebben dezelfde vorm. De uitvoerder merkt geen verschil, dus de tests zonder Webots zeggen ook iets over de echte robot.
- **Wat kozen we niet?** Een aparte uitvoerder voor Webots. Dan testen we iets anders dan wat we tonen.

### De meter is geen sensor

Alleen `drive.py` leest de echte positie, om achteraf te meten. De robot zelf gebruikt zijn wielen, laser en camera. Anders zou hij valsspelen, want een echte robot krijgt die positie ook niet.

### De fout die we vonden

1. De robot liep bij de start vast en meldde "lost".
2. Bij zijn eerste draai schuift hij 16 tot 26 cm vooruit, tot zijn zwenkwieltjes gedraaid zijn. Dat gebeurt ook op een vrije plek.
3. Bij `sofa2_place` is naast de bank maar ongeveer 16 cm vrij. De laser kijkt onder de bank door en ziet dat niet.

**Reparatie.** Staat de robot volgens de kennisgraaf bij een meubel (`isfr:approach`), dan rijdt hij eerst 40 cm achteruit.

| Achteruit | Aangekomen |
|---|---|
| 0 cm | vastgelopen, 2 van 2 |
| 20 cm | vastgelopen, 1 van 1 |
| 30 cm | vastgelopen, 2 van 2 |
| 40 cm | 5 van 5, 6 tot 9 cm en 1 tot 3° naast het doel |
| 50 cm | 2 van 2, 6 cm en 3° naast het doel |

**Tweede reparatie (in stuk 5 vervangen door achteruit en opnieuw proberen).** Meldt `go-to` "did not settle", dan mikt hij één keer opnieuw. De weg is dan niet versperd. Zonder deze stap zou `navigate-to` een goede weg als geblokkeerd opslaan, en 19 van de 22 verbindingen hebben geen omweg.

**Wat nog niet goed is.** De robot raakt na het vertrek nog 1 tot 3 keer iets aan, waarschijnlijk de fauteuil: die staat daar op 25 tot 30 cm en zijn ingeklapte arm steekt 29 cm uit. Hij komt wel aan.

### Mogelijke vragen

1. **Waarom herstelt de rijlaag dit, en niet de planner?** De planner kent alleen plaatsen en wegen. Die kan niets doen aan 16 cm ruimte. De laagste laag die het doel nog kan halen, herstelt.
2. **Waarom pasten jullie `go-to` van de cursus niet aan?** We bouwen eromheen. Zo blijft de cursuscode gelijk en staat onze keuze op één plaats.
3. **Hoe weet de robot dat hij bij een meubel staat?** Uit de kennisgraaf. Er staat geen lijst met plaatsen in de code.
4. **Is blind achteruitrijden niet gevaarlijk?** De laser kijkt niet naar achteren, dus het is een risico. We houden het kort en traag, en normaal kwam de robot net van daar.
5. **Hoe nauwkeurig is hij?** 6 tot 9 cm per verbinding. `go-to` stopt zodra hij binnen 10 cm en 10° is. Over zes verbindingen kan dat optellen, en dat meten we in de volgende stap.

## Stuk 5. De hele rit naar het aanrecht

**Wat het doet.** De robot rijdt van `sofa2_place` naar `worktop_place`, door de gang en de keukendeur. Zes ritten na elkaar slaagden.

| Rit | Tijd | Naast het doel |
|---|---|---|
| 1 | 83 s | 4,8 cm en 8,3° |
| 2 | 84 s | 6,7 cm en 8,6° |
| 3 | 77 s | 8,8 cm en 9,0° |
| 4 | 83 s | 5,1 cm en 8,1° |
| 5 | 75 s | 4,7 cm en 8,2° |
| 6 | 81 s | 5,0 cm en 7,6° |

De grens van `go-to` is 10 cm en 10°. We zitten daar dus onder, maar bij de hoek zonder veel marge.

### De fouten die we vonden, en wie ze herstelt

Met de code van stuk 4 mislukte de rit bij de salontafel. Alles hieronder staat in `webots.py`.

| Fout | Oorzaak | Herstel |
|---|---|---|
| Fouten tellen op | Elk doel werd gemeten vanaf waar de robot stopte. 10° ernaast is na 3,7 m al 65 cm | We onthouden waar de plaats zelf ligt en meten het volgende doel daarvandaan (`_aim`) |
| Vast naast de salontafel | `go-to` kiest de boog die het dichtst bij het doel eindigt. Het doel lag achter de tafelhoek, dus hij stuurde de tafel in | Rechtstreeks van opening naar opening rijden, zonder te stoppen bij meubels onderweg |
| Vast tegen de deurpost | Hij kwam schuin aan. In een deur van 1 m is aan elke kant maar 23 cm over | Eerst recht voor de deur gaan staan, dan rechtdoor. De laser is de rem |
| Schommelen vlak voor het doel | Het geleerde beleid haalt 10 cm en 10° daar vaak net niet, en het shield staat er al uit | In de laatste halve meter rijdt een gewone regelaar: draaien, rijden, draaien |
| Eén hapering beëindigt de rit | "Edge blocked" sluit een weg, en 19 van de 22 hebben geen omweg | Drie pogingen, telkens na 40 cm achteruit |

Mislukt de rechte weg, dan rijdt hij plaats per plaats. Pas als ook dat mislukt, noemt hij de verbinding geblokkeerd en zoekt hij een omweg. Dat is getest zonder Webots; met een echte doos nog niet.

### Koppeling: kaart naar rijden

- **Wat gaat erdoor?** De verbindingen van de route met hun hints, en wat elke plaats is: een deur (`isfr:width`) of een plek bij een meubel (`isfr:approach`).
- **Waarom zo?** De kaart zegt wat een plaats is, de rijlaag beslist hoe je er dan rijdt. Er staat geen plaatsnaam in de code.
- **Wat kozen we niet?** Een grid map met een padplanner. Die lost de tafelhoek ook op, maar vraagt een tweede kaart die moet kloppen met de kennisgraaf.

### De twee vensters

`python -m project.view` opent ze. Ze volgen elke rit van `project.drive`.

- **Links, wat de robot denkt:** plaatsen, verbindingen, geschatte positie, route (groen), het punt waar hij nu heen rijdt (kruis) en geblokkeerde wegen (rood).
- **Rechts, de echte wereld:** muren, meubels en de echte positie. De robot wordt rood als hij iets raakt. De maten van de meubels komen uit de Webots-modellen, die in de keuken zijn geschat.
- **Koppeling:** twee bestanden. De robot schrijft `runs/belief.json`, de meter schrijft `runs/truth.csv`. De robot leest geen van beide, dus hij kan niet valsspelen.
- **Let op:** de robot kent geen wereldcoördinaten. Alleen om te tekenen leggen we zijn startplaats op de echte plek.

### Wat nog niet goed is

De robot raakt per rit nog 2 of 3 keer iets aan, altijd bij het vertrek: één keer terwijl hij stilstaat en zijn arm inklapt, en dan bij de draai naast de fauteuil. Daarna raakte hij in de vijf nagekeken ritten niets meer. Dat staat open in de TODO.

### Mogelijke vragen

1. **Waarom tellen de fouten niet op over zes verbindingen?** Omdat we elk doel meten vanaf de plaats op de kaart. Alleen de afwijking van de wielen blijft over, en die was 1 tot 6 cm.
2. **Waarom rijdt hij niet langs `coffee_table_south`, dat toch in de route staat?** Hij heeft daar niets te doen. De route zegt welke openingen hij moet nemen. Lukt de rechte weg niet, dan gebruikt hij die plaatsen wel.
3. **Waarom een gewone regelaar als je een geleerd beleid hebt?** Het beleid is goed in obstakels ontwijken over meters. Voor precies stoppen is een eenvoudige regelaar beter te voorspellen en te testen.
4. **Hoe weet je of een weg echt dicht is?** Zeker weet je dat niet. Drie mislukte pogingen op de rechte weg en drie op de verbinding zelf noemen we dicht.
5. **Wat als de wielen meer afwijken?** Dan komt hij schuin in de deur. De volgende stap zou zijn: de deuropening met de laser zoeken en zijn schatting daarop bijstellen.

## Stuk 6. Herstel bij een versperde weg

**Wat het doet.** De hele opdracht loopt nu via de uitvoerder in Webots: `python -m project.main --webots`. Rijden is echt. De fles zien, grijpen en geven zijn nog nagebootst, en dat staat ook zo in het log.

| Commando | Wat er in de weg staat | Wat de robot doet |
|---|---|---|
| `--webots` | niets | brengt de fles van het aanrecht |
| `--webots --fault kitchen` | doos in de keukendeur | nieuw plan: brengt de fles van de eettafel |
| `--webots --fault closed` | doos in de keukendeur en in de doorgang naar de eettafel | stopt en zegt waarom |

De robot weet niets van de dozen. De meter zet ze neer, de robot merkt ze zelf.

**Gemeten.** De opdrachten hieronder zijn elk één of twee keer gereden, dus dit bewijst dat het werkt, nog niet hoe vaak.

| Rit | Resultaat | Tijd (simulatie) | Naast de afleverplaats |
|---|---|---|---|
| gewoon | geleverd | 3 min | 15 cm |
| deur dicht, 1e keer | geleverd met de andere fles | 7 min | 8 cm |
| deur dicht, 2e keer | geleverd met de andere fles | 6 min | 13 cm |
| alles dicht | netjes gestopt | - | - |

**Later bleek:** een derde rit met de deur dicht mislukte vlak voor de salontafel. Zie stuk 7 voor de oplossing.

De robot denkt zelf dat hij binnen 10 cm staat. De rest is afwijking van de wielen, die na een lange rit met aanrakingen groter wordt.

### Welke laag herstelt wat?

Elke fout wordt eerst onderaan geprobeerd. Lukt het daar niet, dan gaat ze één laag omhoog.

| Laag | Wat ze probeert | Wanneer ze opgeeft |
|---|---|---|
| Rijden (`go-to`) | 40 cm achteruit en opnieuw, drie pogingen. Sinds stuk 7 zoekt een nieuwe poging eerst een vrije kant | na de derde poging |
| Route (`navigate-to`) | verbinding als dicht opslaan, andere route zoeken | als er geen route meer is |
| Plan (planner) | andere fles kiezen | als geen enkele fles bereikbaar is |
| Uitvoerder | stoppen en de reden melden | - |

### Koppeling: rijden naar plannen

- **Wat gaat erdoor?** Eén feit: deze verbinding is dicht (`blocked` in de kennisgraaf), en de plaats waar de robot nu staat.
- **Waarom zo?** De planner leest gewoon opnieuw wat bereikbaar is. Hij hoeft niets van dozen of lasers te weten.
- **Wat kozen we niet?** Het oude plan oplappen. Een nieuw plan vanaf de huidige toestand is eenvoudiger en klopt altijd met wat de robot nu gelooft.

### De juiste verbinding de schuld geven

De robot rijdt in één keer door naar de deur. Mislukt dat, welke van de verbindingen is dan dicht? Stond hij al recht voor de deur, dan waren alle eerdere open. Alleen de deur krijgt de schuld. Anders zou hij ook goede wegen afsluiten, en 19 van de 22 hebben geen omweg.

### De omweg via de ronde tafel

De route-laag kiest die omweg goed, maar in Webots raakt de robot er niet door. De twee wegen in de keuken liggen ongeveer 40 cm uit elkaar en de robot is 54 cm breed. Een doos die de ene afsluit, sluit de andere bijna ook af. In de nagebootste wereld werkt de omweg wel, en daar is hij getest. Dit is een grens van de kaart: twee verbindingen op papier zijn in het echt soms één doorgang.

### Mogelijke vragen

1. **Hoe weet de robot dat de deur dicht is?** Hij stopt voor de doos omdat de laser iets ziet in zijn baan, en komt drie keer niet verder. Zeker is hij niet: een mens die daar lang staat, ziet er hetzelfde uit.
2. **Wat als de deur later weer opengaat?** Dan blijft hij geloven dat ze dicht is, tot het programma opnieuw start. Een verbetering is een blokkade na een tijd vergeten.
3. **Waarom herstelt de planner dit niet meteen?** Plannen maken is niet nodig als 40 cm achteruit volstaat. De laagste laag die het doel nog kan halen, herstelt.
4. **Waarom stopt hij, en blijft hij niet proberen?** Er is geen plan meer dat werkt met wat hij weet. Eindeloos proberen is geen herstel. Er is ook een harde grens van 8 plannen.
5. **Waarom grijpt hij nog niet echt?** Dat is de volgende stap. De uitvoerder krijgt dan andere skills, maar verandert zelf niet.

## Stuk 7. De fles zien

**Wat het doet.** Aan het aanrecht of de eettafel rijdt de robot 40 cm achteruit, zet zijn romp omhoog, richt zijn hoofd naar beneden en zoekt de fles. Ziet hij ze, dan slaat hij de gemeten positie op. Ziet hij ze onder drie hoeken niet, dan is ze weg en komt er een nieuw plan.

**Testen:** `python -m project.main --webots --fault gone` haalt de fles van het aanrecht weg. De robot weet dat niet.

### Van beeld naar positie

1. **YOLO** (`yolo11n`, niet door ons getraind) zegt waar in het kleurenbeeld een fles staat. We geloven hem vanaf 50% zekerheid.
2. **De dieptecamera** zegt hoe ver dat punt is. De twee camera's staan 2,6 cm naast elkaar, dus we schuiven het punt eerst op.
3. **De hoek van het hoofd en de hoogte van de romp** zetten dat om naar meters voor en naast de robot. We tellen de straal van de fles erbij, want de camera ziet alleen de voorkant.

**Gemeten** met de robot stil en de romp omhoog, tegenover de echte positie in Webots:

| Fles | Hoek van het hoofd | Zekerheid | Afwijking |
|---|---|---|---|
| aanrecht | 0,2 / 0,35 / 0,5 rad | 90 / 89 / 89% | 0,7 / 0,5 / 0,4 cm |
| eettafel | 0,35 / 0,5 rad | 75 / 64% | 0,6 / 0,6 cm |
| aanrecht, fles weggehaald (romp laag) | alle drie | geen fles gezien | - |

Dit is de fout van de camera alleen. Na een rit komt de afwijking van de wielen erbij als we de positie vanaf de plaats op de kaart uitdrukken.

### De fout die we vonden

In de eerste rit zag hij het lege aanrecht goed, maar daarna ook de fles op de eettafel niet, terwijl die er stond. Een stoelleuning verborg de onderste helft, en YOLO noemde de hals een vaas. De drempel verlagen hielp niet, want hij was maar 9% zeker. Met de romp 20 cm hoger kijkt hij over de stoel heen.

### Beter herstel bij het rijden

De ritten in dit stuk toonden dat het rijden nog te vaak op geluk steunde. Drie oplossingen:

- **Niet twee keer achteruit.** Na het kijken staat hij al 40 cm van het meubel. Nog eens 40 cm bracht hem tussen de keukenstoelen, waar zijn arm vastzat.
- **Een herkansing doet iets anders.** Het geleerde beleid bleef telkens voor dezelfde hoek van de salontafel hangen. Na een mislukte poging kijkt hij nu met laser en camera welke kant vrij is, en rijdt hij daar in twee rechte stukken langs. De laser blijft zijn rem.
- **Te ver van de lijn is ook fout.** Zit hij meer dan 1 m naast de rechte lijn, dan nam hij de verkeerde kant van een meubel en begint hij opnieuw.

**Waarom niet altijd die rechte stukken?** Ze zien alleen wat er op dat moment in beeld is. Het beleid stuurt onderweg bij en is dus de eerste keuze. De eenvoudige methode is er voor als dat vastloopt.

**Volledige ritten in Webots na deze oplossingen** (grijpen en geven nog nagebootst):

| Rit | Geleverd | Tijd (simulatie) | Naast de afleverplaats |
|---|---|---|---|
| gewoon | 1 van 1 | 3 min | 10 cm |
| fles weg | 2 van 3 | 7 min | 13 en 10 cm |
| keukendeur dicht | 3 van 3 | 6 min | 22, 13 en 13 cm |

De ene mislukte rit liep vast bij het vertrek, naast de fauteuil. Daar was onze marge van 6 cm te streng. Sindsdien neemt hij de ruimste weg als er 2 cm over is: het vertrek lukte 5 van de 5 keer, en beide ritten daarna ook.

### Koppeling: camera naar kennisgraaf

- **Wat gaat erdoor?** Het soort voorwerp, de zekerheid en de positie, gemeten vanaf de plaats op de kaart.
- **Waarom zo?** De robot staat bij het kijken niet precies op zijn plaats. Vanaf de plaats gemeten blijft de positie geldig als hij beweegt. Het is ook de vorm die `ground()` van het vak verwacht.
- **Wat kozen we niet?** Wereldcoördinaten. De robot kent die niet, en de kennisgraaf bevat ze bewust niet.
- **Geen dubbele flessen:** een fles binnen 30 cm van een bekende fles op dezelfde plaats is dezelfde fles.

### Koppeling: kennisgraaf naar planner

- **Wat gaat erdoor?** Alleen of de fles er nog staat. Is ze weg, dan verdwijnt `objectAt` en kan geen enkel plan ze nog gebruiken.
- **Wat kozen we niet?** De positie aan de planner geven. Die heeft ze niet nodig. Het grijpen in stuk 8 wel.

### Fouten: waar ontstaan ze en wie herstelt ze?

| Fout | Wie merkt het | Wie herstelt |
|---|---|---|
| Fles niet te zien onder één hoek | `look-for` | `look-for`: kijkt onder een andere hoek |
| Fles half verborgen achter een stoel | niemand: hij denkt dat ze weg is | voorkomen, door van zo hoog mogelijk te kijken |
| Fles echt weg | `look-for`, na drie hoeken | planner: andere fles |
| YOLO ziet iets anders als vliegtuig (de handgrepen van de kast) | niemand | niet nodig: we zoeken alleen flessen |
| Robot rijdt langs de verkeerde kant van de salontafel | `go-to`, meer dan 1 m naast de rechte lijn | `go-to`: achteruit en opnieuw |

### Mogelijke vragen

1. **Hoe weet je het verschil tussen "fles weg" en "niet gezien"?** Niet zeker. Drie hoeken zonder fles noemen we weg. Vergist hij zich, dan haalt hij een andere fles: de opdracht lukt nog, met een omweg.
2. **Waarom YOLO en geen eigen netwerk?** Het herkent flessen al zonder training. Zelf trainen kost beelden en tijd, en maakt de koppeling niet beter.
3. **Waarom eerst achteruit?** De dieptecamera ziet niets dichter dan 60 cm.
4. **Waarom kijkt hij pas aan het aanrecht?** Van verder weg is de fles klein, en vaak staat er een muur tussen.
5. **Wat als de fles een halve meter verder staat?** Dan is het voor hem een nieuwe fles en is de oude weg. De opdracht kent die nieuwe fles niet, dus hij kiest een andere. Dat is een beperking.

## Stuk 8. De fles echt grijpen en neerzetten

**Wat het doet.** De robot kijkt waar de fles en de tafel zijn, kiest waar hij gaat staan, brengt zijn arm er zonder botsing naartoe, grijpt de fles, controleert dat ze meekomt, rijdt ermee naar de salontafel en zet ze daar op een vrije plek. Daarna kijkt hij of ze rechtop staat. In `main.py --webots` is nu niets meer nagebootst.

**Testen:** in één terminal Webots, in een tweede de kaart met wat de robot denkt, in een derde de opdracht. De eerste twee openen op het laptopscherm.

```bash
scripts/on-laptop.sh webots --mode=realtime --stdout --stderr webots/worlds/project_apartment.wbt
scripts/on-laptop.sh .venv/bin/python -m project.view
.venv/bin/python -m project.main --webots
```

Met `--fault grasp` schuift de fles 12 cm opzij vlak voor de hand dichtgaat.

### De vier skills

| Skill | Wat ze doet | Wanneer ze faalt |
|---|---|---|
| `place-base-for` | zoekt de fles (stuk 7), kijkt ook links en rechts, kiest een afstand waarop de arm past en rijdt erheen | fles niet gezien, of nergens past de arm |
| `reach-to` | brengt de hand tot 13 cm voor de fles en dan recht erheen | geen weg zonder botsing |
| `grasp` | sluit de vingers, tilt 8 cm op, rijdt achteruit, vouwt de arm in en voelt of de fles er nog is | vingers sluiten op niets, of de fles is weg |
| `hand-over` | meet de tafelhoogte, zoekt een vrije plek, zet neer, laat los, en kijkt of ze staat | hand is leeg, geen vrije plek, of de fles staat er niet |

### Hoe de arm zijn weg vindt

1. De dieptecamera geeft punten: alles wat binnen 1,6 m staat. Die worden blokjes van 3 cm in het MuJoCo-model van de robot, met 1,5 cm extra ruimte errond.
2. De IK van het vak zoekt gewrichtshoeken voor de plaats van de hand.
3. RRT-Connect zoekt een weg: twee zoekbomen, één vanaf de start en één vanaf het doel, groeien met willekeurige stappen naar elkaar toe. Elke houding onderweg wordt op botsing nagekeken.
4. Het laatste stuk naar de fles is een rechte lijn, anders stoot de hand ze om.

**Waarom punten van de camera en niet de maten van het aanrecht?** Dan werkt hetzelfde aan elke tafel, ook met andere spullen erop. Aan de salontafel slaat hij zo vanzelf de plek over waar al een fles in de weg staat.

### De fouten die we vonden

| Wat we zagen | Oorzaak | Oplossing |
|---|---|---|
| De hand kwam 6 cm naast de fles uit | Webots tekent het eerste armgewricht 0,06 rad anders dan het model, en de robot helt voorover als de arm uitsteekt | beide rekenen we mee: nu minder dan 1 cm |
| De elleboog raakte het aanrecht naast de robot | de camera ziet recht vooruit maar 60 graden | het hoofd kijkt ook links en rechts |
| De arm zwaaide veel te snel | na het rekenen gebruikte hij de klok van voor het rekenen | eerst een nieuw tijdstip lezen |
| De vingers knepen de fles uit de hand | de fles zat zo diep dat ze de handpalm raakte | de hand stopt 1,7 cm vroeger |
| De fles schoof tijdens het rijden langzaam opzij | beide vingers duwden even hard, waar de fles ook zat | beide vingers krijgen dezelfde hoek als doel |
| De fles draaide 20 graden tussen de vingers | we hielden ze onder haar zwaartepunt vast | vasthouden op 10 cm hoogte, haar zwaartepunt (in stuk 9 verbeterd) |
| De arm stootte de neergezette fles om | hij zocht pas na het loslaten een weg terug | alle vier de bewegingen vooraf berekenen |
| Hij bleef 10 cm voor de salontafel staan | de laser remde voor iets dat achter het doel stond | alleen remmen voor wat tussen robot en doel staat |
| De robot herkende de fles niet meer | de wielen slipten bij een botsing, hij dacht 35 cm verder te staan en hield de fles voor een andere | de fles is een baken: hij verbetert zijn eigen plaats |
| Hij keek naast de fles en dacht dat ze weg was | de losse zwenkwielen draaiden hem 35 graden bij het achteruitrijden | recht achteruit sturen, en het hoofd draait mee naar waar de fles hoort te staan |

### Wat we aan de simulatie veranderd hebben

Dit moeten we eerlijk zeggen, want het maakt de opdracht makkelijker.

- **Knijpkracht.** In Webots drukt de grijper met maar ongeveer 1 N. De echte 2F-85 drukt met 20 tot 235 N. In onze kopie is het koppel vier keer zo groot (0,4 in plaats van 0,1 Nm), dus ongeveer 5 N per vinger (0,4 Nm op een arm van 8 cm). Met 1,6 Nm werd de simulatie onstabiel en schoot de fles weg.
- **Wrijving.** De rubberen vingers hebben in onze wereld wrijving 3 in plaats van 1. Dat vangt op dat we nog altijd zachter knijpen dan de echte.

- **Eén stoel weg.** Tussen `dining_table_place` en de tweede fles stond een stoel waarvan de leuning hoger is dan de plek waar de hand moet komen. De arm vond er geen weg langs. In onze kopie is die stoel weggehaald.

Alles staat in kopieën (`Project...proto` en `project_apartment.wbt`). De bestanden van het vak zijn niet veranderd.

### Volledige ritten in Webots

Niets is nog nagebootst. "Geleverd" betekent dat de fles volgens Webots zelf rechtop op de salontafel staat.

| Rit | Resultaat | Tijd (simulatie) |
|---|---|---|
| gewoon | 2 van 2 geleverd | ongeveer 5 min |
| keukendeur dicht: hij haalt de fles van de eettafel | 1 van 1 geleverd | 7 min |
| fles weg: hij haalt de fles van de eettafel (net voor de laatste oplossing) | 1 van 1 geleverd | 8 min |
| fles schuift weg: hij merkt het, kijkt opnieuw en grijpt ze alsnog (net voor de laatste oplossing) | 1 van 1 geleverd | 8 min |

De mislukte ritten daarvoor leverden de fouten in de tabel hierboven op. Elke rit is nog maar één of twee keer gelukt. Drie keer na elkaar is voor stap 5. In elke rit raakt de robot drie tot zes keer iets, vooral bij het vertrek naast de zetel.

### Koppeling: camera naar arm

- **Wat gaat erdoor?** De punten, de tafelhoogte en de plaats van de fles, in het assenstelsel van de wielen (`Seen` in `hand.py`).
- **Waarom zo?** De robot rijdt nog tussen kijken en grijpen. In dit assenstelsel blijven de punten staan terwijl hij rijdt. Over een meter wijken de wielen ongeveer een centimeter af.
- **Wat kozen we niet?** Via de kennisgraaf. De planner heeft niets aan duizenden punten, en na een paar seconden zijn ze verouderd.

### Koppeling: arm naar uitvoerder

- **Wat gaat erdoor?** Alleen gelukt of mislukt, met een reden. Eén reden is bijzonder: `lost the drink`.
- **Waarom zo?** De uitvoerder moet weten wat er nu waar is, niet welke hoek de elleboog had. Bij `lost the drink` haalt hij "de robot houdt de fles vast" uit de toestand. Anders zou het volgende plan denken dat de hand vol is.
- **Wat kozen we niet?** De arm zelf laten beslissen om een andere fles te halen. Dat is een keuze over de opdracht, dus van de planner.

### Fouten: waar ontstaan ze en wie herstelt ze?

| Fout | Wie merkt het | Wie herstelt |
|---|---|---|
| Geen weg voor de arm vanaf deze plek | `place-base-for`, voor hij rijdt | `place-base-for`: andere afstand |
| Vingers sluiten op niets | `grasp`, aan de vingers | planner: opnieuw kijken en gaan staan, na twee keer een andere fles |
| Fles valt bij het optillen of inklappen | `grasp`, aan het einde | planner: zelfde weg |
| Fles valt tijdens het rijden | `hand-over`, bij het begin | planner: andere fles |
| Plek op de tafel is bezet | `hand-over`, met de camera | `hand-over`: volgende vrije plek |
| Fles staat niet rechtop na het loslaten | `hand-over`, met de camera | planner: andere fles |

### Mogelijke vragen

1. **Waarom geen geleerde policy voor de arm?** Er is een exact model van de arm, dus zoeken geeft een weg die we op botsing kunnen nakijken. Bij het rijden is de omgeving minder voorspelbaar, daar helpt leren meer.
2. **Wat is het nadeel van RRT-Connect?** De weg is niet de kortste en elke keer anders. Daarom zoeken we vier keer en nemen we de kortste.
3. **Hoe weet de robot dat hij de fles vasthoudt?** Hij probeert zijn vingers verder te sluiten dan de fles toelaat. Stoppen ze vroeger, dan zit er iets tussen. We nemen het gemiddelde van beide vingers.
4. **Waarom rijdt hij achteruit voor hij de arm inklapt?** Naast het aanrecht was er vaak geen vrije weg voor arm en fles samen.
5. **Waarom ligt de fles tijdens het rijden?** De ingeklapte arm wijst omhoog, dus de fles ligt plat. Met een gesloten fles kan dat. Een open glas zou zo niet lukken.
6. **Waarom knijpt jullie grijper harder dan die van het vak?** Zonder die aanpassing drukt de grijper twintig keer zachter dan de zwakste stand van de echte.
7. **Hoe weet de robot of de fles verplaatst is of hijzelf verkeerd staat?** Zeker weet hij het niet. Tot 30 cm verschil gelooft hij de camera over de fles. Bij 30 tot 80 cm denkt hij dat zijn wielen geslipt zijn, want flessen lopen niet weg. Is de fles echt zo ver verplaatst, dan verbetert hij zijn plaats verkeerd.
8. **Waarom rijdt hij bij het vertrek niet eerst met de geleerde policy?** Naast een meubel liep die in de meeste volledige ritten vast. Nu draait hij eerst naar zijn doel en zoekt hij zelf een vrije weg (zie stuk 9). Vindt hij die niet, dan rijdt de policy.

## Stuk 9. Elke demo drie keer na elkaar

De opdracht lukte al, maar nog niet betrouwbaar. In elke rit raakte de robot drie tot zes keer iets. In dit stuk hebben we de ritten gemeten, de oorzaken gezocht en alles opnieuw gereden.

### Vertrekken naast de zetel

Naast `sofa2_place` staat links een fauteuil en rechts een kast. De robot past er net tussen. Hij zocht al een omweg, maar met maar één tussenpunt, en hier zijn er twee nodig. Hij vond dus niets, en dan reed de policy tegen de fauteuil.

Nu zoekt hij met A* over een klein raster van 10 cm:

1. Hij draait naar zijn doel en neemt alle punten die lidar en dieptecamera op dat moment zien.
2. A* zoekt een weg waar de basis past. Een stap dicht bij iets kost tot vijf keer zoveel, dus de weg blijft in het midden.
3. Van die weg blijven alleen de hoekpunten over. Daar rijdt hij in rechte lijnen naartoe.
4. De lidar blijft de rem.

Eerst zoekt hij een weg met 13 cm speling. Lukt dat niet, dan met 6 cm en ten slotte met 2 cm.

**Is dat geen kaart?** Nee. Het raster bestaat maar voor één blik en wordt daarna weggegooid. Het weet niets over kamers. De route tussen plaatsen komt nog altijd uit de kennisgraaf, met de routezoeker van het vak. Wat we vermijden is een blijvende rasterkaart van het hele appartement.

### De fles die tegen de salontafel stootte

In één rit draaide de arm de fles onder het tafelblad door, tegen de rand. De camera ziet alleen het blad van boven. Voor de arm leek de ruimte eronder vrij. Nu telt alles onder een gezien tafelblad als bezet.

De robot merkte zelf dat zijn hand leeg was (`lost the drink`). De planner koos daarna de fles op de eettafel.

### Vertrekken na het kijken

Na het zoeken van een fles staat de robot al 40 cm achteruit. Hij sloeg daar het zoeken naar een weg over, en de policy liep vast bij de ronde tafel. In één rit raakte hij de keuken niet meer uit. Nu zoekt hij altijd eerst een weg als hij bij een meubel vertrekt.

### Staat de fles recht?

Bij "fles weg" stond de fles drie keer goed op de salontafel, maar twee keer meldde de robot "fles verloren". De controle gebruikte YOLO. Van bovenaf herkent YOLO een fles vaak niet, of het zegt "vase".

De vraag is hier niet "wat is dit?", maar "staat hier iets rechtop?". De plek was vooraf leeg, dus de hoogte volstaat. Een staande fles is 23 cm hoog, een gevallen fles 6 cm. De robot telt nu de dieptepunten boven 14 cm op die plek. Bij een staande fles zijn dat er ongeveer 70, op een lege plek geen enkel.

**De les:** een fout in de controle is even erg als een fout in de actie. De planner gelooft de controle, en zocht hier een nieuwe fles terwijl de opdracht al klaar was.

### De zwaaiende arm

Twee keer viel de fles bij het neerzetten. De robot koos een vrije plek zonder te kijken hoe zijn arm daar raakt. Voor een plek aan zijn rechterkant moest de arm omrijden: ruim 2 meter met de fles in de hand. Voor een plek aan zijn linkerkant is het 60 cm, in één beweging.

Nu zoekt hij eerst een plek die hij in één beweging kan bereiken. Pas als er geen is, mag de arm omrijden.

### Voorbij het doel

Bij de salontafel schoot de robot 10 cm voorbij zijn plaats. Hij draaide dan bijna helemaal om, slipte daarbij, en was te laat. De verbinding gold als geblokkeerd en de opdracht stopte, met de fles in zijn hand. Vier dingen zijn veranderd:

- Ligt het doel vlak achter hem, dan rijdt hij gewoon achteruit.
- Staat hij na een mislukte poging binnen 20 cm en 20 graden van zijn plaats, dan telt dat als aangekomen. De skills daarna kijken toch zelf waar de tafel en de fles staan.
- Draaien op de plaats laat de basis wegglijden. Bij een meubel mag dat nu tot 15 cm. Met 9 cm ging hij telkens terug naar zijn punt en begon hij opnieuw.
- Ook op weg naar een meubel zoekt hij nu eerst zelf een weg. De policy reed soms langs de verkeerde kant van de salontafel.

### Een twijfelgeval van de camera

Op de eettafel stond de fles duidelijk in beeld, maar YOLO gaf ze maar 47%. Onze grens was 50%, dus de robot zei "niet gezien" en de opdracht stopte. Een lagere grens voor alles geeft meer vergissingen. De robot gebruikt nu wat hij al weet: binnen 30 cm van de plek waar de kennisgraaf een fles verwacht, is 20% genoeg. Elders blijft het 50%. Op een leeg werkblad en een lege eettafel gaf dat in zes beelden geen enkele valse fles.

### De fles die scheef zakte

Dit was de belangrijkste fout van dit stuk. In één rit "fles weg" viel de fles om bij het neerzetten. In het logboek van de simulatie stond ze vlak voor het loslaten 19 graden scheef. Ook in de gelukte ritten stond ze soms 10 tot 18 graden scheef. Dat was dus telkens een beetje geluk.

De fles ligt plat in de hand tijdens het rijden. Houd je ze onder haar zwaartepunt vast, dan zakt de hals langzaam. De hand stond bijna 1 cm te laag, door twee oorzaken:

| Oorzaak | Hoeveel | Oplossing |
|---|---|---|
| De IK van het vak stopt zodra ze binnen 5 mm van het doel is, en de arm komt altijd van onderaf | 5 mm | nog eens rekenen met een doel dat evenveel verder ligt |
| De basis leunt verder voorover als de arm strekt | 5 mm | na het strekken de helling opnieuw meten en de hand bijsturen |

Daarna hebben we gemeten welke hoogte het best is, met de fles een halve minuut in de hand:

| Mikken op | De hals |
|---|---|
| 10,0 cm | zakt 0,5 graden |
| 10,3 cm | zakt 0,1 graden |
| 10,6 cm | stijgt 0,3 graden |

We mikken nu op 10,4 cm. In de laatste twaalf ritten stond de fles voor het loslaten 0,4 tot 8,5 graden scheef.

**De les:** "het lukte" is niet hetzelfde als "het klopt". De oorzaak was al zichtbaar in ritten die goed afliepen.

### "Cannot lift it"

Soms had de robot de fles vast, maar vond de arm geen rechte weg omhoog. Dat gebeurde alleen als hij 85 cm van de fles stond. Waarom precies weten we niet: op papier lukte het vanuit elke houding die we probeerden. We vangen het wel op. Vindt de arm geen weg, dan tilt de romp. Die gaat alleen op en neer, dus de fles gaat vanzelf recht omhoog. In Webots getest door de arm expres te laten weigeren.

### Metingen

De laatste reeks, twaalf ritten met exact dezelfde code. "Geleverd" betekent dat de fles volgens Webots rechtop op de salontafel staat.

| Demo | Geleverd | Tijd (simulatie) | Keer iets geraakt |
|---|---|---|---|
| gewoon | 3 van 3 | 290, 334, 320 s | 2, 2, 3 |
| fles schuift weg | 3 van 3 | 389, 391, 415 s | 0, 2, 0 |
| fles weg | 3 van 3 | 436, 475, 489 s | 3, 3, 3 |
| keukendeur dicht | 3 van 3 | 426, 434, 543 s | 2, 5, 5 |

**De reservevideo** staat in `project/runs/video/`: een volledige versie van 6:40 en een versie van 1:40 op 4x. Je ziet de rit "fles schuift weg": op 2:46 schuift de fles weg en grijpt hij mis, op 4:18 tilt hij ze bij de tweede poging op, en op 6:14 staat ze op de salontafel. Linksboven is het beeld van de robot zelf, rechts staan de twee kaarten. De map `runs` zit niet in git.

De ritten die onderweg mislukten, met oudere versies van de code:

| Wat er misging | Waar het ontstond | Opgelost in |
|---|---|---|
| vast in de keuken na het zoeken | rijden | `webots.py`, altijd eerst een weg zoeken |
| "fles verloren" terwijl ze er stond (2 keer) | controle na het neerzetten | `hand.py`, kijken naar hoogte |
| geen route bij de salontafel (2 keer) | rijden en parkeren | `webots.py`, achteruit en meer speling |
| fles op de eettafel niet gezien | YOLO | `webots.py`, twijfelgeval op de verwachte plek |
| fles viel om op de salontafel | grijpen, minuten eerder | `arm.py` en `hand.py`, hand op de juiste hoogte |

**Wat we niet kunnen beweren:** drie op drie is geen bewijs dat het altijd lukt. Haal je drie ritten op drie, dan kan de echte slaagkans nog altijd rond 40% liggen (0,4 × 0,4 × 0,4 is ongeveer 6%). Voor de twaalf ritten samen ligt die ondergrens rond 78%. De robot raakt ook nog altijd nu en dan licht een muur of stoelpoot, vooral bij het achteruitrijden: achteraan heeft hij geen sensor.

### Koppeling: grijpen naar neerzetten

- **Wat gaat erdoor?** De fles in de hand, en de aanname dat ze recht staat ten opzichte van de hand. Alleen of er nog iets in de hand zit, wordt gemeten.
- **Waarom zo?** De hand kan voelen dat er iets tussen zit, niet hoe scheef het zit. Daarom zorgen we bij het grijpen dat ze niet kan zakken.
- **Wat kozen we niet?** De scheefstand voor het neerzetten met de camera meten en de hand schuin houden. Dat herstelt het gevolg, niet de oorzaak, en het is een extra meting die fout kan zijn.

### Fouten: waar ontstaan ze en wie herstelt ze?

| Fout | Wie merkt het | Wie herstelt |
|---|---|---|
| Geen vrije rechte lijn bij het vertrek | `go-to`, met lidar en camera | `go-to`: zoekt hoekpunten |
| Net voorbij zijn plaats | `go-to`, met de wielen | `go-to`: rijdt achteruit |
| YOLO twijfelt | `place-base-for`, met wat de kennisgraaf verwacht | `place-base-for`: gelooft het alleen op de verwachte plek |
| Arm vindt geen weg omhoog | `grasp` | `grasp`: de romp tilt |
| Fles staat niet recht na het neerzetten | `hand-over`, met de dieptecamera | planner: andere fles. Is er geen meer, dan stopt de opdracht |

De regel blijft dezelfde: de laagste laag die het doel nog kan halen, herstelt.

### Testen

```bash
.venv/bin/python -m pytest project
```

Voor een volledige rit open je eerst Webots:

```bash
scripts/on-laptop.sh webots --mode=realtime --stdout --stderr webots/worlds/project_apartment.wbt
```

```bash
.venv/bin/python -m project.main --webots --fault grasp
```

Andere storingen zijn `--fault gone` en `--fault kitchen`. Zonder `--fault` is het de gewone rit. Laat Webots op 1x staan: sneller, en de robot reageert te laat.

### Mogelijke vragen

1. **Jullie zeggen geen rasterkaart te gebruiken, maar wel A*. Hoe zit dat?** Het raster bestaat maar voor één blik en wordt weggegooid. Het zegt niets over kamers. De route tussen plaatsen komt uit de kennisgraaf.
2. **Hoe hebben jullie gevonden waarom de fles viel?** We keken in elke rit naar de hoek van de fles in de tijd. Ze zakte al minuten voor ze viel. De fout ontstond bij het grijpen en werd pas zichtbaar bij het neerzetten.
3. **Waarom controleren jullie het neerzetten niet met YOLO?** Van bovenaf herkent YOLO een fles vaak niet. De plek was leeg, dus de hoogte zegt genoeg.
4. **Waarom geen lagere YOLO-grens voor alles?** Dan ziet hij ook flessen die er niet zijn. Op de plek waar we een fles verwachten, is een twijfelgeval veel geloofwaardiger.
5. **Is 12 op 12 een bewijs dat het betrouwbaar is?** Nee, het is een kleine steekproef in één appartement, met de flessen telkens op dezelfde plaats. We tonen daarom ook de mislukte ritten.
6. **Wat gebeurt er als de tweede fles ook valt?** Dan vindt de planner geen plan meer en stopt de robot met een duidelijke reden. Dat is één keer gebeurd.
