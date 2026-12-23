# Meta-acties: metingen en antwoorden

Gemeten op 30 november 2026 op deze Windows-computer met de meegeleverde
`compare.py`; maximaal 120 seconden per run. Alle acht plannen slagen in de
uitgeklapte replay en bereiken het afleverdoel. Geen timeout of enginefout.
Ruwe resultaten: `out/comparison.json`. Versies: unified-planning 1.3.0 en
up-fast-downward 1.0.0. Tijden zijn eenmalige metingen, inclusief plannervertaling.

| task | engine | domain | length | expanded | expansions | seconds |
|---|---|---|---:|---:|---:|---:|
| a | fast-downward-opt | flat | 6 | 6 | 9 | 0.77 |
| a | fast-downward-opt | macro | 1 | 6 | 3 | 0.71 |
| a | fast-downward | flat | 7 | 7 | 11 | 0.53 |
| a | fast-downward | macro | 1 | 6 | 2 | 0.55 |
| d | fast-downward-opt | flat | 12 | 12 | 35 | 0.52 |
| d | fast-downward-opt | macro | 2 | 12 | 20 | 0.60 |
| d | fast-downward | flat | 13 | 13 | 33 | 0.52 |
| d | fast-downward | macro | 2 | 12 | 3 | 0.57 |

`length` telt gekozen planneracties, `expanded` telt primitieve skillstappen
en `expansions` telt onderzochte zoeknodes. Een fetch kost zes primitieve
stappen. De optimale engine minimaliseert die totale kosten: flat en macro
kosten beide 6 voor a en 12 voor d. Lama-first zoekt hier alsof elke actie
kosten 1 heeft; zijn voordeel bij macros meet dus een ander zoekdoel.
Minder nodes garandeert geen kortere rekentijd: bij d-optimaal daalt het
nodeaantal van 35 naar 20, maar stijgt de tijd van ongeveer 0,52 naar 0,60 s.

## Wat verandert wanneer ?from en ?src dezelfde plaats zijn?

De eerste navigate-to gaat dan van een plaats naar zichzelf. reachable bevat
ook zulke paren. Binnen deze stap worden deletes voor adds uitgevoerd:
het verwijderen en opnieuw toevoegen van hetzelfde at-atoom laat de robot
correct op die plaats staan. De stap wist nog wel base-placed en arm-placed.
De aanvankelijke at-voorwaarde blijft nodig; er ontstaat geen tweede locatie.

Fetch blijft zes stappen kosten omdat de eerste stap nog in de macro staat.
Een los plan kan die verplaatsing overslaan wanneer de robot al bij de fles
staat, zoals de vijf stappen van oefening 06b. Parameters gelijkstellen is
dus geen reden om zomaar een afgeleid delete-effect te negeren: pas eerst de
binding toe en verwerk per primitieve stap deletes voor adds. Geneste calls
worden daarom voor de afleiding uitgeklapt met hun daadwerkelijke binding.

## Wanneer maakt een meta-actie zoeken trager?

Een meta-actie voegt mogelijke acties toe. Veel parameters leveren veel
gegronde combinaties op, met extra vertaaltijd, geheugengebruik en opvolgers
per toestand. Een optimale planner moet bovendien nog bewijzen dat geen
goedkoper plan bestaat. Als de macro weinig nuttige zoeknodes bespaart,
kan die extra verwerking meer kosten dan ze oplevert. De macro vervangt de
bestaande skills niet; beide blijven beschikbaar.

## Waarom is het verwijderen van object-at belangrijk bij twee leveringen?

Na grasp ligt de fles niet meer op de bronplaats. Zonder het delete-effect
zou de planner na de eerste aflevering kunnen aannemen dat dezelfde fles
nog beschikbaar is om opnieuw op te halen en bij iemand anders af te geven.
Dat is een symbolisch geldig maar fysiek fout plan. Het delete-effect
zorgt dat een volgende fetch eerst weer een werkelijk aanwezig object nodig
heeft. Bij taak d worden de twee verschillende gevraagde flessen gebruikt.
