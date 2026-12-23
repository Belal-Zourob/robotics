# Oefening 04 starten

Voer dit uit vanuit `isfr2627-main` in PowerShell. Webots is niet nodig.

```powershell
$env:PYTHONPATH = (Get-Location).Path
.\.venv\Scripts\python exercises/04-ontologies/answer.py
```

`apartment.ttl` beschrijft negen kamers, de inventaris, zeven dranken en vijf
personen. Regels leiden kamertypes en drankcategorieën af. Dit stuurt de robot
nog niet aan: dit wordt zijn kennisbank.

Gecontroleerd op 29 november 2026: geen inconsistenties; alle verplichte queries
geven de verwachte antwoorden.

| Query | Na reasoning |
|---|---|
| CQ1 | Keuken, badkamer, WC en twee slaapkamers (5) |
| CQ2 | Zeven dranken met plaats en kamer |
| CQ3 | Drie bierflessen |
| CQ4 | Waterfles en beide karafjes (3) |
| CQ5 | Eve en Dev |
| CQ6 | Geen geregistreerde voorkeur voor Dev: 0 |
| CQ6b | Geen geregistreerde vermijding voor Dev: 7 |

Een `+` markeert antwoorden die reasoning heeft toegevoegd. CQ1, CQ3 en CQ4
geven vooraf geen rijen. CQ5 verandert van vijf naar twee personen:
`FILTER NOT EXISTS` toetst wat in de bevraagde graaf bekend is, dus antwoorden
kunnen verdwijnen wanneer kennis wordt toegevoegd. De twee lezingen voor Dev
staan uitgelegd in `notes.md`: de robot moet eerst vragen wat hij wil drinken.
