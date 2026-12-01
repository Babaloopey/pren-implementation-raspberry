# Qualitätsanforderungen {#section-quality-scenarios}

## Qualitätsszenarien {#_qualitätsszenarien}

| Qualität | Szenario | Ziel | Stand / Messung |
|---|---|---|---|
| Reaktionszeit | Person zeigt SITZ | Quittierung < 1.5 s | Geste muss 6 von 10 Bildern stabil sein: ~0.5 s bei ≥ 10 Bildern/s |
| Echtzeit Sprache | Person sagt «Such» | kein Audio-Block verloren | PC: 11 ms pro 80-ms-Block; Pi gedrosselt: Blöcke verloren (siehe Risiken) |
| Robustheit | unzulässiger Befehl während der Suche | wird ignoriert und geloggt | umgesetzt, im Simulator getestet |
| Suche | Knochen im Segment | gefunden, berührt, zurück und sitzend in < 2 min | Simulator: ~45 s, HIL über das Netz: 31 s; Rückkehr 0.1–0.2 m neben dem Start |
| Testbarkeit | Node ohne Hardware testen | jeder Node im Simulator einzeln echt oder ersetzt | 6 Schalter im GUI |
| Ressourcen | alle Nodes gleichzeitig auf dem Pi | Last < 4 Kerne, keine Drosselung | Knochen- und Gestenerkennung laufen nie gleichzeitig (Erkennung je Zustand); Messung auf dem Pi offen |
