# Einführung und Ziele {#section-introduction-and-goals}

## Aufgabenstellung {#_aufgabenstellung}

Ein kompakter, autonomer Hunde-Roboter (PREN HS26, «Interaktive Roboter») soll:

* auf **Gesten** (SITZ, PLATZ, AUF) und **Sprachbefehle** (HIER, BRAV, SITZ, SUCH) einer fremden
  Person reagieren und jeden Befehl **eindeutig quittieren** (Ton + LED),
* nach «SUCH» oder Druck auf den Such-Taster sich zum Suchfeld drehen, einen **Knochen suchen,
  berühren, den Fund melden** und **zurück ins Startfeld** fahren, wo er sich mit Ton hinsetzt
  (Abbruch nach 2 Minuten),
* ein **Kunststück** zeigen (max. 1 Minute).

Diese Dokumentation beschreibt die **Software auf dem Raspberry Pi** und den **Simulator** («einfacher
Digital Twin»), mit dem die Abläufe ohne Hardware entwickelt, getestet und visualisiert werden: rein am
Laptop oder als **Hardware-in-the-Loop** (echter Pi mit Sensoren, simulierter Mikrocontroller und Spielfeld).

## Qualitätsziele {#_qualitätsziele}

| Priorität | Ziel | Bedeutung |
|---|---|---|
| 1 | **Zuverlässige Erkennung und Quittierung** | Jeder erkannte Befehl wird quittiert; falsche oder unzulässige Befehle lösen nichts aus. |
| 2 | **Testbarkeit ohne Hardware** | Jeder Node kann im Simulator einzeln echt laufen oder durch Knöpfe/Simulation ersetzt werden. |
| 3 | **Echtzeitfähigkeit auf dem Raspberry Pi** | Sprache in Echtzeit (80-ms-Blöcke ohne Verlust), Gesten ≥ 10 Bilder/s, Suche ≥ 1 Bild/s. |
| 4 | **Autonomie** | Alles läuft lokal auf dem Roboter, ohne Netzwerk oder Cloud. |

## Stakeholder {#_stakeholder}

| Rolle | Erwartungshaltung |
|---|---|
| Schiedsrichter / fremde Person | Befehle werden erkannt und sichtbar/hörbar quittiert. |
| Team Informatik | Klare Schnittstellen (ROS-Topics), unabhängige Entwicklung der Nodes, Simulator zum Testen. |
| Team Elektrotechnik / Maschinentechnik | Definierte Schnittstelle zum Mikrocontroller (`/motor_command`, `/mcu/odom`), GPIO-Belegung. |
| Dozierende | Nachvollziehbare Architektur und lauffähiger Simulator Ende PREN1 (Meilenstein 3). |
