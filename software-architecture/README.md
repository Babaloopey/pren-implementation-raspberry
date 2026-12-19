# Softwarearchitektur (arc42)

Software des PREN-Hunde-Roboters (Raspberry Pi, ROS 2 Jazzy) und des Simulators am Laptop.

| Kapitel | Inhalt |
|---|---|
| [01 Einführung und Ziele](01_introduction_and_goals.md) | Aufgabe, Qualitätsziele, Stakeholder |
| [02 Randbedingungen](02_architecture_constraints.md) | Hardware, Software, Wettbewerb |
| [03 Kontextabgrenzung](03_context_and_scope.md) | Wer und was mit dem Roboter interagiert |
| [04 Lösungsstrategie](04_solution_strategy.md) | Die wichtigsten Grundideen |
| [05 Bausteinsicht](05_building_block_view.md) | **C3-Diagramm**, alle Nodes, Simulator-Aufbau |
| [06 Laufzeitsicht](06_runtime_view.md) | **Zustandsdiagramm**, Abläufe Geste und Suche |
| [07 Verteilungssicht](07_deployment_view.md) | Was läuft wo (Pi, Laptop, Hardware-in-the-Loop) |
| [08 Konzepte](08_concepts.md) | Nachrichten, Ersetzbarkeit, Quittierung, Sicherheit, Logging, Datenschutz |
| [09 Entscheidungen](09_architecture_decisions.md) | Warum ROS 2, ONNX, MediaPipe, openWakeWord, Docker |
| [10 Qualität](10_quality_requirements.md) | Messbare Szenarien |
| [11 Risiken](11_technical_risks.md) | Bekannte Risiken und Massnahmen |
| [12 Glossar](12_glossary.md) | Begriffe |

**Diagramme:** [`C3 Raspberry final.drawio`](C3%20Raspberry%20final.drawio) und
[`State Diagram.drawio`](State%20Diagram.drawio), zu öffnen mit [diagrams.net](https://app.diagrams.net)
oder der VS-Code-Erweiterung «Draw.io Integration». In den Kapiteln 05 und 06 sind sie als Bild
eingebunden (`images/c3-raspberry.svg`, `images/state-diagram.svg`). **Nach einer Änderung am .drawio**
das Bild neu exportieren: in draw.io *Datei → Exportieren als → SVG* und die Datei in `images/`
überschreiben. Die Mermaid-Diagramme in den Kapiteln stellt GitHub direkt dar.

**Als PDF exportieren:** `tools\export_docs_pdf.cmd` (Doppelklick oder im Terminal) erzeugt
`software-architecture\architektur.pdf` mit Inhaltsverzeichnis, Diagrammen und Mermaid-Grafiken.
Braucht Pandoc, Microsoft Edge oder Google Chrome und Internet (für Mermaid). Das PDF wird nicht
eingecheckt (`.gitignore`).
