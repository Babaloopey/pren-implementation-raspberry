# Glossar {#section-glossary}

| Begriff | Definition |
|---|---|
| Node | Ein ROS-2-Prozess mit einer Aufgabe, kommuniziert nur über Topics |
| Topic | Benannter Nachrichtenkanal in ROS 2, z. B. `/perception/gestures` |
| Grundpositionen | Stehen, Sitzen, Liegen: die Zustände, in denen der Hund Befehle annimmt |
| Quittierung | Ton + LED bei jedem akzeptierten Befehl |
| bearing | Horizontaler Winkel vom Kamerazentrum zum Knochen (rad, + = links) |
| Odometrie | Aus Radumdrehungen berechnete Position relativ zum Startfeld |
| Watchdog | Mikrocontroller hält an, wenn 0.5 s kein Motorbefehl kommt |
| Simulator / SIL | Software-in-the-Loop: alles läuft am Laptop, Hardware wird simuliert |
| HIL | Hardware-in-the-Loop: echte Nodes und Sensoren auf dem Pi, Mikrocontroller und Spielfeld simuliert |
| Zenoh | Middleware für ROS 2 (`rmw_zenoh`), verbindet Pi und Laptop über TCP |
| Ersatz (im GUI) | Knöpfe oder Simulation statt des echten Nodes, mit denselben Topics |
| `perf:`-Zeile | Periodische Leistungsangabe eines Erkennungs-Nodes im Log |
