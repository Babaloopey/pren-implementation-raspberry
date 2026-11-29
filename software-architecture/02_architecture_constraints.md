# Randbedingungen {#section-architecture-constraints}

| Randbedingung | Erläuterung |
|---|---|
| Hardware | Raspberry Pi 4 (4 Kerne, kein AES in der CPU), Pi Camera Module 3 (CSI), Mikrofon Shure MV7+ (USB), Mikrocontroller (Pico) über UART, Taster/LED/Buzzer an GPIO |
| Betriebssystem, Middleware | Ubuntu 24.04, ROS 2 Jazzy, Python 3.12 |
| Autonomie | Keine Verbindung nach aussen während des Laufs; alle Modelle laufen lokal |
| Wettbewerb | Befehle Face-to-Face in 0.5–2 m; Suchfeld 30°-Segment, 1–5 m; Lauf ~4 min; Suche max. 2 min; Kunststück max. 1 min |
| Budget | CHF 500 für das ganze Projekt → keine kostenpflichtige Software, keine zusätzliche Rechenhardware |
| Notfall-Taster | Jederzeit erreichbar, unterbricht die Bewegung sofort; reine Hardware (trennt den Motorstrom), unabhängig von der Software |
| Simulator | Muss auf den Windows-Laptops des Teams laufen (Docker Desktop) |
