# Architekturentscheidungen {#section-design-decisions}

| # | Entscheidung | Begründung | Alternative |
|---|---|---|---|
| 1 | **ROS 2 Jazzy** als Middleware | Nodes unabhängig entwickel- und testbar, fertige Werkzeuge (Topics, Launch, Logging), gleiche Software auf Pi und im Simulator | eigenes Python-Programm mit Threads |
| 2 | **YOLO26n als ONNX** über onnxruntime für die Knochen | läuft ohne PyTorch, kleiner und schneller auf dem Pi; eigenes Training mit Knochen und Pylonen | Ultralytics/PyTorch auf dem Pi |
| 3 | **MediaPipe** (Gesture Recognizer + Pose Landmarker) für Gesten | erkennt Hand-Landmarks und Grundgesten direkt; PLATZ wird aus der Geometrie der Handpunkte bestimmt (keine MediaPipe-Klasse) | YOLO-Pose (bessere Personen-Erkennung, braucht aber mehr Rechenzeit) |
| 4 | **openWakeWord**, ein Modell pro Wort | nur vier feste Wörter, läuft in Echtzeit, eigene Modelle trainierbar | Vosk (allgemeine Spracherkennung, schwerer und ungenauer für Einzelwörter) |
| 5 | Kein `image_processor` / `voice_processor` | jedes Modell braucht eine eigene Vorverarbeitung; ein Zwischen-Node würde jedes Bild ein zweites Mal kopieren | eigene Vorverarbeitungs-Nodes (im ersten C3 vorgesehen) |
| 6 | `state_coordinator` / `command_coordinator` mit `RobotCommand` + `CommandStatus` | Automat bleibt unabhängig vom Mikrocontroller-Protokoll; Erledigt-Meldungen machen «Zielposition erreicht» explizit | Automat sendet direkt Motorbefehle |
| 7 | Simulator in **Docker** mit **Browser-GUI** | läuft auf allen Team-Laptops (Windows), ein Befehl zum Start, keine X-Fenster nötig | RViz über WSLg (wie im ersten Demo) |
| 8 | Knochen: zuerst nur **Richtung**, Distanz optional | Richtung braucht keine Kamerahöhe; «nahe» wird über die Position im Bild erkannt | Abstandsschätzung über Kamerahöhe/Neigung (vorbereitet, Parameter `camera_height`) |
| 9 | **Zenoh** (`rmw_zenoh`) für Hardware-in-the-Loop | eine ausgehende TCP-Verbindung Laptop → Pi genügt, funktioniert durch das NAT von Docker Desktop; überträgt nur abonnierte Topics | Standard-DDS (Multicast-Discovery kommt nicht durch Docker Desktop) oder Fast-DDS-Discovery-Server |
| 10 | Detektoren per **Ein/Aus-Topic** vom `state_coordinator` schalten (`/perception/*_enable`) | der Pi 4 schafft YOLO und MediaPipe nicht gleichzeitig; Modelle bleiben geladen, Umschalten wirkt ab dem nächsten Bild; wenige Zeilen pro Node | ROS-2-Lifecycle-Nodes (Standard, aber mehr Boilerplate in Nodes, Launch und Simulator) oder Prozesse starten/beenden (Modelle laden dauert Sekunden) |
