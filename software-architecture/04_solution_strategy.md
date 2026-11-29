# Lösungsstrategie {#section-solution-strategy}

* **ROS 2 Nodes mit festen Topics.** Jede Aufgabe ist ein eigener Prozess (Treiber, Erkennung,
  Verhalten, Ausführung). Die Nodes kennen sich nicht, nur die Topics. Dadurch lässt sich jeder Node
  einzeln testen, ersetzen oder auf einen anderen Rechner verschieben.
* **Hardware hinter Treibern.** Nur die Treiber-Nodes (`camera_driver`, `microphone_driver`,
  `robot_gpio`, `serial_uart`) kennen Hardware. Alles darüber ist auf dem Pi und am PC identisch.
* **Verhalten als Zustandsautomat.** Das Zustandsdiagramm des Teams ist 1:1 in
  `robot_core/dog_fsm.py` umgesetzt (ohne ROS, dadurch ohne Hardware testbar).
* **Trennung «was» und «wie».** `state_coordinator` entscheidet *was* (MOVE 0.3 m, POSTURE SIT,
  SIGNAL ACK), `command_coordinator` setzt es um (*wie*: Motorbefehle, LED, Buzzer) und meldet die
  Erledigung. So bleibt der Automat unabhängig vom Mikrocontroller-Protokoll.
* **Lokale KI-Modelle, ohne PyTorch.** YOLO26 als ONNX (onnxruntime), MediaPipe für Hand und Pose,
  openWakeWord für die vier Wörter. Alles läuft offline auf dem Pi.
* **Simulator mit denselben Schnittstellen.** Der Simulator ersetzt nur Hardware (Mikrocontroller,
  Spielfeld, Sensoren) und publiziert dieselben Topics. Die Roboter-Nodes laufen darin unverändert.
