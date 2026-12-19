# Risiken und technische Schulden {#section-technical-risks}

Grundlage ist die Projekt-Risikoliste (*Komplette Risiken Liste.xlsx*), hier die Risiken der Bereiche
**Informatik** und **Elektronik/Informatik**. Die Bewertung ist «Risiko vorher → Restrisiko nach
Massnahmen» aus der Liste (Wahrscheinlichkeit × Einfluss). Stand: November 2026.

**Status:** *gelöst* = umgesetzt und getestet · *reduziert* = umgesetzt, Test auf echter Hardware
fehlt noch · *offen* = Problem besteht oder noch nicht angegangen.

## Risiken aus der Projekt-Risikoliste

| ID | Risiko | Bewertung | Status | Stand / nächster Schritt |
|---|---|---|---|---|
| R1 | Gestenerkennung nicht machbar | 15 → 8 | reduziert | MediaPipe Gesture Recognizer + Pose Landmarker laufen, auch auf dem Pi (Version 0.10.18); Gesten inkl. Daumen hoch. Offen: Test mit der Pi-Kamera auf Distanz und mit fremden Personen |
| R2 | Spracherkennung nicht machbar | 15 → 8 | reduziert | openWakeWord mit eigenen Modellen (SUCH, HIER, BRAV, SITZ) + VAD; 11 von 12 Testaufnahmen erkannt, auf dem Pi echtzeitfähig ohne Kameralast. Offen: echte Stimmen, Betrieb unter Last (R8) |
| R3 | Objekterkennung nicht machbar | 15 → 8 | reduziert | YOLO26 (ONNX, 640×384) auf Knochen und Pylone trainiert, `bone_detector` liefert Richtung und «nahe». Offen: Tests auf dem echten Feld, Laufzeit auf dem Pi (R8) |
| R4 | Lärm stört die Spracherkennung | 16 → 6 | offen | vorbereitet: VAD-Schwelle, Schwellen pro Wort in `voice.yaml`, Richtmikrofon MV7+, Such-Taster als Rückfall. Noch kein Test mit Störgeräuschen |
| R5 | Licht stört die Bilderkennung | 16 → 6 | offen | noch nicht getestet. Nächster Schritt: Testreihe mit verschiedener Beleuchtung und Personen, Schwellen in `vision.yaml` anpassen |
| R6 | Integration Simulator ↔ Hardware | 16 → 9 | weitgehend gelöst | gleiche Topics und Nodes im Simulator wie auf dem Pi, jede Node einzeln umschaltbar (echt / Knöpfe / simuliert), virtueller Mikrocontroller. Such-Ablauf im Simulator durchgespielt (44 s); HIL-Betrieb (echte Nodes auf dem Pi, Feld + Mikrocontroller auf dem Laptop) getestet (31 s). Offen: echter Mikrocontroller |
| R7 | Neustart am Wettbewerb | 12 → 8 | reduziert | ein Launch-File startet alles, Zustandsautomat startet definiert in «Stehen», Watchdog (0.5 s) stoppt die Motoren, Logs pro Node. Offen: Autostart beim Booten, Kamera-Absturz und Unterspannung (siehe unten) |
| R8 | Rechenleistung Pi 4 reicht nicht | 16 → 9 | **offen** | gemessen: CPU wegen Unterspannung auf 600 MHz, Knochen 7.8 s pro Bild, Gesten 0.1–0.5 Hz, Sprache verliert Blöcke. Umgesetzt: Erkennung je Zustand, YOLO und MediaPipe laufen nie gleichzeitig. Weitere Massnahmen: Netzteil 5.1 V / 3 A, 320-px-Modell, `max_rate`/`num_threads`, mit `tools/benchmark.py` und den `perf:`-Zeilen nachmessen |
| R9 | Race Conditions im Zustandsautomaten | 9 → 6 | gelöst | ein einziger Entscheider (`state_coordinator`), Logik als reines Python (`dog_fsm.py`) mit Tests, Befehls-IDs + `/robot_command_status`, Befehle ausserhalb der Grundpositionen werden ignoriert |
| R13 | Merge-Konflikte | 9 → 4 | reduziert | Feature-Branches + Pull Requests, ein Paket pro Thema, `robot_interfaces` als feste Schnittstelle. Offen: die Simulator-Branches bald in `main` mergen |
| R18 | Inselwissen | 12 → 2 | reduziert | diese arc42-Doku, README, Kurzanleitungen für den Pi, Simulator für alle nutzbar. Offen: Pi-Einrichtung von einer zweiten Person nachvollziehen lassen |
| R18* | Architekturerosion / Feature Creep | 12 → 3 | gelöst | C3- und Zustandsdiagramm korrigiert und mit dem Code abgeglichen, Entscheide als ADRs (Kapitel 9). *In der Risikoliste doppelt vergebene ID* |
| R22 | Schnittstelle Elektronik ↔ Informatik | 15 → 4 | reduziert | `/motor_command`, `/mcu/odom` und Watchdog festgelegt und im Simulator getestet, UART-Fahrtest mit Log-Skript. Offen: `serial_uart`-Node und Byte-Protokoll mit der Elektronik |
| R28 | Rückweg zum Startfeld | 20 → 6 | reduziert | Rückweg per Odometrie umgesetzt; im Simulator 0.1–0.23 m Abweichung bei 3 % Radfehler. Hängt an der Odometrie des Mikrocontrollers (Encoder + IMU) |

Die allgemeinen Projektrisiken (Bereich *General*) sind in der Risikoliste geführt und hier nicht
wiederholt.

## Im Projekt neu erkannte technische Risiken

| Risiko | Status | Auswirkung | Massnahme |
|---|---|---|---|
| **Unterspannung (gemessen `throttled=0x50005`)** | offen | CPU auf 600 MHz, alles 2–3× langsamer | Netzteil 5.1 V / 3 A, später Spannungswandler mit Reserve |
| **MediaPipe 1.2.3 verlangt AES, die dem Pi 4 fehlt** | gelöst | `gesture_detector` stürzte beim Start ab | MediaPipe 0.10.18 fest installiert |
| **libcamera v0.2 (Ubuntu)** | offen | `camera_driver` stürzt unter Last ab (`prepareIsp` assertion) | Kamera einzeln testen; sonst neuere libcamera oder anderer Aufnahmeweg |
| **Blinde Zone der Kamera (Boden erst ab ~0.66 m sichtbar)** | gelöst | Knochen beim Anfahren nicht mehr im Bild | «nahe» = unterer Bildrand, danach bis 1 m blind vorfahren bis zum Taster |
| **HIL-Netzwerk (Uni-WLAN blockiert Geräte untereinander, Port 7447)** | offen | Laptop erreicht den Pi nicht | eigener Router oder Laptop-Hotspot; `Test-NetConnection <PI-IP> -Port 7447`; Rückfall: reiner Laptop-Simulator |

## Technische Schulden

* `serial_uart` fehlt: Die Bewegungsbefehle enden heute im Simulator bzw. im Log, nicht am Motor (R22).
* Kein Autostart auf dem Pi: Nach einem Neustart muss jemand per SSH das Launch-File starten (R7).
* Modellgrösse und Bildraten sind noch nicht auf den Pi abgestimmt (R8).
