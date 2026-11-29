# Risiken und technische Schulden {#section-technical-risks}

| Risiko | Auswirkung | Massnahme |
|---|---|---|
| **Rechenleistung Pi 4** (YOLO 640 px ~1 s pro Bild, alle Nodes zusammen) | Gesten träge, Sprache verliert Blöcke | `max_rate`/`num_threads` begrenzen, 320-px-Modell, Gestenbild auf 480 px; mit `perf:`-Zeilen und `tools/benchmark.py` messen |
| **Unterspannung** (gemessen: `throttled=0x50005`, CPU auf 600 MHz) | alles 2–3× langsamer | Netzteil 5.1 V / 3 A, später Spannungswandler mit Reserve |
| **MediaPipe-Version** (1.2.3 verlangt die AES-Erweiterung, die dem Pi 4 fehlt) | `gesture_detector` stürzt beim Start ab | MediaPipe 0.10.18 fest installieren |
| **libcamera v0.2 (Ubuntu)** | `camera_driver` stürzt unter Last ab (`prepareIsp` assertion) | Kamera einzeln testen; sonst neuere libcamera oder anderer Aufnahmeweg |
| **Blinde Zone der Kamera** (geradeaus, 25 cm hoch: Boden erst ab ~0.66 m sichtbar) | Knochen beim Anfahren nicht mehr im Bild | «nahe» = unterer Bildrand, danach bis 1 m blind vorfahren bis zum Taster |
| **Odometrie-Genauigkeit** | Rückweg zum Startfeld ungenau | Rückkehr-Fehler im Simulator messen; Encoder + IMU auf dem Mikrocontroller |
| `serial_uart` und Mikrocontroller-Protokoll noch offen | keine echte Bewegung | Schnittstelle (`/motor_command`, `/mcu/odom`, Watchdog) ist festgelegt; im Simulator getestet |
| **HIL-Netzwerk** (Uni-WLAN blockiert Geräte untereinander, Port 7447) | Laptop erreicht den Pi nicht | eigener Router oder Laptop-Hotspot; `Test-NetConnection <PI-IP> -Port 7447`; Rückfall: reiner Laptop-Simulator |
| Erkennung im Wettbewerb (Licht, Lärm, fremde Person) | falsche oder fehlende Befehle | Schwellen in `voice.yaml`/`vision.yaml`; Tests mit fremden Personen und Störgeräuschen |
