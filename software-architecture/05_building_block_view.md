# Bausteinsicht {#section-building-block-view}

## Ebene 1: ROS 2 Nodes auf dem Raspberry Pi (C3) {#_whitebox_gesamtsystem}

![C3-Diagramm: ROS 2 Nodes auf dem Raspberry Pi](images/c3-raspberry.svg)

*Quelle: [`C3 Raspberry final.drawio`](C3%20Raspberry%20final.drawio)*

**So liest man das Diagramm:**

* **Grün** = Sensoren und Mikrocontroller, **rot** = Aktoren (Buzzer, LED, Motoren) und der
  Notfall-Taster, **blau** = ROS-2-Nodes. Die farbigen gestrichelten Rahmen sind die ROS-Pakete,
  der graue Rahmen ist der Raspberry Pi.
* **Durchgezogene Pfeile** sind Hardware-Verbindungen (CSI, USB, GPIO, UART),
  **gestrichelte Pfeile** sind ROS-Topics, beschriftet mit Inhalt und Topic-Name.
* Von **oben nach unten** fliesst ein Befehl: Sensoren → Treiber → Detektoren →
  `state_coordinator` (entscheidet) → `command_coordinator` (führt aus) → `serial_uart` →
  Mikrocontroller → Motoren. Rechts gehen die Quittierungen an LED und Buzzer.
* Die **seitlichen Pfeile** an `robot_core` sind die Rückmeldungen: Erledigt-Meldung und Pose an den
  `state_coordinator`, gemessene Odometrie vom Mikrocontroller an den `command_coordinator`.
* Die **blauen Pfeile** vom `state_coordinator` zu den Detektoren sind die Ein/Aus-Signale
  (`/perception/*_enable`): jeder Detektor läuft nur in den Zuständen, die ihn brauchen.
* Der **Notfall-Taster** wirkt nur in der Hardware auf die Motoren, ohne Software dazwischen.

Datenfluss in einem Satz: **Treiber** publizieren Sensordaten → **Detektoren** machen daraus Befehle
bzw. Knochen-Positionen → **`state_coordinator`** entscheidet nach dem Zustandsdiagramm →
**`command_coordinator`** setzt das in Motor-, LED- und Buzzer-Befehle um → **`serial_uart`** spricht
mit dem Mikrocontroller.

| Paket | Node | Eingang | Ausgang | Aufgabe |
|---|---|---|---|---|
| `robot_vision` | `camera_driver` | Kamera (CSI) | `/camera/image_raw` | 1280×720 BGR, ~30 fps |
| | `gesture_detector` | `/camera/image_raw`, `/perception/gesture_enable` | `/perception/gestures` | MediaPipe Hand + Pose → SITZ, PLATZ, AUF, TRICK; sendet einmal, wenn die Geste in 6 von 10 Bildern stabil ist |
| | `bone_detector` | `/camera/image_raw`, `/perception/bone_enable` | `/perception/bone_position` (+ `pylon_position`) | YOLO26 ONNX (640×384) → Richtung (`bearing`) jedes Knochens, optional Bodenposition |
| `robot_audio` | `microphone_driver` | Mikrofon (USB) | `/audio/raw` | 48 kHz → 16 kHz mono, 80-ms-Blöcke |
| | `voice_command_detector` | `/audio/raw`, `/perception/voice_enable` | `/perception/voice_cmds` | openWakeWord, je ein Modell für SUCH, HIER, BRAV, SITZ |
| `robot_gpio` | `search_button_driver`, `bone_button_driver` | GPIO | `/perception/search_contact`, `/perception/bone_contact` | Taster gedrückt/losgelassen |
| | `led_driver`, `speaker_driver` | `/actuation/led_cmds`, `/actuation/speaker_cmds` | GPIO | LED an/aus/blinken, Buzzer beep/double_beep |
| `robot_core` | `state_coordinator` | Erkennungen, Taster, `/odom`, `/robot_command_status` | `/robot_command`, `/robot_state`, `/perception/*_enable` | Zustandsautomat (siehe [Laufzeitsicht](06_runtime_view.md)); schaltet die Detektoren je nach Zustand ein und aus |
| | `command_coordinator` | `/robot_command`, `/mcu/odom` | `/motor_command`, `/actuation/*`, `/robot_command_status`, `/odom` | führt Befehle aus, meldet die Erledigung, schreibt das Befehls-Log |
| `robot_communication` | `serial_uart` (geplant) | `/motor_command` | UART, `/mcu/odom` | Brücke zum Mikrocontroller |
| `robot_interfaces` | – | – | – | eigene Nachrichtentypen (siehe [Konzepte](08_concepts.md)) |

**Wichtige Schnittstelle `state_coordinator` ↔ `command_coordinator`:** Jeder `RobotCommand` hat eine
`id`. `MOVE`, `TURN`, `POSTURE`, `HEAD`, `BEHAVIOR` werden mit `CommandStatus` (gleiche `id`) als
erledigt gemeldet; erst dann geht der Automat weiter. `STOP`, `VELOCITY` und `SIGNAL` werden sofort
bestätigt.

**Erkennung nach Bedarf:** `state_coordinator` sendet je Detektor ein Ein/Aus-Signal
(`/perception/gesture_enable`, `/perception/voice_enable`, `/perception/bone_enable`, `std_msgs/Bool`,
latched). Bei «aus» meldet sich der Detektor vom Kamerabild bzw. verwirft das Audio; das Modell bleibt
geladen. So läuft auf dem Pi nie YOLO und MediaPipe gleichzeitig. Welcher Zustand was braucht, steht in
der [Laufzeitsicht](06_runtime_view.md#_erkennung_je_zustand). Ohne Signal (z. B. Detektor allein
gestartet) ist ein Detektor eingeschaltet.

**Ohne Mikrocontroller** (`odom_source: internal`) rechnet `command_coordinator` Fahrzeiten aus
(Distanz / 0.2 m/s, Winkel / 1 rad/s) und schreibt alle Motorbefehle in `~/pren_logs/commands_*.log`.
**Mit Mikrocontroller** (`odom_source: mcu`) misst er den Fortschritt an `/mcu/odom`.

## Ebene 1: Simulator am Laptop (`robot_sim`) {#_simulator}

Der Simulator ersetzt **nur die Hardware**. Die Roboter-Nodes laufen unverändert als eigene Prozesse
im selben Docker-Container und sehen dieselben Topics wie auf dem Pi.

```mermaid
flowchart TB
    subgraph Laptop["Laptop: Docker-Container (Ubuntu 24.04, ROS 2 Jazzy)"]
        direction TB
        subgraph SIM["simulator (robot_sim)"]
            MCU["virtueller Mikrocontroller<br/>Watchdog, Beschleunigung, 3 % Radfehler"]
            WORLD["Spielfeld<br/>Startfeld, Suchsegment, Pylonen, Knochen"]
            FAKE["Ersatz-Sensoren<br/>Knochen-Erkennung (Kameramodell), Knochen-Kontakt"]
            GUI["Web-GUI :8080<br/>Spielfeld, Schalter, Knöpfe, Logs"]
            SUP["Prozess-Steuerung<br/>startet / stoppt echte Nodes"]
        end
        BRIDGE["pc_bridge<br/>(ersetzt camera_ und microphone_driver)"]
        REAL["echte Roboter-Nodes<br/>gesture_detector, voice_command_detector, bone_detector,<br/>state_coordinator, command_coordinator"]
    end
    BROWSER(["Browser"]) <-- HTTP --> GUI
    CLIENT(["tools/pc_bridge_client.py<br/>Windows: Webcam + Mikrofon"]) -- "TCP 5601/5602" --> BRIDGE
    BRIDGE -- "/camera/image_raw, /audio/raw" --> REAL
    REAL -- "/motor_command" --> MCU
    MCU -- "/mcu/odom" --> REAL
    FAKE -- "/perception/bone_position, /perception/bone_contact" --> REAL
    GUI -- "Knöpfe: /perception/gestures, /perception/voice_cmds,<br/>Taster, /robot_command, /motor_command" --> REAL
    SUP -. "ros2 run" .-> REAL
```

| Baustein | Ersetzt auf dem Roboter | Funktion |
|---|---|---|
| virtueller Mikrocontroller | Mikrocontroller + Motoren via `serial_uart` | führt `/motor_command` aus (Stopp nach 0.5 s ohne Befehl), publiziert gemessene Odometrie mit Fehlern auf `/mcu/odom` |
| Spielfeld | reales Spielfeld | wahre Roboterpose, Knochen (per Klick setzbar), Pylonen, Person; Geometrie aus der Aufgabenstellung |
| Ersatz-Sensoren | Kamera + `bone_detector`, Knochen-Taster | Kameramodell (75° diagonal, 25 cm hoch, 3.5 m Reichweite, Aussetzer, Rauschen) → `BoneDetectionArray`; Berührung Roboter–Knochen → `/perception/bone_contact` |
| `pc_bridge` | `camera_driver`, `microphone_driver` | empfängt Laptop-Webcam und -Mikrofon per TCP, publiziert wie die echten Treiber |
| Web-GUI | – | zeigt Spielfeld (wahre Pose und Pose laut `/odom`), Zustand, LED/Buzzer, Erkennungen, Ereignisse, Logs |
| Prozess-Steuerung | – | ein Schalter pro Node: **Echt** startet den echten Node, **Ersatz** schaltet Knöpfe/Simulation frei |

**Schalter pro Node:**

| Node | Echt | Ersatz |
|---|---|---|
| Gestenerkennung | `gesture_detector` mit Laptop-Webcam | Knöpfe SITZ, PLATZ, AUF, Daumen hoch |
| Spracherkennung | `voice_command_detector` mit Laptop-Mikrofon | Knöpfe SUCH, HIER, BRAV, SITZ |
| Knochenerkennung | `bone_detector` mit Laptop-Webcam | Simulation auf dem Spielfeld |
| Knochen-Taster | – | Simulation (Berührung) oder Knopf |
| `state_coordinator` | Zustandsautomat | Manuell: einzelne `RobotCommand`s senden |
| `command_coordinator` | am virtuellen Mikrocontroller | Manuell: Mikrocontroller direkt fahren, LED/Buzzer schalten |

**Hardware-in-the-Loop:** Zusätzlich gibt es den Modus **«Auf dem Pi»**. Der Node läuft dann auf dem
Raspberry Pi; der Simulator startet und ersetzt ihn nicht, sondern zeigt nur, ob er im Netz gefunden
wird, seine `perf:`-Zeile und sein Log (über `/rosout`). Voreinstellung im HIL-Profil: Gesten, Sprache,
`state_coordinator` und `command_coordinator` auf dem Pi; Knochen-Erkennung und -Kontakt simuliert, weil
der Roboterkörper virtuell ist (die Pi-Kamera sieht den Raum, nicht das simulierte Spielfeld). Siehe
[Verteilungssicht](07_deployment_view.md#_infrastruktur_hil).
