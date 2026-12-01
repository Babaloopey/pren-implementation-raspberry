# Querschnittliche Konzepte {#section-concepts}

## Nachrichten (`robot_interfaces`) {#_nachrichten}

| Nachricht | Topic | Inhalt |
|---|---|---|
| `Gesture` | `/perception/gestures` | `command` (SITZ, PLATZ, AUF, TRICK), `confidence` |
| `VoiceCommand` | `/perception/voice_cmds` | `command` (SUCH, HIER, BRAV, SITZ), `confidence` |
| `BoneDetectionArray` | `/perception/bone_position` | pro Knochen `bearing` (rad, + = links), `score`, `bbox`, optional `position` |
| `AudioChunk` | `/audio/raw` | 16 kHz mono int16, 1280 Samples (80 ms) |
| `RobotCommand` / `CommandStatus` | `/robot_command` / `/robot_command_status` | `id`, Aktion (STOP, MOVE, TURN, VELOCITY, POSTURE, HEAD, BEHAVIOR, SIGNAL) / Erledigt-Meldung |
| `MotorCommand` | `/motor_command` | `linear`, `angular`, `posture`, `head`, `behavior`; laufend mit 20 Hz |

Taster: `std_msgs/Bool`, LED/Buzzer: `std_msgs/String`, Odometrie: `nav_msgs/Odometry`.

## Ersetzbarkeit (Grundlage des Simulators) {#_ersetzbarkeit}

Ein Node ist nur über seine Topics definiert. Wer dieselben Topics mit denselben Nachrichten
publiziert, kann ihn ersetzen: ein Knopf im GUI, die Simulation des Spielfelds oder der echte Node
auf dem Pi. Daraus folgt die Regel: **Roboter-Nodes nutzen nur, was echte Hardware liefert**
(keine Simulations-Topics, keine wahre Position).

## Quittierung {#_quittierung}

Jeder akzeptierte Befehl löst beim Eintritt in den neuen Zustand `SIGNAL ACK` aus (Buzzer `beep`,
LED 1.5 s an); der Fund und das Ende der Suche lösen `SIGNAL BARK` aus (`double_beep`, LED blinkt).
Erkennungen in Zuständen, die laut Diagramm nichts annehmen, werden ignoriert und geloggt.

## Sicherheit der Bewegung {#_sicherheit}

* **Notfall-Taster:** Hardware, trennt den Motorstrom. Keine Software beteiligt.
* **Watchdog:** `/motor_command` kommt laufend mit 20 Hz. Bleibt er 0.5 s aus (Node abgestürzt), muss
  der Mikrocontroller anhalten (im Simulator umgesetzt, für das Pico-Programm vorgesehen).
* **Zeitlimits:** Suche 2 min, Brav/Kunststück 1 min, danach zurück in eine Grundposition.

## Logging und Performance {#_logging}

* `~/pren_logs/states_*.log`: jeder Zustandswechsel und jeder ignorierte Befehl.
* `~/pren_logs/commands_*.log`: jeder empfangene `RobotCommand`, jeder Motorbefehl, jede Erledigung.
* Erkennungs-Nodes loggen alle 10 s eine `perf:`-Zeile (Bilder/s, Rechenzeit, Latenz bzw. verlorene
  Audio-Blöcke); `tools/benchmark.py` misst die Modelle ohne ROS.

## Rechenzeit: Erkennung nach Bedarf {#_erkennung_nach_bedarf}

Nur der `state_coordinator` weiss, was der Roboter gerade braucht. Er schaltet die Detektoren über
`/perception/{gesture,voice,bone}_enable` (latched `std_msgs/Bool`) ein und aus, die Detektoren
gehorchen nur. Ausgeschaltet heisst: kein Kamera-Abo, keine Inferenz, Modell bleibt im Speicher
(Details in der [Laufzeitsicht](06_runtime_view.md#_erkennung_je_zustand)). Im Simulator gilt das auch
für die Ersatz-Nodes: der simulierte `bone_detector` schweigt, und Gesten-/Sprach-Knöpfe werden
verworfen, solange die echte Erkennung aus wäre. Das GUI zeigt abgeschaltete Detektoren mit «aus».

## Datenschutz {#_datenschutz}

Kamera- und Audiodaten werden **nur im Arbeitsspeicher** des Pi verarbeitet, und zwar nur von den
Detektoren, die der aktuelle Zustand braucht. Sie werden nicht gespeichert oder
übertragen; es gibt keine Cloud-Dienste. Gespeichert werden nur Text-Logs (Zustände, Befehle,
Erkennungs-Ergebnisse). Bilder entstehen nur, wenn das Team bewusst `frame_saver` startet (für Tests
und Training). Im Simulator bleiben Webcam und Mikrofon auf dem eigenen Laptop und sind nur aktiv,
solange ein Node auf «Echt» steht.
