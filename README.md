# PREN Hunde-Roboter – ROS 2 (Raspberry Pi)

ROS 2 Jazzy auf Ubuntu 24.04, Raspberry Pi 4 (8 GB).

**Nur bedienen?** Die Kurzanleitung mit allen Befehlen ist [Raspberry-introduction.md](Raspberry-introduction.md).
Der Aufbau der Software steht in [software-architecture](software-architecture/README.md).

| Paket | Inhalt |
|---|---|
| `robot_vision` | `camera_driver`, `bone_detector`, `gesture_detector`, `frame_saver`, `vlc_streamer` |
| `robot_audio` | `microphone_driver`, `voice_command_detector` |
| `robot_gpio` | `search_button_driver`, `bone_button_driver`, `led_driver`, `speaker_driver` |
| `robot_core` | `state_coordinator` (Zustandsautomat), `command_coordinator`, `topic_debugger` |
| `robot_communication` | (später `serial_uart`) |
| `robot_interfaces` | eigene Nachrichtentypen |

## Datenfluss

```
camera_driver ──/camera/image_raw──┬─> gesture_detector ──/perception/gestures───────┐
 (Pi Camera Module 3)              └─> bone_detector ─────/perception/bone_position──┤
microphone_driver ──/audio/raw──────> voice_command_detector ──/perception/voice_cmds─┤
 (Shure MV7+)                                                                         ├─> state_coordinator
search_button_driver ──/perception/search_contact─────────────────────────────────────┤        │ /robot_command
bone_button_driver ────/perception/bone_contact───────────────────────────────────────┘        ▼   ▲ /robot_command_status, /odom
                                                                                       command_coordinator
                                                     led_driver <──/actuation/led_cmds──────┤
                                                 speaker_driver <──/actuation/speaker_cmds──┤
                                       (später serial_uart, jetzt Log-Datei) <── Motorbefehle ┘
```

Es gibt **keinen `image_processor` und keinen `voice_processor`**: Die Treiber liefern bereits das
Endformat (Kamera: 640×360 BGR; Mikrofon: 16 kHz mono in 80-ms-Blöcken). Die modellspezifische
Vorverarbeitung (YOLO: Letterbox 640×384, MediaPipe: RGB 640 px) passiert in den Detektoren, weil
jedes Modell eine andere braucht; ein Zwischen-Node würde jedes Bild nur ein zweites Mal kopieren.

## Topics und Nachrichten

| Topic | Typ | Von → An | Inhalt |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | `camera_driver` → Detektoren | 640×360 `bgr8`, 10 fps |
| `/audio/raw` | `robot_interfaces/AudioChunk` | `microphone_driver` → `voice_command_detector` | 16 kHz mono int16, 1280 Samples (80 ms) pro Nachricht |
| `/perception/gestures` | `robot_interfaces/Gesture` | `gesture_detector` | `command` (`SITZ`, `PLATZ`, `AUF`, `TRICK`), `confidence` |
| `/perception/voice_cmds` | `robot_interfaces/VoiceCommand` | `voice_command_detector` | `command` (`SUCH`, `HIER`, `BRAV`, `SITZ`), `confidence` |
| `/perception/bone_position` | `robot_interfaces/BoneDetectionArray` | `bone_detector` | Knochen: `bearing`, `score`, `bbox`, optional `position` |
| `/perception/pylon_position` | `robot_interfaces/BoneDetectionArray` | `bone_detector` | Pylonen, gleiches Format |
| `/perception/search_contact` | `std_msgs/Bool` | `search_button_driver` | `true` = gedrückt, `false` = losgelassen |
| `/perception/bone_contact` | `std_msgs/Bool` | `bone_button_driver` | `true` = gedrückt, `false` = losgelassen |
| `/actuation/led_cmds` | `std_msgs/String` | → `led_driver` | `on`, `off`, `blink` |
| `/actuation/speaker_cmds` | `std_msgs/String` | → `speaker_driver` | `on`, `off`, `beep`, `double_beep` |
| `/robot_command` | `robot_interfaces/RobotCommand` | `state_coordinator` → `command_coordinator` | `MOVE`, `TURN`, `VELOCITY`, `STOP`, `POSTURE`, `HEAD`, `BEHAVIOR`, `SIGNAL` mit `id` |
| `/robot_command_status` | `robot_interfaces/CommandStatus` | `command_coordinator` → `state_coordinator` | Befehl `id` erledigt (`SUCCEEDED`) oder ersetzt (`ABORTED`) |
| `/odom` | `nav_msgs/Odometry` | `command_coordinator` | Pose relativ zum Start; mit `odom_source: internal` aus den Befehlen berechnet, mit `mcu` gemessen |
| `/motor_command` | `robot_interfaces/MotorCommand` | `command_coordinator` → Mikrocontroller | `linear`, `angular`, `posture`, `head`, `behavior`; laufend mit 20 Hz (Watchdog) |
| `/mcu/odom` | `nav_msgs/Odometry` | Mikrocontroller → `command_coordinator` | gemessene Rad-Odometrie (später `serial_uart`, im Simulator der virtuelle Mikrocontroller) |
| `/robot_state` | `std_msgs/String` (latched) | `state_coordinator` | aktueller Zustand, z. B. `SUCHE_ANFAHREN` |
| `/system/shutdown` | `std_msgs/Empty` | → `state_coordinator` | «System ausschalten» (aus jeder Grundposition) |
| `/perception/gesture_enable`, `/perception/voice_enable`, `/perception/bone_enable` | `std_msgs/Bool` (latched) | `state_coordinator` → Detektoren | Detektor ein/aus je nach Zustand (Knochen nur während der Suche, Gesten + Sprache nur in den Grundpositionen) |

Nachrichten ansehen: `ros2 interface show robot_interfaces/msg/BoneDetection`. In Python:

```python
from robot_interfaces.msg import Gesture, VoiceCommand, BoneDetectionArray

def on_gesture(msg):
    if msg.command == Gesture.TRICK: ...
```

* **Gesten** werden **einmal** gesendet, sobald sie in 4 der letzten 6 Frames erkannt wurden;
  erneut erst, nachdem die Geste weg war. `confidence` = Anteil zustimmender Frames.
* **Sprache**: ein Befehl pro erkanntem Wort, `confidence` = openWakeWord-Score.
  Für «Kunststück» gibt es noch kein Sprachmodell (als Geste: Daumen hoch).
* **Knochen**: bei **jedem** ausgewerteten Bild (leere Liste = nichts gesehen).
  `bearing` in **Radiant**, positiv = links, negativ = rechts (ROS-Konvention REP 103).
  Mit der geradeaus blickenden Kamera (Neigung 0, Linse 90° zum Boden) hängt der Winkel nur von der
  Pixelspalte und dem Sichtfeld ab, nicht von der Kamerahöhe. Pi Camera Module 3: 75° diagonal ⇒
  ca. 67.5° horizontal bei 16:9, also ±0.59 rad (±33.8°) am Bildrand.
  `position` ist nur gültig, wenn `has_position` true ist; das ist erst der Fall, wenn
  `camera_height` in `robot_vision/config/vision.yaml` gesetzt ist (Bodenprojektion in `camera_link`).
  Mit Neigung 0 geht das nur für Knochen unterhalb der Bildmitte und wird mit der Distanz schnell ungenau.

## Gesten

| Befehl | Geste | Woher die Entscheidung kommt |
|---|---|---|
| SITZ | offene Hand vor der Brust | MediaPipe-Klasse `Open_Palm` **und** Hand in der Oberkörper-Box (Pose) |
| TRICK (Kunststück) | Daumen hoch | MediaPipe-Klasse `Thumb_Up` |
| AUF | Zeigefinger (oder «L») nach oben | MediaPipe-Klasse `Pointing_Up`, sonst Geometrie der Handpunkte |
| PLATZ | Zeigefinger zum Boden | Geometrie der Handpunkte (+ Arm aus der Pose). MediaPipe hat **keine** Klasse «Zeigefinger nach unten» |

Reihenfolge pro Hand: SITZ > TRICK > AUF > PLATZ.

## Verhalten (`robot_core`)

`state_coordinator` setzt die drei Zustandsdiagramme um (Hunde-Roboter, Grundpositionen,
Such-Vorgang). Der Automat selbst liegt ohne ROS in `robot_core/dog_fsm.py`; jeder Zustand und jeder
Übergang ist dort mit dem Diagramm-Namen kommentiert.

| Auslöser | von | nach |
|---|---|---|
| Einschalten, sobald `command_coordinator` läuft | – | Startzustand (Ton + LED, Stehposition) → **Stehen** |
| Geste/Sprache SITZ | Stehen, Liegen | Sitzposition einnehmen → **Sitzen** |
| Geste PLATZ | Stehen, Sitzen | Liegeposition einnehmen → **Liegen** |
| Geste AUF | Sitzen, Liegen | Stehposition einnehmen → **Stehen** |
| Sprache HIER | jede Grundposition | 30 cm vor, 180°, 30 cm vor, 180° → **Stehen** |
| Sprache SUCH / Such-Taster | jede Grundposition | Such-Vorgang → **Sitzen** (oder nach 2 min) |
| Sprache BRAV | jede Grundposition | Brav machen → **Stehen** (oder nach 1 min) |
| Geste Daumen hoch (TRICK) | jede Grundposition | Kunststück machen → **Stehen** (oder nach 1 min) |
| `/system/shutdown` | jede Grundposition | Ausschalten → Ende |

Befehle in anderen Zuständen werden ignoriert (steht in der Log-Datei). Jedes «entry / Ton + LED»
ist ein `SIGNAL ACK` (Buzzer `beep`, LED an), «Bellen» ein `SIGNAL BARK` (`double_beep`, LED blinkt).

**Erkennung je Zustand** (spart Rechenzeit auf dem Pi): `state_coordinator` schaltet die Detektoren
über `/perception/*_enable` ein und aus. Gesten und Sprache laufen nur in den Grundpositionen (und den
Positionswechseln dazwischen), die Knochenerkennung nur während der Suche bis zur Berührung; sonst ist
alles aus. Ausgeschaltete Detektoren behalten ihr Modell geladen. Zum Testen:
`ros2 topic echo /perception/bone_enable`; alles dauerhaft an mit `switch_perception: false` in
`core.yaml`. Ein Detektor, der allein (ohne `state_coordinator`) läuft, ist immer eingeschaltet.

**Such-Vorgang:** 180° drehen → 3 s stillstehen und scannen (Knochen in ≥ 3 Bildern = gefunden,
sonst 1 m vor und neu scannen) → auf den Knochen drehen, bis `bearing` < 4° → darauf zufahren und
nachlenken, bis der Knochen «nahe» ist → Kopf senken → langsam vor, bis der Knochen-Taster auslöst →
bellen → zum Start drehen und zurückfahren (aus `/odom`) → Sitzposition, beim Verlassen bellen → Sitzen.

«Knochen ist nahe» ohne bekannte Distanz: Die Unterkante der Box liegt in den unteren 5 % des
Bildes, ~0.75 m vor der Kamera (`near_bottom_frac`). Bei gesetzter Kamerahöhe gilt stattdessen die Distanz `near_distance`.

**Was die Diagramme offen lassen** (umgesetzt, im Code mit «added» markiert, bitte prüfen):
* HIER und SUCH aus Sitzen/Liegen nehmen zuerst die Stehposition ein (Fahren im Sitzen?).
* Knochen beim Ausrichten/Anfahren 2 s nicht mehr gesehen → zurück zu Scannen.
* Nach Kopf senken 1 m ohne Kontakt → Kopf hoch, zurück zu Scannen (`touch_max_distance`).
* Beim Bellen nach dem Kontakt geht der Kopf wieder hoch.
* Keine 1-m-Schritte mehr über 5 m vom Start hinaus (Ende des Segments), dann wird bis zum
  2-min-Timeout weiter gescannt.
* Beim 2-min-Timeout setzt sich der Hund **dort, wo er ist** (wie im Diagramm: direkt → Sitzen),
  er fährt nicht zum Start zurück.
* «Befehl für Kunststück» ist die Geste Daumen hoch; ein Sprachmodell für «Kunststück» fehlt noch.
* «System ausschalten» kommt über das Topic `/system/shutdown` (z. B. von einem Taster oder per
  `ros2 topic pub --once /system/shutdown std_msgs/msg/Empty`). Mit `poweroff_command` fährt der Pi herunter.

**`command_coordinator` ohne Mikrocontroller:** schreibt alle Motorbefehle in die Log-Datei, steuert
Buzzer und LED, und meldet Befehle nach der berechneten Zeit als erledigt (MOVE: Distanz / 0.2 m/s,
TURN: Winkel / 1 rad/s, Haltung 2 s, Kopf 1 s, Brav 5 s, Kunststück 8 s; `config/core.yaml`).
Wenn `serial_uart` steht, kommen Erledigt-Meldung und `/odom` vom Mikrocontroller.

**Log-Dateien** in `~/pren_logs/`:

```
states_20261127_101500.log      10:15:03.120  state STEHEN -> SUCHE_DREHEN
                                10:15:09.402  bone found (4 hits)
                                10:15:12.880  gesture SITZ ignored in SUCHE_ANFAHREN
commands_20261127_101500.log    10:15:03.121  RECV  #14 TURN 3.142
                                10:15:03.121  MOTOR v=+0.000 w=+1.000
                                10:15:06.272  MOTOR v=+0.000 w=+0.000
                                10:15:06.272  DONE  #14 TURN +3.142 (3.15 s)
```

## Kamerabild in VLC ansehen

Während das Programm läuft, in einem zweiten Terminal auf dem Pi:

```bash
ros2 run robot_vision vlc_streamer
```

In VLC *Medien → Netzwerkstream öffnen*: `tcp://<PI-IP>:8888`. Der Node läuft nicht automatisch mit und
rechnet nur, solange jemand zuschaut (~20 % eines Kerns, 640×360 mit 10 fps, ein Zuschauer). Der Stream
hat kein Passwort: Jeder im selben Netzwerk kann ihn öffnen. Schritt für Schritt und Fehlersuche:
[Raspberry-introduction.md](Raspberry-introduction.md#kamerabild-in-vlc-ansehen).

## GPIO-Belegung (BCM)

| Node | Standard-Pin | Parameter |
|---|---|---|
| `bone_button_driver` | 17 | `gpio_pin` |
| `search_button_driver` | 26 | `gpio_pin` |
| `speaker_driver` (Buzzer) | 22 | `gpio_pin` |
| `led_driver` | 27 | `gpio_pin` |

Taster verbinden den Pin mit GND (interner Pull-up). **Pins an die tatsächliche Verdrahtung anpassen**,
z. B. `ros2 run robot_gpio search_button_driver --ros-args -p gpio_pin:=24`.

## Was wird wo verwendet

| Was | Wofür | Wo (Code) | Datei / Installation |
|---|---|---|---|
| **YOLO26n**, eigenes Training (Knochen, Pylon), ONNX 640×384 | Knochen- und Pylonen-Boxen | `robot_vision/bone_detector.py` | `robot_vision/models/bone_recognition_640x384.onnx` |
| **onnxruntime** (CPU) | führt YOLO ohne PyTorch/Ultralytics aus | `robot_vision/yolo_onnx.py` | pip `onnxruntime` |
| Kameramodell (75° diagonal) | Pixel → Winkel; optional Bodenprojektion | `GroundProjector` in `bone_detector.py` | `robot_vision/config/vision.yaml` |
| **MediaPipe Gesture Recognizer** | Handpunkte + `Open_Palm` / `Pointing_Up` / `Thumb_Up` | `robot_vision/gesture_detector.py` | `robot_vision/models/gesture_recognizer.task`, pip `mediapipe` |
| **MediaPipe Pose Landmarker (lite)** | Oberkörper-Box, Armrichtung | `gesture_detector.py`, `mediapipe_persons()` in `gesture_logic.py` | `robot_vision/models/pose_landmarker_lite.task` |
| Gesten-Logik aus `poc.py` | Entscheidung, Hysterese, Mehrheitsentscheid | `robot_vision/gesture_logic.py` | – |
| GStreamer + libcamera | Kamerabild | `robot_vision/camera_driver.py` | apt (OpenCV mit GStreamer) |
| **sounddevice** + SciPy (FIR-Tiefpass) | Mikrofon lesen (48 kHz), auf 16 kHz mono umrechnen | `robot_audio/microphone_driver.py` | pip `sounddevice`, apt `libportaudio2`, `python3-scipy` |
| **openWakeWord** (ONNX) + Silero-VAD | ein Modell pro Sprachbefehl, alle in einem `Model` | `robot_audio/voice_command_detector.py` | `robot_audio/models/{such,hier,brav,sitz}_de.onnx`, pip `openwakeword` |
| **gpiozero** + lgpio | Taster, LED, Buzzer | `robot_gpio/*.py` | apt `python3-gpiozero`, `python3-lgpio` |
| Eigene Nachrichten | Typen der Erkennungs-Topics und Audio | `robot_interfaces/msg/*.msg` | `rosidl_default_generators` |

## Installation auf dem Pi

```bash
sudo apt install ros-jazzy-cv-bridge ros-jazzy-tf2-ros ros-jazzy-rosidl-default-generators \
                 python3-opencv python3-numpy python3-scipy libportaudio2 \
                 python3-gpiozero python3-lgpio libgles2 libegl1 \
                 gstreamer1.0-libcamera gstreamer1.0-tools gstreamer1.0-plugins-good \
                 gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly
# libGLES/EGL: MediaPipe; GStreamer: Kamera und vlc_streamer
# pip-Pakete (Ubuntu 24.04 schützt das System-Python -> --break-system-packages
# oder ein venv mit --system-site-packages, aus dem auch colcon/ros2 gestartet wird)
pip install --break-system-packages onnxruntime mediapipe==0.10.18 sounddevice
# openwakeword hängt von tflite-runtime ab, das es für Python 3.12 nicht gibt -> ohne deps:
pip install --break-system-packages --no-deps openwakeword
pip install --break-system-packages scikit-learn tqdm requests
# einmalig: melspectrogram-, embedding- und VAD-Modell herunterladen
python3 -c "import openwakeword.utils as u; u.download_models()"
```

Hinweise:
* MediaPipe auf 0.10.18 lassen: Neuere Versionen (1.2.3) brauchen AES-Befehle, die dem Pi 4 fehlen, und
  stürzen beim Start ab.
* `numpy` muss < 2 bleiben, wenn `cv_bridge` aus apt kommt. Falls pip numpy 2 installiert:
  `pip install --break-system-packages "numpy<2"`.
* gpiozero braucht auf dem Pi 5 das Backend `lgpio` (RPi.GPIO funktioniert dort nicht).
  Der Benutzer muss Zugriff auf `/dev/gpiochip*` haben (Gruppe `gpio` oder `dialout`, je nach Image).
* Die pip-Pakete stehen nicht als rosdep-Schlüssel in den `package.xml` (nur als Kommentar);
  `rosdep install` installiert sie also nicht.

## Build und Start

```bash
cd ~/ros2_ws                            # dieses Repository
colcon build --symlink-install --packages-skip robot_sim    # der Simulator wird auf dem Pi nicht gebraucht
source install/setup.bash

ros2 launch robot_core robot.launch.py                   # ALLES: Erkennung + GPIO + Verhalten
ros2 launch robot_core robot.launch.py gpio:=false gestures:=false   # Teile weglassen
ros2 launch robot_vision perception.launch.py            # nur Kamera + Knochen + Gesten + Mikrofon + Sprache
ros2 launch robot_vision perception.launch.py debug:=true mic:=MV7
ros2 launch robot_audio voice.launch.py scores:=true      # nur Audio, mit Scores zum Einstellen
ros2 run robot_vision bone_detector --ros-args -p camera_height:=0.18

ros2 run robot_gpio search_button_driver
ros2 run robot_gpio bone_button_driver
ros2 run robot_gpio led_driver
ros2 run robot_gpio speaker_driver
ros2 run robot_core topic_debugger                       # zeigt alle Topics in der Konsole
ros2 run robot_vision frame_saver                        # Enter speichert ein Kamerabild in ~/saved_frames
```

Stürzt `camera_driver` ab oder liefert die Kamera 5 s lang kein Bild, startet ihn das Launch-File nach 2 s neu.

Prüfen:

```bash
ros2 topic echo /perception/gestures
ros2 topic echo /perception/voice_cmds
ros2 topic echo /perception/bone_position
ros2 topic echo /perception/voice_scores     # mit scores:=true, Reihenfolge SUCH HIER BRAV SITZ
ros2 topic hz /audio/raw                     # muss ~12.5 Hz sein (80 ms pro Nachricht)
ros2 topic pub --once /actuation/led_cmds std_msgs/String "data: blink"
ros2 run rqt_image_view rqt_image_view /perception/gesture_debug   # mit debug:=true
ros2 topic echo /robot_state                 # aktueller Zustand
tail -f ~/pren_logs/states_*.log ~/pren_logs/commands_*.log
```

## Simulator am PC (Windows, macOS, Linux)

Der ganze Roboter läuft am PC in einem Docker-Container mit einer Weboberfläche. Es läuft der
**unveränderte Roboter-Code**; ersetzt wird nur, was Hardware ist.

**Windows: Doppelklick auf `start_simulator.cmd`.** Das startet den Container (erster Start baut das
Image, ~10 min), öffnet die Kamera/Mikrofon-Brücke in einem eigenen Fenster «PREN Bruecke» und das GUI
im Browser. Kamera und Mikrofon sind nur an, solange ein Node auf «Echt» steht.

Ohne Skript (auch macOS/Linux):

```bash
docker compose up --build        # erster Start: Image bauen (~10 min), danach Sekunden
```

Dann im Browser **http://localhost:8080** öffnen. Beenden mit `docker compose down` (und das Brücken-Fenster schliessen).
Voraussetzung: Docker Desktop. Code-Änderungen in `src/` wirken sofort im Container (Bind-Mount);
nach einer Python-Änderung den Node im GUI kurz auf Ersatz und zurück auf «Echt» schalten, nach
neuen Dateien/Nachrichten den Container neu starten (er baut beim Start inkrementell).

**Was ersetzt wird:**

| Auf dem Roboter | Im Simulator |
|---|---|
| Mikrocontroller (Motoren, Encoder) via `serial_uart` | virtueller Mikrocontroller: führt `/motor_command` aus (Watchdog 0.5 s, Beschleunigung begrenzt), meldet gemessene Odometrie mit 3 % Fehler auf `/mcu/odom` |
| `camera_driver`, `microphone_driver` | `pc_bridge`: Laptop-Webcam und -Mikrofon (siehe unten) |
| Taster, LED, Buzzer (`robot_gpio`) | Knöpfe und Anzeigen im GUI; Knochen-Taster aus der Berührung im Spielfeld |
| echtes Spielfeld | Spielfeld wie im Demo: Startfeld, Suchsegment 1–5 m / 30°, Pylonen, Person |

**Schalter pro Node** (Spalte «Nodes»): «Echt» startet den echten Node als eigenen Prozess,
der Ersatz schaltet die passenden Knöpfe frei. «Log» zeigt die Ausgabe des Prozesses, inkl. `perf:`-Zeilen.

| Node | Echt | Ersatz |
|---|---|---|
| Gestenerkennung | `gesture_detector` mit der Laptop-Webcam | Knöpfe SITZ / PLATZ / AUF / Daumen hoch |
| Spracherkennung | `voice_command_detector` mit dem Laptop-Mikrofon | Knöpfe SUCH / HIER / BRAV / SITZ |
| Knochenerkennung | `bone_detector` mit der Laptop-Webcam (echter Knochen vor der Kamera) | «Simuliert»: Kameramodell auf dem Spielfeld (Sichtfeld, Reichweite, Aussetzer, Rauschen) |
| Knochen-Taster | – | «Simuliert»: Berührung im Feld · «Knopf»: von Hand |
| `state_coordinator` | Zustandsautomat | «Manuell»: einzelne `RobotCommand`s (MOVE, TURN, POSTURE, SIGNAL …) von Hand senden |
| `command_coordinator` | mit `odom_source: mcu` am virtuellen Mikrocontroller | «Manuell»: Mikrocontroller direkt fahren (Pfeile / WASD), LED und Buzzer schalten |

Ein graues **«aus»** neben einem Node heisst: der `state_coordinator` hat ihn im aktuellen Zustand
abgeschaltet. Das gilt auch für die Ersatz-Nodes: Gesten- und Sprach-Knöpfe sind dann durchgestrichen
und werden verworfen, und der simulierte `bone_detector` meldet nichts.

Im Spielfeld: Klick setzt den Knochen, Shift+Klick fügt einen hinzu. Braun = wahre Position,
blau = was der Roboter aus `/odom` glaubt (der Unterschied ist der Odometrie-Fehler), rot = Erkennungen.
**Neustart** stellt den Roboter ins Startfeld und startet `state_coordinator` und `command_coordinator` neu.

**Webcam und Mikrofon des Laptops** (für «Echt» bei Gesten, Sprache, Knochen). `start_simulator.cmd`
startet die Brücke schon; von Hand, z. B. mit einer anderen Kamera:

```bat
tools\pc_bridge.cmd                 :: Kamera 0 + Standard-Mikrofon
tools\pc_bridge.cmd --list          :: vorhandene Kameras/Mikrofone
tools\pc_bridge.cmd --camera 1 --preview
```

Beim ersten Start legt das Skript `tools\.venv-bridge` an (opencv-python, sounddevice, numpy).
Windows muss Desktop-Apps den Zugriff auf Kamera und Mikrofon erlauben (Einstellungen → Datenschutz).
Die Debug-Bilder der echten Erkennungs-Nodes erscheinen im GUI unter dem Spielfeld.

Logs (`states_*.log`, `commands_*.log`) landen im Ordner `logs/` des Repos.

**Wenn nichts reagiert** (das GUI zeigt die Ursache meist direkt an):

| Anzeige / Symptom | Ursache |
|---|---|
| Banner «state_coordinator wartet» | `command_coordinator` steht auf «Manuell»: zurück auf «Echt» |
| «⚠ kein Kamerabild / kein Mikrofon» beim Node | Brücke läuft nicht: `tools\pc_bridge.cmd` starten |
| «⚠ Kamerabild ist schwarz» | Kamera-Schieber geschlossen oder Kamera-Sperrtaste aktiv |
| «⚠ Mikrofon liefert Stille» | Mikrofon stummgeschaltet (Taste oder Windows), oder anderes Mikrofon wählen: `--list`, `--mic N` |
| Ereignis «Automat: … ignored in STEHEN» | Befehl ist in diesem Zustand laut Diagramm nicht erlaubt; die Zeile über den Taster-Knöpfen sagt, was gilt |
| Sprache: Balken bleiben unter der roten Schwelle | leiser/anders sprechen ändert viel; Schwellen in `src/robot_audio/config/voice.yaml` (`thresholds`) |
| Geste wird nicht stabil | Hand ~1.5 s ruhig halten (4 von 6 Bildern); SITZ: offene Hand vor der Brust, Schultern im Bild |

**Erkenntnis aus dem Simulator:** Eine geradeaus blickende Kamera auf 25 cm Höhe sieht den Boden erst
ab ~0.66 m. Deshalb gilt der Knochen als «nahe», wenn er im untersten 5 % des Bildes ist (~0.75 m), und
nach «Kopf senken» fährt der Hund bis zu 1 m blind weiter (`near_bottom_frac`, `touch_max_distance`).
Mit der echten Kamerahöhe neu prüfen: `docker compose run --rm --service-ports sim ros2 launch robot_sim sim.launch.py camera_height:=0.18`.

## Hardware-in-the-Loop: Raspberry Pi + Laptop

Die **echten Roboter-Nodes laufen auf dem Pi** (Pi-Kamera, MV7, Taster, LED, Buzzer, Erkennung,
`state_coordinator`, `command_coordinator`). Der **Laptop simuliert nur, was noch fehlt**: den
Mikrocontroller samt Roboterkörper, das Spielfeld und die Knochen; dazu das GUI. So lässt sich der
Pi mit echten Sensoren und echter Last testen, bevor Motoren und Mikrocontroller da sind.

```
Raspberry Pi (tools/pi_hil.sh)                          Laptop (start_simulator_hil.cmd <PI-IP>)
  camera_driver, microphone_driver, robot_gpio            simulator: virtueller Mikrocontroller,
  gesture_detector, voice_command_detector                  Spielfeld, Knochen-Erkennung + -Kontakt, GUI
  state_coordinator, command_coordinator (odom: mcu)
  Zenoh-Router  :7447  <──────── TCP ────────  Zenoh-Router im Container
        /motor_command  ──────────────────────────>  virtueller Mikrocontroller
        /mcu/odom, /perception/bone_*  <───────────  Simulation
        /robot_state, /rosout, Erkennungen  ──────>  GUI
```

Die Kommunikation ist normales ROS 2 über **Zenoh** (`rmw_zenoh`): je ein Router auf Pi und Laptop,
der Laptop verbindet sich per TCP auf Port 7447 des Pi. Zenoh überträgt nur Topics, die die andere
Seite abonniert; die Kamerabilder bleiben deshalb auf dem Pi.

**Einmalig auf dem Pi:** `sudo apt install ros-jazzy-rmw-zenoh-cpp`, dann den Workspace bauen.

**Start:**

```bash
bash tools/pi_hil.sh                 # auf dem Pi; zeigt am Anfang seine IP-Adressen an
```

```bat
start_simulator_hil.cmd 192.168.1.50 :: auf dem Laptop, IP des Pi
```

Das Laptop-Skript prüft zuerst, ob der Pi auf Port 7447 erreichbar ist, und öffnet dann das GUI.
Zurück zum reinen Laptop-Simulator: `start_simulator.cmd`.

**Im GUI** steht bei den Nodes der dritte Modus **«Auf dem Pi»**: Der Simulator startet und ersetzt den
Node dann nicht, er zeigt nur, ob er im Netz gefunden wird (grün/rot), seine `perf:`-Zeile und über
«Log» seine Ausgabe (aus `/rosout`). Unter den Nodes steht die Liste «Im Netz (Pi)». Voreinstellung:

| Node | Modus | Warum |
|---|---|---|
| Gesten-, Spracherkennung | Auf dem Pi | echte Pi-Kamera und MV7 |
| Knochenerkennung, Knochen-Taster | Simuliert | der Roboterkörper ist virtuell: die echte Pi-Kamera sieht den Raum, nicht das simulierte Feld |
| `state_coordinator`, `command_coordinator` | Auf dem Pi | |

Weiterhin möglich: Gesten/Sprache auf «Knöpfe» stellen (dann den Node auf dem Pi weglassen:
`bash tools/pi_hil.sh gestures:=false`, sonst warnt das GUI vor doppelten Befehlen), oder den echten
`bone_detector` auf dem Pi testen: `bash tools/pi_hil.sh bones:=true` und im GUI «Auf dem Pi».

**Voraussetzungen und Grenzen:**
* Pi und Laptop im selben Netz. Uni-/Firmen-WLANs blockieren oft Geräte untereinander, dann einen
  eigenen Router oder den Hotspot des Laptops verwenden.
* Beide Seiten nutzen `ROS_DOMAIN_ID=17` (setzen die Skripte).
* «Neustart» im GUI setzt nur die Simulation zurück; `state_`/`command_coordinator` auf dem Pi laufen
  weiter. Für einen sauberen Start `tools/pi_hil.sh` auf dem Pi neu starten.
* Debug-Bilder der Pi-Kamera werden nicht übertragen (zu gross fürs WLAN).

## Performance prüfen

In dieser Reihenfolge, vom schnellsten zum aufwendigsten Test:

**1. Benchmark ohne ROS und ohne Kamera (~1 min):** misst die reine Rechenzeit jedes Modells.

```bash
python3 tools/benchmark.py                       # nimmt das neueste Bild aus ~/saved_frames
python3 tools/benchmark.py --threads 2 --only yolo
```

Richtwerte: openWakeWord muss klar unter 80 ms pro Block liegen (sonst verpasst die Sprache Wörter).
Gesten: ~3 Bilder/s auf dem Pi 4 genügen für die 4-von-6-Abstimmung (~1.5 s halten). Für die Knochen reichen 2–5 Hz.
Auf dem Pi 4, jedes Modell allein: YOLO 640×384 ≈ 290 ms (3 Threads), Hände ≈ 190–280 ms, Pose ≈ 100 ms,
Sprache ≈ 24 ms.

**2. Alles zusammen laufen lassen** (`ros2 launch robot_core robot.launch.py`). Jeder
Erkennungs-Node schreibt alle 10 s eine Zeile:

```
[bone_detector]          perf: 2.6 Hz processed, 11 frames skipped | infer 381/414 ms | latency 497/584 ms
[gesture_detector]       perf: 3.5 Hz processed, 35 frames skipped | total 215/380 ms | hands 211/369 ms | pose 168/370 ms | latency 287/442 ms
[voice_command_detector] perf: 12.5 chunks/s (realtime 12.5), predict 25/40 ms of 80 ms, 0 dropped, backlog 0
```

* Die Knochen- und Gestenwerte oben sind auf dem Pi 4 gemessen und normal: ~2.5 Hz bei den Knochen, ~3.5 Hz
  bei Gesten mit Händen im Bild (bis 5 Hz ohne). `max_rate` ist nur die Obergrenze.
* **a/b ms** = Mittel / Maximum. Hände und Pose laufen gleichzeitig, `total` ist deshalb kleiner als die Summe.
* **frames skipped** ist normal: Die Kamera liefert 10 Bilder pro Sekunde, mehr als die Erkennung schafft.
* **latency** = Zeit von der Bildaufnahme bis zum Ergebnis (auch `ros2 topic delay /perception/bone_position`).
* Bei der Sprache müssen **chunks/s ≈ 12.5** und **dropped = 0** sein.

**3. System beobachten:** `htop` (CPU pro Prozess), `vcgencmd measure_temp` und `vcgencmd get_throttled`.
`throttled=0x0` ist gut, alles andere heisst Überhitzung oder zu schwaches Netzteil (Pi 4: 5.1 V / 3 A).

**Stellschrauben in `vision.yaml`, falls es nicht reicht:**
* Gesten schneller: `num_hands: 1` (ca. doppelt so schnell, kann aber an der ruhenden Hand hängen bleiben) oder
  `pose_every_n: 3`.
* Gesten zuverlässiger statt schneller: `enter_votes` erhöhen (mehr übereinstimmende Bilder nötig).
* Weniger Last: `max_rate` der Detektoren senken.
* Knochen: `num_threads: 3` ist auf dem Pi 4 gemessen am schnellsten. Ein 320er-Modell ist schneller, erkennt
  Knochen aber schlecht.
* Auflösung der Kamera nicht unter `capture_width: 1920` senken, sonst wird nur die Bildmitte verwendet.

## Modelle

| Datei | Herkunft |
|---|---|
| `robot_vision/models/bone_recognition_640x384.onnx` | `PythonProject/personenerkennung_abstandserkennung_objekterkennung/yolo/models/` (YOLO26n, Klassen Knochen/Pylon), exportiert mit `export_onnx.py --imgsz 640x384` |
| `robot_vision/models/gesture_recognizer.task` | MediaPipe, wie in `poc.py` |
| `robot_vision/models/pose_landmarker_lite.task` | `PythonProject/personenerkennung_abstandserkennung_objekterkennung/mediapipe/` |
| `robot_audio/models/{such,hier,brav,sitz}_de.onnx` | `PythonProject/spracherkennung/openwakeword/models/` |

Ein anderes Modell ohne Neubau: `-p model_path:=/pfad/zum/modell.onnx` (ein Dateiname ohne Pfad wird in `robot_vision/models` gesucht).
