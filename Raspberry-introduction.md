# Spickliste PREN-Roboter (Raspberry Pi)

Kurzanleitung für die Bedienung. Hintergründe stehen in der [README](README.md), der Aufbau der
Software in [software-architecture](software-architecture/README.md).

| Ich möchte ... | Abschnitt |
|---|---|
| den Roboter starten | [Verbinden](#verbinden), [Starten](#starten) |
| wissen, welche Befehle er versteht | [Bedienen](#bedienen) |
| sehen, was die Kamera sieht | [Kamerabild in VLC](#kamerabild-in-vlc-ansehen) |
| eine neue Version aufspielen | [Aktualisieren und bauen](#aktualisieren-und-bauen) |
| einen Fehler finden | [Prüfen](#prüfen-zweites-terminal), [Logs](#logs-und-performance), [Wenn etwas nicht geht](#wenn-etwas-nicht-geht) |
| ohne Roboter testen | [Simulator](#laptop-simulator), [Hardware-in-the-Loop](#hardware-in-the-loop) |

## Verbinden

Laptop und Pi müssen im gleichen Netzwerk sein:
```bash
ssh pren12@raspberrygruppe12
```
Wird der Name nicht gefunden, die IP-Adresse verwenden (auf dem Pi: `hostname -I`):
```bash
ssh pren12@<PI-IP>
```

* **Neuer Zugang:** den eigenen öffentlichen SSH-Key auf dem Pi in `~/.ssh/authorized_keys` eintragen.
* **Dateien bearbeiten:** in VS Code `F1` → *Remote-SSH: Connect to Host* → `pren12@<PI-IP>`.

ROS und der Workspace `~/ros2_ws` werden in jedem neuen Terminal automatisch geladen (`~/.bashrc`).

## Starten

1. Mikrofon (MV7+) **vor dem Start** einstecken. Ohne Mikrofon läuft alles ausser der Sprache.
2. Starten, mit Log-Datei:
```bash
ros2 launch robot_core robot.launch.py 2>&1 | tee ~/pren_logs/launch_$(date +%Y%m%d_%H%M).txt
```
3. Warten, bis `gesture_detector ready` erscheint und der Zustand `STEHEN` ist.

Beenden: Strg+C. Tracebacks mit `KeyboardInterrupt` sind dabei harmlos.

**Teile weglassen** (anhängen): `gpio:=false` `gestures:=false` `voice:=false` `bones:=false` `camera:=false`

**Weitere Optionen:** `mic:=MV7` (Teil des Mikrofon-Namens), `debug:=true` (Bilder mit eingezeichneter
Erkennung auf `/perception/*_debug`)

## Bedienen

Befehle gelten in den Grundpositionen Stehen, Sitzen und Liegen. In anderen Zuständen werden sie ignoriert.

| Befehl | Geste (ca. 1–1.5 s ruhig halten) | Sprache | Wirkung |
|---|---|---|---|
| SITZ | offene Hand vor der Brust, beide Schultern im Bild | «Sitz» | hinsetzen |
| PLATZ | Zeigefinger nach unten | – | hinlegen |
| AUF | Zeigefinger nach oben | – | aufstehen |
| Kunststück | Daumen hoch | – | Kunststück, danach stehen |
| HIER | – | «Hier» | 30 cm vor, wenden, zurück, wenden |
| BRAV | – | «Brav» | Brav machen, danach stehen |
| SUCH | – | «Such» oder Such-Taster | Knochen suchen |

* Um dieselbe Geste zu wiederholen, die Hand dazwischen ca. 1.5 s senken.
* **Suche:** 180° drehen, 3 s scannen, sonst 1 m vor und neu scannen. Nach 2 Minuten bricht sie ab.
  Den Fund meldet der Knochen-Taster, sobald der Roboter den Knochen berührt.
* Während der Suche sind Gesten und Sprache ausgeschaltet, ausserhalb der Suche die Knochenerkennung.

**Ausschalten** (aus jeder Grundposition; beendet das Verhalten, fährt den Pi aber nicht herunter):
```bash
ros2 topic pub --once /system/shutdown std_msgs/msg/Empty
```

**Pi herunterfahren**, bevor der Strom getrennt wird:
```bash
sudo poweroff
```

## Kamerabild in VLC ansehen

1. Das Programm muss laufen (siehe [Starten](#starten)), denn der Streamer braucht die Bilder der Kamera.
2. In einem zweiten Terminal auf dem Pi:
```bash
ros2 run robot_vision vlc_streamer
```
3. Warten, bis `vlc_streamer ready` erscheint.
4. Auf dem Laptop in VLC *Medien → Netzwerkstream öffnen* (Strg+N), Adresse eingeben, *Wiedergeben*:
```text
tcp://<PI-IP>:8888
```

Beenden: VLC schliessen, dann Strg+C auf dem Pi.

* Es kann nur **ein** Gerät zuschauen, ein neues ersetzt das bisherige.
* Der Stream (640×360, 10 fps) braucht ca. 20 % eines Kerns, ohne Zuschauer fast nichts.
* **Kein Passwort:** Jeder im selben Netzwerk kann zuschauen. Am Wettbewerb ausgeschaltet lassen.
* Bild stark verzögert: im VLC-Dialog unter *Mehr Optionen anzeigen* das *Caching* auf ca. 200 ms senken.
* Keine Verbindung: gleiche Netzwerke? Stimmt die IP (`hostname -I`)?
* Verbunden, aber kein Bild: läuft die Kamera? `ros2 topic hz /camera/image_raw`
* `OpenCV | GStreamer warning` beim Trennen ist harmlos.

**Einzelne Bilder speichern** (z. B. für neues Training): Enter speichert ein Bild in `~/saved_frames`.
```bash
ros2 run robot_vision frame_saver
```

## Aktualisieren und bauen

Immer in `~/ros2_ws`, nie im Home-Ordner. Der Simulator (`robot_sim`) wird auf dem Pi nicht gebraucht,
darum `--packages-skip robot_sim`. Programm vorher beenden.

**Neue Version holen und bauen:**
```bash
cd ~/ros2_ws && git pull && colcon build --symlink-install --packages-skip robot_sim && source install/setup.bash
```

**Komplett neu bauen, wenn etwas komisch ist:**
```bash
cd ~/ros2_ws && rm -rf build install log && colcon build --symlink-install --packages-skip robot_sim && source install/setup.bash
```

Wer auf dem Pi nur bestehende Python- oder Config-Dateien ändert, muss nicht bauen: Ein Neustart des
Programms reicht.

**Einstellungen:** `src/robot_vision/config/vision.yaml` (Kamera, Knochen, Gesten),
`src/robot_audio/config/voice.yaml` (Sprache), `src/robot_core/config/core.yaml` (Verhalten, Suche).

## Prüfen (zweites Terminal)

```bash
ros2 node list
```
```bash
ros2 topic echo /robot_state
```
```bash
ros2 topic hz /camera/image_raw
```
```bash
ros2 topic hz /audio/raw
```
```bash
vcgencmd measure_temp; vcgencmd get_throttled
```

## Logs und Performance

**Leistung** (jeder Detektor schreibt alle 10 s eine Zeile, solange er eingeschaltet ist):
```bash
grep -h "perf:" ~/pren_logs/launch_*.txt | tail -15
```
**Zustände und Befehle:**
```bash
cat ~/pren_logs/states_*.log
```
```bash
cat ~/pren_logs/commands_*.log
```
**Rechenzeit der Modelle einzeln messen** (Programm vorher beenden):
```bash
python3 ~/ros2_ws/tools/benchmark.py
```
**Alle Logs einpacken:**
```bash
tar czf ~/pren_test_$(date +%Y%m%d).tgz -C ~ pren_logs
```

**Richtwerte im ganzen Programm (Pi 4):**

| Wert | Normal |
|---|---|
| Kamera | ~10 Hz |
| Audio | ~12.5 Hz |
| Gesten | ~3.5 Hz mit Händen im Bild, bis 5 Hz ohne |
| Knochen (nur während der Suche) | ~2.5 Hz |
| Sprache | 0 dropped |
| Temperatur | unter 65 °C |
| `get_throttled` | `throttled=0x0` |

`frames skipped` ist normal: Die Kamera liefert mehr Bilder, als die Erkennung verarbeiten kann.

## Wenn etwas nicht geht

| Symptom | Ursache / Lösung |
|---|---|
| `camera_driver ... process has died` | Bekannter Fehler in libcamera. Der Node startet nach 2 s von selbst neu |
| `camera_driver` startet immer wieder neu | Kamera nicht erkannt oder noch von einem anderen Programm belegt: Kabel prüfen, altes Programm beenden, Pi neu starten |
| `PDAF data in unsupported format` | Harmlos, solange Bilder kommen |
| `Failed to open audio stream` | Mikrofon nicht gefunden: einstecken und Programm neu starten |
| `... ignored in <Zustand>` | Befehl erkannt, in diesem Zustand aber nicht erlaubt |
| Geste wird nicht erkannt | Oberkörper, Schultern und Hand ganz ins Bild, Hand ruhig halten, Kamera nicht bewegen |
| Taster reagiert nicht | Im Terminal muss `Button pressed` erscheinen. Verkabelung prüfen (siehe unten) |
| Alles sehr langsam, `get_throttled` nicht `0x0` | Unterspannung oder zu heiss: Netzteil mit 5.1 V / 3 A, Kühlung |
| `No executable found` / `package not found` | Neu bauen und `source ~/ros2_ws/install/setup.bash` |

## Verkabelung

| Bauteil | GPIO (BCM) | Pin der Stiftleiste |
|---|---|---|
| Such-Taster | 26 | 37 |
| Knochen-Taster | 17 | 11 |
| Buzzer | 22 | 15 |
| LED | 27 | 13 |

Die Taster verbinden den Pin mit GND (z. B. Pin 9 oder 39). Übersicht aller Pins: `pinout` auf dem Pi eingeben.

**UART zum Pico:** RX des Pi an TX des Pico und umgekehrt, GND mit GND verbinden.

**Jog-Mode** (Motoren von Hand testen, ohne ROS): Der eingegebene Text wird über UART an den Pico gesendet.
```bash
source ~/test_venv/bin/activate && cd ~/"testing not ROS" && python jog_mode.py
```

## Laptop-Simulator

Windows, Docker Desktop muss laufen. Im Repo-Ordner:

| | |
|---|---|
| `start_simulator.cmd` | Simulator + Kamera/Mikrofon-Brücke + Browser |
| http://localhost:8080 | Oberfläche |
| `tools\pc_bridge.cmd` | Laptop-Webcam und -Mikrofon von Hand starten |
| `docker compose down` | Beenden |

Meldet der Simulator `cannot import name 'EventsExecutor'`, ist das Docker-Image zu alt:
```powershell
docker compose build --pull --no-cache
```

## Hardware-in-the-Loop

Echte Nodes auf dem Pi, Spielfeld und Mikrocontroller simuliert auf dem Laptop. Beide brauchen den
gleichen Stand des Repos und müssen sich im Netz erreichen (Uni-WLAN blockiert das oft: eigener Router
oder Laptop-Hotspot).

**Einmalig auf dem Pi:**
```bash
sudo apt install ros-jazzy-rmw-zenoh-cpp
```

**1. Auf dem Pi** (zeigt am Anfang die IP-Adresse):
```bash
bash ~/ros2_ws/tools/pi_hil.sh 2>&1 | tee ~/pren_logs/hil_$(date +%Y%m%d_%H%M).txt
```
Optionen wie beim [Starten](#starten) anhängen. Die Knochen kommen vom simulierten Feld; mit
`bones:=true` läuft zusätzlich die echte Knochenerkennung.

**2. Auf dem Laptop** (im Repo-Ordner, Docker Desktop läuft):
```powershell
.\start_simulator_hil.cmd <PI-IP>
```
Danach öffnet sich http://localhost:8080. Verbindung prüfen: `Test-NetConnection <PI-IP> -Port 7447`.

**Beenden:** Laptop `docker compose down`, Pi Strg+C.

**Prüfen auf dem Pi** im zweiten Terminal: zuerst diese Zeile, sonst sieht man die Nodes nicht.
```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=17
```

**«Neustart» im GUI** setzt nur das simulierte Feld zurück. Für einen sauberen Neustart auf dem Pi
Strg+C, `pi_hil.sh` neu starten, dann im GUI «Neustart».
