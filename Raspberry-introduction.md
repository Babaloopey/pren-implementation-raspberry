


# Spickliste PREN-Roboter

**Verbinden**
```bash
ssh pren12@<ip-adresse>
```

Gleiches Netzwerk wie Raspbi dann ssh pren12@raspberrygruppe12

Für neuen Zugang: SSH-Key nach Raspberry rüberkopieren

## Bauen (immer in `~/ros2_ws`, nie im Home-Ordner)
Auf dem Pi wird der Simulator (`robot_sim`) nicht gebraucht, darum immer mit `--packages-skip robot_sim`.

**Branch wechseln** (HIL und Erkennung je Zustand sind auf `feature/perception-enable`):
```bash
cd ~/ros2_ws && git fetch && git checkout feature/perception-enable
```

**Nach `git pull` mit neuen Dateien, Configs oder Nachrichten:**
```bash
cd ~/ros2_ws && git pull && colcon build --symlink-install --packages-skip robot_sim && source install/setup.bash
```

**Komplett neu bauen, wenn etwas komisch ist:**
```bash
cd ~/ros2_ws && rm -rf build install log && colcon build --symlink-install --packages-skip robot_sim && source install/setup.bash
```

Bei reinen Python-Änderungen reicht ein Neustart.

## Starten
**Alles:**
```bash
ros2 launch robot_core robot.launch.py
```

**Mit Log-Datei:**
```bash
ros2 launch robot_core robot.launch.py 2>&1 | tee ~/pren_logs/launch_$(date +%Y%m%d_%H%M).txt
```

**Teile weglassen:** `gpio:=false` `gestures:=false` `voice:=false` `bones:=false` `camera:=false`

**Weitere Optionen:** `mic:=MV7` `debug:=true`

Beenden: Strg+C. Tracebacks mit `KeyboardInterrupt` sind dabei harmlos.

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

**Abschalten (aus jeder Grundposition: Stehen, Sitzen, Liegen):**
```bash
ros2 topic pub --once /system/shutdown std_msgs/msg/Empty
```

## Logs und Performance
```bash
grep -h "perf:" ~/pren_logs/launch_*.txt | tail -15
```
```bash
cat ~/pren_logs/states_*.log
```
```bash
cat ~/pren_logs/commands_*.log
```
```bash
python3 ~/ros2_ws/tools/benchmark.py
```

**Alle Logs einpacken:**
```bash
tar czf ~/pren_test_$(date +%Y%m%d).tgz -C ~ pren_logs
```

**Richtwerte:**

| Wert | Gut |
|---|---|
| Kamera | ~30 Hz |
| Audio | ~12.5 Hz |
| Gesten | ≥ 10 Hz processed |
| Sprache | 0 dropped |
| `get_throttled` | `throttled=0x0` |

## Laptop-Simulator (Windows, Docker Desktop muss laufen)

| | |
|---|---|
| `start_simulator.cmd` | Simulator + Brücke + Browser |
| `tools\pc_bridge.cmd` | Laptop-Webcam und -Mikrofon von Hand |
| `docker compose down` | Beenden |
| http://localhost:8080 | GUI |

## Hardware-in-the-Loop (Branch `feature/perception-enable`)
Echte Nodes auf dem Pi, Spielfeld und Mikrocontroller simuliert auf dem Laptop. Pi und Laptop
müssen im gleichen Netz sein und sich gegenseitig erreichen (Uni-WLAN blockiert das oft:
eigener Router oder Laptop-Hotspot). Beide auf demselben Branch.

**Einmalig auf dem Pi:**
```bash
sudo apt install ros-jazzy-rmw-zenoh-cpp
```
Danach bauen wie oben (ohne `robot_sim`).

**1. Auf dem Pi starten** (startet Zenoh-Router + alle Nodes, zeigt am Anfang die IP-Adresse):
```bash
bash ~/ros2_ws/tools/pi_hil.sh
```

**Mit Log-Datei:**
```bash
bash ~/ros2_ws/tools/pi_hil.sh 2>&1 | tee ~/pren_logs/hil_$(date +%Y%m%d_%H%M).txt
```

Standard im HIL: `odom_source:=mcu` und `bones:=false` (Knochen kommen vom simulierten Feld).
Echte Knochenerkennung auf dem Pi zusätzlich: `bash ~/ros2_ws/tools/pi_hil.sh bones:=true`.
Weitere Optionen wie oben (`gestures:=false`, `voice:=false`, ...) einfach anhängen.

**2. Auf dem Laptop** (Windows, Docker Desktop läuft, im Repo-Ordner):
```powershell
Test-NetConnection <PI-IP> -Port 7447
```
```powershell
.\start_simulator_hil.cmd <PI-IP>
```
z. B. `.\start_simulator_hil.cmd 10.175.211.138`. Danach öffnet sich http://localhost:8080.
Beenden auf dem Laptop: `docker compose down`, auf dem Pi: Strg+C.

**Prüfen auf dem Pi im zweiten Terminal** (im HIL nötig, sonst sieht man die Nodes nicht):
```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=17
```
Danach funktionieren die Befehle aus «Prüfen» (`ros2 node list`, `ros2 topic hz ...`).

**Neustart im GUI** setzt nur das simulierte Feld zurück, nicht die Nodes auf dem Pi. Für einen
sauberen Neustart zuerst auf dem Pi Strg+C und `pi_hil.sh` neu starten, dann im GUI «Neustart».


auf Raspberry `pinout` eingeben, um Zuweisungen zu sehen. Rx von Pi an Tx von Pico: Receiver zu Transponder. Ground Pin zu Ground Pin verbinden pi zu pico. Sonst Steckerplan googlen.

Jog-Mode:
source ~/test_venv/bin/activate && cd ~/"testing not ROS" && python jog_mode.py

-> danach String eingeben, der über UART an den Pico gesendet wird.

Zugriff auf Dateisystem:
F1 in VsCode. Dann remote-ssh. Dann ssh-connection iengeben
