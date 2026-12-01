# Verteilungssicht {#section-deployment-view}

## Roboter {#_infrastruktur_roboter}

Alle Nodes laufen auf dem **Raspberry Pi 4** (Ubuntu 24.04, ROS 2 Jazzy), Workspace `~/ros2_ws`.

```bash
cd ~/ros2_ws && colcon build --symlink-install --packages-skip robot_sim
ros2 launch robot_core robot.launch.py          # alle Nodes; Teile weglassen z. B. gestures:=false
```

| Rechner | Software | Hardware |
|---|---|---|
| Raspberry Pi 4 | alle ROS-2-Nodes, Modelle in `robot_vision/models`, `robot_audio/models` | Kamera (CSI), MV7+ (USB), GPIO (BCM): Such-Taster 23, Knochen-Taster 17, LED 27, Buzzer 22 |
| Mikrocontroller (Pico) | Motorregelung, Odometrie (Team ET) | Motoren, Encoder; Notfall-Taster trennt den Motorstrom |

## Simulator (Laptop) {#_infrastruktur_simulator}

```mermaid
flowchart LR
    subgraph Win["Windows-Laptop"]
        Browser["Browser<br/>localhost:8080"]
        Client["pc_bridge_client.py<br/>Webcam + Mikrofon"]
        subgraph Docker["Docker Desktop: Container pren-sim"]
            Sim["simulator + pc_bridge<br/>+ echte Roboter-Nodes"]
        end
    end
    Browser -- "HTTP 8080" --> Sim
    Client -- "TCP 5601 / 5602" --> Sim
```

* **Start:** `start_simulator.cmd` (baut beim ersten Mal das Image, startet Container, Brücke und Browser).
* Der Quellcode `src/` ist in den Container eingebunden: Python-Änderungen wirken nach einem
  Neustart des Nodes im GUI, ohne neues Image.
* Logs (`states_*.log`, `commands_*.log`) landen im Repo-Ordner `logs/`.

## Hardware-in-the-Loop: Raspberry Pi + Laptop {#_infrastruktur_hil}

Die echten Roboter-Nodes laufen auf dem Pi (echte Kamera, MV7+, Taster, LED, Buzzer, echte Last). Der
Laptop simuliert nur, was noch fehlt: Mikrocontroller samt Roboterkörper, Spielfeld und Knochen.

```mermaid
flowchart LR
    subgraph Pi["Raspberry Pi: tools/pi_hil.sh"]
        Nodes["Treiber, Erkennung,<br/>state_coordinator,<br/>command_coordinator (odom: mcu)"]
        RPi["Zenoh-Router :7447"]
    end
    subgraph Lap["Laptop: start_simulator_hil.cmd PI-IP"]
        RLap["Zenoh-Router<br/>(im Container)"]
        Sim["simulator<br/>virtueller Mikrocontroller,<br/>Spielfeld, Knochen, GUI"]
    end
    Nodes <--> RPi
    RLap -- "TCP 7447 (WLAN/LAN)" --> RPi
    Sim <--> RLap
```

| Richtung | Topics |
|---|---|
| Pi → Laptop | `/motor_command`, `/robot_state`, `/robot_command`, Erkennungen, `/perception/*_enable`, `/actuation/*`, `/rosout` |
| Laptop → Pi | `/mcu/odom`, `/perception/bone_position`, `/perception/bone_contact`, GUI-Knöpfe |

* ROS 2 läuft auf beiden Seiten mit **Zenoh** (`RMW_IMPLEMENTATION=rmw_zenoh_cpp`, `ROS_DOMAIN_ID=17`).
  Der Laptop-Router verbindet sich per TCP zum Pi; das funktioniert auch durch das NAT von Docker Desktop.
* Zenoh überträgt nur Topics, die die andere Seite abonniert: Kamerabilder bleiben auf dem Pi.
* Start: auf dem Pi `bash tools/pi_hil.sh` (startet den `bone_detector` nicht), auf dem Laptop
  `start_simulator_hil.cmd <PI-IP>`.
