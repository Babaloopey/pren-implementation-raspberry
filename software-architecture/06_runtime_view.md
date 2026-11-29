# Laufzeitsicht {#section-runtime-view}

## Zustandsdiagramm {#_zustandsdiagramm}

![Zustandsdiagramm des Hunde-Roboters](images/state-diagram.svg)

*Quelle: [`State Diagram.drawio`](State%20Diagram.drawio), umgesetzt in
`src/robot_core/robot_core/dog_fsm.py`.*

**So liest man das Diagramm:** Jeder Kasten ist ein Zustand, darunter seine Aktion: `entry` beim
Eintreten (meist «Ton + LED» als Quittierung), `exit` beim Verlassen, `do` solange der Zustand aktiv
ist. Pfeile sind Übergänge, beschriftet mit dem Auslöser (Befehl, Ereignis oder Zeitlimit). Der Kreis
ist der Start, der schwarze Punkt das Ende. Die gelben Notizen ergänzen, was der Code zusätzlich macht.

Das Bild hat drei Teile, von oben nach unten:

* **Hunde-Roboter:** Startzustand → Grundpositionen; von dort HIER (30 cm vor, 180°, 30 cm vor, 180°),
  SUCH / Such-Taster → Such-Vorgang → Sitzen; BRAV und Kunststück (Daumen hoch) → danach Stehen;
  System ausschalten. Alle diese Befehle gelten in jeder Grundposition.
* **Grundpositionen:** Stehen, Sitzen, Liegen, gewechselt über SITZ (Geste/Sprache), PLATZ und AUF
  (Geste). Jeder Wechsel quittiert mit Ton + LED.
* **Such-Vorgang:** Drehen 180° → Scannen (2 s) → ausrichten → anfahren → Kopf senken → bis zur
  Berührung vorfahren → bellen → zum Start drehen → zurückfahren → hinsetzen (beim Verlassen bellen).
  Nicht gefunden: 1 m vor und neu scannen. Nach 2 Minuten: an Ort hinsetzen.

Befehle ausserhalb der Grundpositionen (z. B. während der Suche) werden ignoriert und geloggt.

## Szenario 1: Geste erkennen und quittieren {#_szenario_geste}

```mermaid
sequenceDiagram
    participant Cam as camera_driver
    participant G as gesture_detector
    participant S as state_coordinator
    participant C as command_coordinator
    participant MCU as Mikrocontroller
    participant HW as LED / Buzzer
    Cam->>G: /camera/image_raw (30 fps)
    Note over G: Geste in 6 von 10 Bildern
    G->>S: /perception/gestures: SITZ
    Note over S: STEHEN → SITZPOSITION_EINNEHMEN
    S->>C: RobotCommand SIGNAL ACK
    C->>HW: led on, beep
    S->>C: RobotCommand #7 POSTURE SIT
    C->>MCU: /motor_command posture=SIT
    C-->>S: CommandStatus #7 SUCCEEDED (nach Zielposition)
    Note over S: → SITZEN
```

## Szenario 2: Knochen suchen {#_szenario_suche}

```mermaid
sequenceDiagram
    participant B as bone_detector
    participant S as state_coordinator
    participant C as command_coordinator
    participant MCU as Mikrocontroller
    participant T as bone_button_driver
    S->>C: TURN 180° (wartet auf CommandStatus)
    loop Scannen 2 s
        B->>S: /perception/bone_position (bearing, score)
    end
    Note over S: Knochen in ≥ 3 Bildern → ausrichten
    loop solange |bearing| > 4°, danach anfahren
        B->>S: bearing
        S->>C: VELOCITY (v, w)
        C->>MCU: /motor_command
    end
    Note over S: Knochen am unteren Bildrand = nahe
    S->>C: HEAD DOWN, dann VELOCITY langsam
    T->>S: /perception/bone_contact true
    S->>C: STOP, SIGNAL BARK, HEAD UP
    S->>C: TURN zum Start, MOVE Distanz (aus /odom)
    S->>C: POSTURE SIT, SIGNAL BARK
```

Der Rückweg wird aus der Odometrie berechnet (`/odom`, Ursprung = Startfeld). Seine Genauigkeit hängt
direkt an der Odometrie des Mikrocontrollers.

## Szenario 3: Simulator, ein Node wird ersetzt {#_szenario_simulator}

1. Im GUI wird «Gestenerkennung» von **Echt** auf **Knöpfe** gestellt.
2. Die Prozess-Steuerung stoppt den Prozess `gesture_detector`; die Knöpfe SITZ/PLATZ/AUF/Daumen hoch
   werden aktiv.
3. Ein Klick auf «SITZ» publiziert eine `Gesture`-Nachricht auf `/perception/gestures`, genau wie der
   echte Node. Der `state_coordinator` merkt keinen Unterschied.
