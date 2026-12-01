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

## Erkennung je Zustand {#_erkennung_je_zustand}

Der Pi 4 schafft YOLO (Knochen) und MediaPipe (Gesten) nicht gleichzeitig in brauchbarer Bildrate.
Darum schaltet `state_coordinator` bei jedem Zustandswechsel nur die Erkennung ein, die der neue
Zustand braucht (`perception_for()` in `dog_fsm.py`):

| Zustände | Gesten | Sprache | Knochen |
|---|---|---|---|
| Startzustand, Grundpositionen (Stehen, Sitzen, Liegen), Positionswechsel dazwischen | an | an | aus |
| Such-Vorgang: Drehen, Scannen, 1 m vor, ausrichten, anfahren, Kopf senken, bis zur Berührung | aus | aus | **an** |
| Such-Vorgang ab Bellen (Rückweg, hinsetzen), Abbruch nach 2 min | aus | aus | aus |
| HIER, Brav, Kunststück, Ausschalten | aus | aus | aus |

* Am Verhalten ändert das nichts: der Automat ignoriert Befehle ausserhalb der Grundpositionen ohnehin.
* Die Knochenerkennung startet schon beim Drehen um 180°, damit sie beim ersten Scannen Bilder liefert.
* Ein Detektor im Zustand «aus» hat kein Kamera-Abo mehr (keine Bildkopien, keine Rechenzeit), sein
  Modell bleibt aber geladen; beim Einschalten ist er mit dem nächsten Bild bereit. Die Gesten-
  Entprellung und der Audio-Puffer starten dann leer, damit keine alte Geste oder kein altes Wort
  nachwirkt.
* Die Signale sind «latched»: ein später gestarteter Detektor erhält sofort den aktuellen Stand.
* `switch_perception: false` in `core.yaml` lässt alle Detektoren immer eingeschaltet (zum Testen).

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
    Note over S: SUCH → Knochen an, Gesten + Sprache aus
    S-->>B: /perception/bone_enable true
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
    S-->>B: /perception/bone_enable false
    S->>C: TURN zum Start, MOVE Distanz (aus /odom)
    S->>C: POSTURE SIT, SIGNAL BARK
    Note over S: Sitzen → Gesten + Sprache wieder an
```

Der Rückweg wird aus der Odometrie berechnet (`/odom`, Ursprung = Startfeld). Seine Genauigkeit hängt
direkt an der Odometrie des Mikrocontrollers.

## Szenario 3: Simulator, ein Node wird ersetzt {#_szenario_simulator}

1. Im GUI wird «Gestenerkennung» von **Echt** auf **Knöpfe** gestellt.
2. Die Prozess-Steuerung stoppt den Prozess `gesture_detector`; die Knöpfe SITZ/PLATZ/AUF/Daumen hoch
   werden aktiv.
3. Ein Klick auf «SITZ» publiziert eine `Gesture`-Nachricht auf `/perception/gestures`, genau wie der
   echte Node. Der `state_coordinator` merkt keinen Unterschied.
