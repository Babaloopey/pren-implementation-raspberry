# Kontextabgrenzung {#section-context-and-scope}

## Fachlicher Kontext {#_fachlicher_kontext}

```mermaid
flowchart LR
    P([Person / Schiedsrichter]) -- "Gesten, Sprachbefehle" --> R[Hunde-Roboter<br/>Software auf dem Raspberry Pi]
    T([Team]) -- "Such-Taster, Einschalten" --> R
    K([Knochen im Suchfeld]) -- "wird gesehen und berührt" --> R
    R -- "Quittierung: Ton + LED, Bellen" --> P
    R -- "Fahren, Haltung, Kopf" --> M[Mikrocontroller<br/>Motoren]
    N([Notfall-Taster]) -. "trennt Motorstrom (Hardware)" .-> M
```

| Partner | Eingabe an den Roboter | Ausgabe vom Roboter |
|---|---|---|
| Person / Schiedsrichter | Gesten SITZ, PLATZ, AUF, Daumen hoch (Kunststück); Wörter HIER, BRAV, SITZ, SUCH | Quittierung (Buzzer + LED), Bewegung, Haltung |
| Team | Such-Taster, Einschalten / Ausschalten | – |
| Knochen | Kamerabild, Berührung (Knochen-Taster) | Fundmeldung (Bellen) |
| Mikrocontroller | gemessene Odometrie | Fahrbefehle, Haltung, Kopf, Verhalten |

## Technischer Kontext {#_technischer_kontext}

| Schnittstelle | Technik | Software-Seite |
|---|---|---|
| Kamera | CSI, libcamera / GStreamer, 1280×720 | `camera_driver` → `/camera/image_raw` |
| Mikrofon | USB, 48 kHz | `microphone_driver` → `/audio/raw` (16 kHz) |
| Taster, LED, Buzzer | GPIO (gpiozero/lgpio) | `robot_gpio`-Treiber |
| Mikrocontroller | UART 115200 Baud | `serial_uart` (geplant) ↔ `/motor_command`, `/mcu/odom` |
| Simulator-GUI | Browser, HTTP Port 8080 (nur am Laptop) | `robot_sim/simulator` |
