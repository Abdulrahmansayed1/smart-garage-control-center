# Smart Garage Control Center

An autonomous garage access system: a camera reads the license plate of the car at the gate, a Python server checks it against a list of authorized plates, and an ESP32 controller opens the gate, runs a ventilation fan and beeps a buzzer. Everything runs on the local Wi-Fi network, with no cloud service involved.

> **This is a team project.** It was designed and built by a 10-person student team for the **Embedded Systems** course at **Minya National University**.
>
> This repository publishes the **team's ESP32 firmware**, its build configuration and photos of the hardware. **My part of the project was the hardware wiring and part of the ESP32 firmware** (Abdulrahman Sayed Khalaf). The firmware here is the team's final version, not my work alone. The Android camera setup, the Python AI server and the web dashboard were other members' parts; they are described below so the firmware makes sense, but their code is not included here.

## Team

The ten members of the team, as listed in the project deck:

1. Hamza Mohamed Mahmoud
2. Mohamed Adel Ahmed Mohamed
3. **Abdelrahman Sayed Khalafallah Kamel** (me: hardware wiring and part of the firmware)
4. Maviel Emad Morris Ramzy
5. Pierre Atef William Kamel
6. Madonna Milad Adly Abdallah
7. Jessica Atef Wahba Ibrahim
8. Abdelrahman Moamen Mohamed Abdelfattah
9. Sandy Mary Barsoum Kamel
10. Heba Ahmed Madi

## Photos

![The team in the lab with the cardboard model](images/team-photo.jpg)

*The team in the lab, with the model.*

| | |
|---|---|
| ![Cardboard garage model with the control box beside it](images/garage-model.jpg) | ![Wiring inside the control box](images/wiring-inside-box.jpg) |
| The cardboard model: the gate with its two TT motors and the control box next to it. | Inside the control box: ESP32, L298N driver, relay, breadboard and the wiring. |

## What the system does

1. **Presence.** The HC-SR04 ultrasonic sensor sees a car closer than 17 cm. The ESP32 sets `vehicle_detected` and increments `event_id`.
2. **Capture.** The Python server polls `GET /status` every 0.4 s, notices the new `event_id`, and asks the Android phone (IP Webcam) for a snapshot.
3. **Recognize.** YOLOv8 finds the plate, the crop is enlarged 3x, and EasyOCR reads it with an A-Z / 0-9 allowlist.
4. **Authorize.** The text is normalized (uppercase, symbols removed) and compared exactly with `authorized_plates.txt`.
5. **Act.** On a match the server calls `GET /open`: the gate opens for 2 s, waits 4 s, closes for 2 s, and the fan runs for 15 s. With no match the gate stays closed.

### The safety rule

The ultrasonic sensor is a **trigger only**. It never opens the gate. A person, an animal or a box in front of the sensor only produces an event; only a plate match from the server can send `/open`. The firmware enforces this in `updateUltrasonic()` (look for the `// SAFETY` comment).

## The four parts

| Part | Role | Who built it |
|---|---|---|
| ESP32 NodeMCU-32S, Arduino framework / PlatformIO | The "hands": gate motors, fan relay, buzzer, ultrasonic sensor, HTTP API | Team firmware (this repository). My part: the wiring and part of the firmware |
| Android phone running IP Webcam | The "eyes": snapshot at `http://PHONE_IP:8080/shot.jpg` | Another team member |
| Python FastAPI server (YOLOv8 + EasyOCR) | The "brain": polling, plate recognition, authorization | Another team member |
| Web dashboard (FastAPI + JavaScript) | Live telemetry, plate list editor, manual gate and fan controls, serial monitor | Another team member |

## Repository contents

```
src/main.cpp              ESP32 firmware (Arduino framework, PlatformIO)
platformio.ini            build configuration for the esp32dev board
secrets.h.example         template for the Wi-Fi credentials header
images/                   photos of the team, the model and the wiring
```

### Building

1. Copy `secrets.h.example` to `secrets.h` and put your own Wi-Fi name and password in it. `secrets.h` is in `.gitignore`; never commit it.
2. Build and upload with PlatformIO: `pio run -t upload`, then `pio device monitor` at 115200 baud.

The serial monitor doubles as a small command line: `STATUS`, `OPEN`, `CLOSE`, `FAN_ON`, `FAN_OFF`, `HELP`. Typing `OPEN` there starts the full automatic cycle (including the fan), the same as the server's `/open`.

## Hardware and pins

| Component | Signal | GPIO |
|---|---|---|
| L298N motor driver | ENA (PWM) | 25 |
| | IN1 / IN2 | 26 / 27 |
| | ENB (PWM) | 32 |
| | IN3 / IN4 | 33 / 14 |
| HC-SR04 ultrasonic | TRIG | 4 |
| | ECHO (through a voltage divider) | 18 |
| Fan relay (active LOW) | control | 16 |
| Active buzzer | control | 23 |

- **Voltage divider on ECHO.** The HC-SR04 answers with 5 V, but ESP32 pins take 3.3 V. A 1 k + 2 k divider gives 5 V x 2 / (1 + 2) = about 3.3 V.
- **Two motors, opposite wiring.** The motors face each other on the gate, so they have to turn in opposite electrical directions to push the gate the same way. `INVERT_MOTOR_DIRECTION` flips both at once if the gate moves the wrong way.
- **Remove the ENA/ENB jumpers** on the L298N. If they stay in place the enable pins are held HIGH and PWM speed control does nothing.
- **PWM.** 1 kHz, 8-bit resolution. A short strong kick (duty 210 for 80 ms) breaks the static friction of the TT motors, then the duty drops to 145 for smooth, quieter travel.

## Gate timing

| Command | Sequence | Fan |
|---|---|---|
| Automatic `/open` (after a plate match) | OPENING 2 s (backward) -> OPEN 4 s -> CLOSING 2 s (forward) -> IDLE | ON for 15 s |
| Manual open (`?manual=1`) | OPENING 2 s -> IDLE | not touched |
| Manual `/close` | CLOSING 2 s -> IDLE | not touched |

- The gate is a four-state machine: `IDLE`, `OPENING`, `OPEN`, `CLOSING`. A command that arrives while the gate is moving is ignored, which protects the motors and the gate.
- Everything is timed with `millis()`, never `delay()`, so the ESP32 keeps answering HTTP while the gate moves.
- While the gate moves, the buzzer toggles every 250 ms like a reverse-parking warning, and it is silent otherwise.
- The ultrasonic sensor is paused while the motors run, because `pulseIn()` can block for up to 20 ms and would blur the 2 s timing.
- Sensor filtering: readings outside 1.5-300 cm are rejected, the last 5 samples are reduced with a median, a detection has to repeat twice, and there is hysteresis (detect below 17.0 cm, clear at or above 18.5 cm).

## HTTP API

The ESP32 runs a `WebServer` on port 80.

| Method | Path | Effect |
|---|---|---|
| GET | `/status` | JSON telemetry |
| GET, POST | `/open` | Automatic cycle: open, hold, close, plus the 15 s fan |
| GET, POST | `/open?manual=1` | Manual open only (2 s, no fan, no auto-close). A JSON body with `"manual":true` works the same way |
| GET, POST | `/close` | Close for 2 s |
| GET, POST | `/fan/on` | Fan on, no timer |
| GET, POST | `/fan/off` | Fan off, cancels any running timer |

`GET /status` returns:

```json
{
  "vehicle_detected": false,
  "car_detected": false,
  "event_id": 0,
  "state": "IDLE",
  "gate_state": "IDLE",
  "distance_cm": 42.10,
  "fan_on": false,
  "fan_manual": false,
  "fan_remaining_sec": 0,
  "wifi_rssi": -61,
  "ip": "192.168.1.42"
}
```

`state` and `gate_state` carry the same value; `vehicle_detected` and `car_detected` do too. The duplicates are there for older versions of the dashboard.

## Known limitations

These are the limitations the team documented in the project report, not guesses:

- **Local network only.** The ESP32 endpoints and the dashboard have no password, so anyone on the same Wi-Fi can call `/open`. Authentication is not implemented.
- **One camera, one ultrasonic sensor.** There is no obstacle detection while the gate is closing.
- **OCR depends on the conditions.** Lighting, camera angle and plate condition all affect recognition.
- **Exact matching only.** One wrong OCR character rejects a valid plate; there is no fuzzy matching, because a close-but-wrong plate must not open the gate.
- **Timed movement, no limit switches.** The firmware drives the gate for a fixed 2 s and has no way to know the real position of the gate.
- **No temperature control in this firmware.** The project report describes a DHT11 on GPIO 19 and mentions temperature-based fan control, but this firmware has no DHT11 code and `/status` reports no temperature. The fan runs on an authorized entry and on manual commands only.
- **Pin note.** The wiring figure in the report shows TRIG on GPIO 5; the firmware uses GPIO 4, and GPIO 4 is what the working build uses.

No accuracy, speed or reliability figures are claimed anywhere in this repository. None were measured under controlled conditions, so none are published.
