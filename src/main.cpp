/*
 * Smart Garage Control Center — ESP32 NodeMCU-32S (V1.3) Production Firmware
 * Framework: Arduino (PlatformIO)
 *
 * Pinout & Hardware Architecture:
 *  - L298N Dual TT Motors (Hardware PWM via LEDC, reversed electrical polarity for aligned motion):
 *      ENA = GPIO 25, IN1 = GPIO 26, IN2 = GPIO 27
 *      ENB = GPIO 32, IN3 = GPIO 33, IN4 = GPIO 14
 *  - Exact Gate Timing (Ultrasonic paused during motor travel for +/-2ms timing precision):
 *      - Autonomous /open : 2s BACKWARD (OPENING) -> 4s WAIT (OPEN) -> 2s FORWARD (CLOSING) -> IDLE
 *      - Manual /open     : 2s BACKWARD (OPENING) -> stops IDLE
 *      - Manual /close    : 2s FORWARD  (CLOSING) -> stops IDLE
 *  - Ventilation Fan Relay (GPIO 16, Active LOW: LOW=ON, HIGH=OFF):
 *      - Automatically turns ON for 15 seconds as soon as the garage opens (/open) in auto mode.
 *      - Independent manual control via HTTP /fan/on and /fan/off (no temperature sensor dependency).
 *  - HC-SR04 Ultrasonic Sensor (TRIG = GPIO 4, ECHO = GPIO 18 via voltage divider):
 *      - Threshold < 17.0 cm detects vehicle, >= 18.5 cm clears (filters 0.2-0.5 cm glitches).
 *      - TRIGGER ONLY -> NEVER opens the gate directly!
 *  - Active Buzzer (GPIO 23) -> intermittent reverse-parking beep during OPENING / CLOSING.
 *  - HTTP Endpoints:
 *      GET  /status   -> JSON telemetry
 *      POST /open     (and GET /open)    -> authorized open cycle (or manual open)
 *      POST /close    (and GET /close)   -> 2s forward close motion -> IDLE
 *      POST /fan/on   (and GET /fan/on)  -> manual fan ON
 *      POST /fan/off  (and GET /fan/off) -> manual fan OFF (cancels 15s timer)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "secrets.h"

// ======================== PIN DEFINITIONS ========================

// L298N Motor Driver
constexpr uint8_t MOTOR_ENA = 25;
constexpr uint8_t MOTOR_IN1 = 26;
constexpr uint8_t MOTOR_IN2 = 27;
constexpr uint8_t MOTOR_ENB = 32;
constexpr uint8_t MOTOR_IN3 = 33;
constexpr uint8_t MOTOR_IN4 = 14;
constexpr uint8_t MOTOR_PWM_KICK = 210; // Brief 80ms kickoff to overcome TT motor friction
constexpr uint8_t MOTOR_PWM = 145;      // Smooth cruise speed (0-255)
constexpr unsigned long MOTOR_KICK_MS = 80;
constexpr uint32_t MOTOR_PWM_FREQ = 1000;
constexpr uint8_t MOTOR_PWM_RES = 8;

// Set to true if your physical motor wires are flipped relative to backward/forward
constexpr bool INVERT_MOTOR_DIRECTION = false;

// HC-SR04 Ultrasonic Sensor
constexpr uint8_t TRIG_PIN = 4;
constexpr uint8_t ECHO_PIN = 18;

// Ventilation Fan Relay (Active LOW module)
constexpr uint8_t RELAY_PIN = 16;
constexpr uint8_t RELAY_ON = LOW;
constexpr uint8_t RELAY_OFF = HIGH;

// Active Buzzer
constexpr uint8_t BUZZER_PIN = 23;

// ======================== TUNABLE THRESHOLDS ========================

// Ultrasonic calibration (detect vehicle at < 17.0 cm, clear at >= 18.5 cm)
constexpr float MIN_VALID_CM = 1.5f;         // Filters out 0.2 - 0.5 cm echo glitches
constexpr float MAX_VALID_CM = 300.0f;
constexpr float VEHICLE_DETECT_CM = 17.0f;   // < 17 cm -> vehicle present
constexpr float VEHICLE_CLEAR_CM = 18.5f;    // >= 18.5 cm -> vehicle cleared (hysteresis)
constexpr uint8_t DETECT_DEBOUNCE_COUNT = 2;

// Ventilation fan duration on garage open (15 seconds)
constexpr unsigned long ENTRY_FAN_DURATION_MS = 15000;

// Exact gate cycle timing: 2s open (backward) -> 4s hold -> 2s close (forward)
constexpr unsigned long GATE_OPEN_MS = 2000;
constexpr unsigned long GATE_HOLD_OPEN_MS = 4000;
constexpr unsigned long GATE_CLOSE_MS = 2000;
constexpr unsigned long BUZZER_INTERVAL_MS = 250;

// ======================== GLOBAL STATE ========================

enum class GateState {
  IDLE,
  OPENING,
  OPEN,
  CLOSING
};

WebServer server(80);

GateState gateState = GateState::IDLE;
unsigned long gateStateStartedAt = 0;
bool autoCloseAfterHold = true;

bool vehicleDetected = false;
uint32_t eventId = 0;
uint8_t detectStreak = 0;
uint8_t clearStreak = 0;

// Non-blocking rolling 5-sample median buffer for HC-SR04
constexpr uint8_t DIST_WINDOW = 5;
float distSamples[DIST_WINDOW] = {0};
uint8_t distSampleCount = 0;
uint8_t distSampleIdx = 0;
uint8_t distFailCount = 0;
float latestDistanceCm = NAN;

// Ventilation Fan state
bool fanOn = false;
bool fanManualHold = false;
unsigned long fanOffAtMs = 0;

bool buzzerToggle = false;
unsigned long lastBuzzerToggleAt = 0;
unsigned long lastUltrasonicAt = 0;
unsigned long lastSerialLogAt = 0;
unsigned long lastWifiCheckAt = 0;

// ======================== MOTOR CONTROL ========================

const char* gateStateToStr(GateState st) {
  switch (st) {
    case GateState::IDLE:    return "IDLE";
    case GateState::OPENING: return "OPENING";
    case GateState::OPEN:    return "OPEN";
    case GateState::CLOSING: return "CLOSING";
    default:                 return "UNKNOWN";
  }
}

void motorsStop() {
  ledcWrite(MOTOR_ENA, 0);
  ledcWrite(MOTOR_ENB, 0);
  digitalWrite(MOTOR_IN1, LOW);
  digitalWrite(MOTOR_IN2, LOW);
  digitalWrite(MOTOR_IN3, LOW);
  digitalWrite(MOTOR_IN4, LOW);
}

void applyMotorPolarity(bool backward, uint8_t pwmDuty) {
  bool dir = INVERT_MOTOR_DIRECTION ? !backward : backward;
  if (dir) {
    // BACKWARD (Opening): Motor A reversed vs Motor B for aligned motion
    digitalWrite(MOTOR_IN1, LOW);
    digitalWrite(MOTOR_IN2, HIGH);
    digitalWrite(MOTOR_IN3, HIGH);
    digitalWrite(MOTOR_IN4, LOW);
  } else {
    // FORWARD (Closing): Exact opposite direction
    digitalWrite(MOTOR_IN1, HIGH);
    digitalWrite(MOTOR_IN2, LOW);
    digitalWrite(MOTOR_IN3, LOW);
    digitalWrite(MOTOR_IN4, HIGH);
  }
  ledcWrite(MOTOR_ENA, pwmDuty);
  ledcWrite(MOTOR_ENB, pwmDuty);
}

void motorsBackward() {
  applyMotorPolarity(true, MOTOR_PWM_KICK);
}

void motorsForward() {
  applyMotorPolarity(false, MOTOR_PWM_KICK);
}

// ======================== FAN CONTROL (GPIO 16) ========================

void writeFanRelay(bool on) {
  fanOn = on;
  digitalWrite(RELAY_PIN, on ? RELAY_ON : RELAY_OFF);
}

void triggerFanFor15s() {
  fanManualHold = false;
  fanOffAtMs = millis() + ENTRY_FAN_DURATION_MS;
  if (fanOffAtMs == 0) fanOffAtMs = 1;  // avoid 0 sentinel on rollover
  writeFanRelay(true);
  Serial.println("[FAN] Garage opened -> Fan ON for 15 seconds");
}

void setFanManualOn(const char* source) {
  fanManualHold = true;
  fanOffAtMs = 0;
  writeFanRelay(true);
  Serial.printf("[FAN] Manual ON triggered by %s\n", source);
}

void setFanManualOff(const char* source) {
  fanManualHold = false;
  fanOffAtMs = 0;
  writeFanRelay(false);
  Serial.printf("[FAN] Manual OFF triggered by %s\n", source);
}

uint16_t getFanRemainingSec() {
  if (!fanOn || fanManualHold || fanOffAtMs == 0) return 0;
  long remainingMs = (long)(fanOffAtMs - millis());
  if (remainingMs <= 0) return 0;
  return (uint16_t)((remainingMs + 999) / 1000);
}

void updateFanTimer() {
  if (fanManualHold) {
    if (!fanOn) writeFanRelay(true);
    return;
  }
  if (fanOffAtMs != 0) {
    if ((long)(fanOffAtMs - millis()) > 0) {
      if (!fanOn) writeFanRelay(true);
    } else {
      fanOffAtMs = 0;
      writeFanRelay(false);
      Serial.println("[FAN] 15s timer finished -> Fan OFF");
    }
  } else if (fanOn) {
    writeFanRelay(false);
  }
}

// ======================== ULTRASONIC SENSOR ========================

float readSingleDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 20000UL);
  if (duration == 0) {
    return -1.0f;
  }
  return (duration * 0.0343f) * 0.5f;
}

float computeMedianDistance() {
  if (distSampleCount == 0) return NAN;
  float sorted[DIST_WINDOW];
  for (uint8_t i = 0; i < distSampleCount; i++) {
    sorted[i] = distSamples[i];
  }
  for (uint8_t i = 1; i < distSampleCount; i++) {
    float key = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > key) {
      sorted[j + 1] = sorted[j];
      j--;
    }
    sorted[j + 1] = key;
  }
  return sorted[distSampleCount / 2];
}

void updateUltrasonic() {
  // Pause ultrasonic pulseIn while motors are actively traveling so gate timing is exact
  if (gateState == GateState::OPENING || gateState == GateState::CLOSING) {
    return;
  }

  unsigned long now = millis();
  if (now - lastUltrasonicAt < 100) return;
  lastUltrasonicAt = now;

  float raw = readSingleDistanceCm();
  if (raw < MIN_VALID_CM || raw > MAX_VALID_CM) {
    distFailCount++;
    if (distFailCount >= 12) {
      latestDistanceCm = NAN;
      distSampleCount = 0;
      distFailCount = 12;
    }
    return;
  }

  distFailCount = 0;
  distSamples[distSampleIdx] = raw;
  distSampleIdx = (distSampleIdx + 1) % DIST_WINDOW;
  if (distSampleCount < DIST_WINDOW) {
    distSampleCount++;
  }

  float medianDist = computeMedianDistance();
  if (isnan(medianDist)) return;
  latestDistanceCm = medianDist;

  if (!vehicleDetected) {
    if (latestDistanceCm < VEHICLE_DETECT_CM) {
      detectStreak++;
      if (detectStreak >= DETECT_DEBOUNCE_COUNT) {
        vehicleDetected = true;
        detectStreak = 0;
        clearStreak = 0;
        eventId++;
        // SAFETY: Ultrasonic NEVER opens the gate — only reports detection to backend!
        Serial.printf("[ULTRASONIC] Vehicle detected (%.2f cm) -> event_id=%lu\n",
                      latestDistanceCm, static_cast<unsigned long>(eventId));
      }
    } else {
      detectStreak = 0;
    }
  } else {
    if (latestDistanceCm >= VEHICLE_CLEAR_CM) {
      clearStreak++;
      if (clearStreak >= DETECT_DEBOUNCE_COUNT) {
        vehicleDetected = false;
        clearStreak = 0;
        detectStreak = 0;
        Serial.printf("[ULTRASONIC] Vehicle cleared (%.2f cm)\n", latestDistanceCm);
      }
    } else {
      clearStreak = 0;
    }
  }
}

void logPeriodicTelemetry() {
  unsigned long now = millis();
  if (now - lastSerialLogAt < 3000) return;
  lastSerialLogAt = now;

  String distStr = isnan(latestDistanceCm) ? "NO_ECHO" : (String(latestDistanceCm, 1) + "cm");
  Serial.printf("[LIVE] Gate=%s | Dist=%s | Car=%s | Ev=%lu | Fan=%s (%us) | IP=%s\n",
                gateStateToStr(gateState),
                distStr.c_str(),
                vehicleDetected ? "YES" : "NO",
                static_cast<unsigned long>(eventId),
                fanOn ? "ON" : "OFF",
                getFanRemainingSec(),
                WiFi.localIP().toString().c_str());
}

// ======================== GATE STATE MACHINE ========================

void startGateOpenCycle(const char* source, bool autoClose) {
  if (gateState == GateState::OPENING || gateState == GateState::CLOSING) {
    Serial.println("[GATE] Busy moving; ignoring /open");
    return;
  }
  autoCloseAfterHold = autoClose;
  gateState = GateState::OPENING;
  gateStateStartedAt = millis();
  motorsBackward();  // 2s backward (kickoff -> smooth cruise)
  // Auto Fan 15s ONLY runs on autonomous authorized car entry (manual gate buttons never touch the fan)
  if (autoClose) {
    triggerFanFor15s();
  }
  Serial.printf("[GATE] OPENING (2s backward @ PWM %u, autoClose=%s) triggered by %s\n",
                MOTOR_PWM, autoClose ? "YES" : "NO", source);
}

void startGateCloseCycle(const char* source) {
  if (gateState == GateState::OPENING || gateState == GateState::CLOSING) {
    Serial.println("[GATE] Busy moving; ignoring /close");
    return;
  }
  autoCloseAfterHold = false;
  gateState = GateState::CLOSING;
  gateStateStartedAt = millis();
  motorsForward();  // 2s forward (never touches the fan)
  Serial.printf("[GATE] CLOSING (2s forward @ PWM %u) triggered by %s\n", MOTOR_PWM, source);
}

void updateGateAndBuzzer() {
  unsigned long now = millis();
  unsigned long elapsed = now - gateStateStartedAt;

  switch (gateState) {
    case GateState::OPENING:
      if (elapsed >= MOTOR_KICK_MS && elapsed < GATE_OPEN_MS) {
        ledcWrite(MOTOR_ENA, MOTOR_PWM);
        ledcWrite(MOTOR_ENB, MOTOR_PWM);
      }
      if (elapsed >= GATE_OPEN_MS) {
        motorsStop();
        digitalWrite(BUZZER_PIN, LOW);
        gateStateStartedAt = now;
        if (autoCloseAfterHold) {
          gateState = GateState::OPEN;
          Serial.println("[GATE] State -> OPEN (Waiting 4s for car to enter)");
        } else {
          // Manual Open stops cleanly and returns to IDLE so auto-detection is never blocked
          gateState = GateState::IDLE;
          Serial.println("[GATE] State -> IDLE (Manual Open finished)");
        }
      }
      break;

    case GateState::OPEN:
      if (autoCloseAfterHold && elapsed >= GATE_HOLD_OPEN_MS) {
        gateState = GateState::CLOSING;
        gateStateStartedAt = now;
        motorsForward();  // 2s forward (closing)
        Serial.println("[GATE] State -> CLOSING (2s forward)");
      }
      break;

    case GateState::CLOSING:
      if (elapsed >= MOTOR_KICK_MS && elapsed < GATE_CLOSE_MS) {
        ledcWrite(MOTOR_ENA, MOTOR_PWM);
        ledcWrite(MOTOR_ENB, MOTOR_PWM);
      }
      if (elapsed >= GATE_CLOSE_MS) {
        motorsStop();
        digitalWrite(BUZZER_PIN, LOW);
        // Return directly to IDLE — continuous ready state, no reset needed!
        gateState = GateState::IDLE;
        gateStateStartedAt = now;
        Serial.println("[GATE] State -> IDLE (Ready for next vehicle)");
      }
      break;

    default:
      break;
  }

  // Reverse-parking style intermittent buzzer while gate is moving
  if (gateState == GateState::OPENING || gateState == GateState::CLOSING) {
    if (now - lastBuzzerToggleAt >= BUZZER_INTERVAL_MS) {
      lastBuzzerToggleAt = now;
      buzzerToggle = !buzzerToggle;
      digitalWrite(BUZZER_PIN, buzzerToggle ? HIGH : LOW);
    }
  } else {
    buzzerToggle = false;
    digitalWrite(BUZZER_PIN, LOW);
  }
}

// ======================== HTTP HANDLERS ========================

String buildStatusJson() {
  String distField = isnan(latestDistanceCm) ? "null" : String(latestDistanceCm, 2);
  String json = "{";
  json += "\"vehicle_detected\":" + String(vehicleDetected ? "true" : "false") + ",";
  json += "\"car_detected\":" + String(vehicleDetected ? "true" : "false") + ",";
  json += "\"event_id\":" + String(eventId) + ",";
  json += "\"state\":\"" + String(gateStateToStr(gateState)) + "\",";
  json += "\"gate_state\":\"" + String(gateStateToStr(gateState)) + "\",";
  json += "\"distance_cm\":" + distField + ",";
  json += "\"fan_on\":" + String(fanOn ? "true" : "false") + ",";
  json += "\"fan_manual\":" + String(fanManualHold ? "true" : "false") + ",";
  json += "\"fan_remaining_sec\":" + String(getFanRemainingSec()) + ",";
  json += "\"wifi_rssi\":" + String(WiFi.RSSI()) + ",";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\"";
  json += "}";
  return json;
}

void handleStatus() {
  server.send(200, "application/json", buildStatusJson());
}

void handleOpen() {
  bool isManual = false;
  if (server.hasArg("manual") && (server.arg("manual") == "1" || server.arg("manual") == "true")) {
    isManual = true;
  }
  if (server.hasArg("plain")) {
    String body = server.arg("plain");
    if (body.indexOf("\"manual\":true") >= 0 || body.indexOf("\"manual\": true") >= 0) {
      isManual = true;
    }
  }
  startGateOpenCycle(isManual ? "HTTP /open (Manual)" : "HTTP /open (Auto)", !isManual);
  server.send(200, "application/json", "{\"ok\":true,\"action\":\"OPENING\"}");
}

void handleClose() {
  startGateCloseCycle("HTTP /close");
  server.send(200, "application/json", "{\"ok\":true,\"action\":\"CLOSING\"}");
}

void handleFanOn() {
  setFanManualOn("HTTP /fan/on");
  server.send(200, "application/json", "{\"ok\":true,\"fan_on\":true}");
}

void handleFanOff() {
  setFanManualOff("HTTP /fan/off");
  server.send(200, "application/json", "{\"ok\":true,\"fan_on\":false}");
}

// ======================== SERIAL CLI ========================

void handleSerialCommands() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.isEmpty()) return;

  if (cmd == "STATUS") {
    Serial.println(buildStatusJson());
  } else if (cmd == "OPEN") {
    startGateOpenCycle("SERIAL CLI", true);
  } else if (cmd == "CLOSE") {
    startGateCloseCycle("SERIAL CLI");
  } else if (cmd == "FAN_ON") {
    setFanManualOn("SERIAL CLI");
  } else if (cmd == "FAN_OFF") {
    setFanManualOff("SERIAL CLI");
  } else if (cmd == "HELP") {
    Serial.println("[CLI] Commands: STATUS | OPEN | CLOSE | FAN_ON | FAN_OFF | HELP");
  } else {
    Serial.printf("[CLI] Unknown command: %s (type HELP)\n", cmd.c_str());
  }
}

// ======================== SETUP & LOOP ========================

void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WIFI] Connecting to %s", WIFI_SSID);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(400);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[WIFI] Connected! ESP32 IP: %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("[WIFI] Connection timed out. Will auto-retry in loop.");
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== Smart Garage ESP32 Controller Booting ===");

  pinMode(MOTOR_IN1, OUTPUT);
  pinMode(MOTOR_IN2, OUTPUT);
  pinMode(MOTOR_IN3, OUTPUT);
  pinMode(MOTOR_IN4, OUTPUT);
  ledcAttach(MOTOR_ENA, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  ledcAttach(MOTOR_ENB, MOTOR_PWM_FREQ, MOTOR_PWM_RES);
  motorsStop();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  pinMode(RELAY_PIN, OUTPUT);
  writeFanRelay(false);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  connectWiFi();

  server.on("/status", HTTP_GET, handleStatus);
  server.on("/open", HTTP_POST, handleOpen);
  server.on("/open", HTTP_GET, handleOpen);
  server.on("/close", HTTP_POST, handleClose);
  server.on("/close", HTTP_GET, handleClose);
  server.on("/fan/on", HTTP_POST, handleFanOn);
  server.on("/fan/on", HTTP_GET, handleFanOn);
  server.on("/fan/off", HTTP_POST, handleFanOff);
  server.on("/fan/off", HTTP_GET, handleFanOff);
  server.begin();
  Serial.println("[HTTP] Server started on port 80 (/status, /open, /close, /fan/on, /fan/off)");
}

void loop() {
  // Gate & buzzer timing checked first for maximum precision
  updateGateAndBuzzer();
  updateFanTimer();
  server.handleClient();
  handleSerialCommands();
  updateUltrasonic();
  logPeriodicTelemetry();

  unsigned long now = millis();
  if (WiFi.status() != WL_CONNECTED && now - lastWifiCheckAt > 10000) {
    lastWifiCheckAt = now;
    Serial.println("[WIFI] Reconnecting...");
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
}
