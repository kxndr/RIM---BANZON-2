# RIM---BANZON-2
Coding 
// CanteenBuddy Mini - Route-based navigation
// ESP32 + L298N + HC-SR04 (+ optional Wi-Fi/MQTT status)
//
// Behavior: forward X cm -> turn right -> ... -> arrive at Table 1 -> wait ->
// retrace the route in reverse (reverse, pivot opposite way) back to start.
// Distance is TIME-BASED (dead reckoning), calibrated with the serial commands below.
//
// Requires: ESP32 Arduino core 3.x (analogWrite), PubSubClient 2.8+
//
// SERIAL COMMANDS (115200 baud, newline):
//   go            run the full route (same as pressing the BOOT button)
//   f <cm>        forward using calibration      b <cm>   reverse using calibration
//   r | l         pivot 90 deg right | left using calibration
//   tf <ms>       raw timed forward (for calibration)   tb <ms>  raw timed reverse
//   tr <ms>       raw timed pivot right                 tl <ms>  raw timed pivot left
//   set cps <v>   cm per second     set turn <ms>   90-deg pivot time
//   set trim <v>  left motor power in percent (straightness fix)
//   show | save | s (emergency stop during a move)

#include <WiFi.h>
#include <PubSubClient.h>
#include <Preferences.h>

// ---------- Network settings ----------
const char* WIFI_SSID     = "CANTEEN_BUDDY_WIFI";
const char* WIFI_PASSWORD = "GROUP_2";
const char* MQTT_SERVER   = "broker.hivemq.com";   // public test broker
const int   MQTT_PORT     = 1883;
const char* ROBOT_ID      = "canteenbuddy-01";
const char* MQTT_TOPIC    = "canteenbuddy/canteenbuddy-01/status";

// ---------- Pins (must match Figure 6 wiring diagram) ----------
const int ENA = 25, IN1 = 26, IN2 = 27;    // left motor
const int ENB = 14, IN3 = 32, IN4 = 33;    // right motor
const int TRIG_PIN = 5, ECHO_PIN = 18;     // ECHO needs a voltage divider (5V -> 3.3V)
const int LED_PIN = 2;
const int BUTTON_PIN = 0;                  // onboard BOOT button

// ---------- Motion settings ----------
const int SPEED = 150;                     // PWM 0-255, keep the SAME during calibration and testing
const int STOP_DISTANCE_CM  = 15;          // stop if obstacle within this distance
const int CLEAR_DISTANCE_CM = 25;          // resume only when farther than this
const unsigned long START_DELAY_MS = 2000; // time after button press to step away
const unsigned long TABLE_WAIT_MS  = 5000; // wait at Table 1 for order pickup
const unsigned long SETTLE_MS      = 300;  // pause after each move so the robot fully stops
const unsigned long PUBLISH_INTERVAL_MS = 1000;

// ---------- Calibration values (defaults; overwritten by saved values) ----------
float cmPerSec = 20.0;   // measured speed at SPEED
int   turnMs   = 450;    // measured time for a 90-degree pivot
int   leftTrim = 100;    // left motor power %, lower/raise to make it drive straight

// ---------- Route (edit distances here) ----------
enum StepType { FWD, RIGHT, LEFT };
struct Step { StepType type; int value; };   // value = cm for FWD, ignored for turns

const Step ROUTE[] = {
  { FWD, 15 },
  { RIGHT, 0 },
  { FWD, 15 },
  { RIGHT, 0 },
  { FWD, 15 }          // arrives at Table 1
};
const int ROUTE_LEN = sizeof(ROUTE) / sizeof(ROUTE[0]);

// ---------- State ----------
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
Preferences prefs;

const char* stateStr = "IDLE";
int  lastDistance = -1;
unsigned long lastPublish = 0;
unsigned long stopCount = 0;
unsigned long tripCount = 0;

// =====================================================
// Calibration storage
// =====================================================
void loadCal() {
  prefs.begin("cal", false);
  cmPerSec = prefs.getFloat("cps", cmPerSec);
  turnMs   = prefs.getInt("turn", turnMs);
  leftTrim = prefs.getInt("trim", leftTrim);
  prefs.end();
}

void saveCal() {
  prefs.begin("cal", false);
  prefs.putFloat("cps", cmPerSec);
  prefs.putInt("turn", turnMs);
  prefs.putInt("trim", leftTrim);
  prefs.end();
  Serial.println("Calibration saved.");
}

void showCal() {
  Serial.printf("cps=%.2f cm/s | turn=%d ms | trim=%d %% | speed=%d\n",
                cmPerSec, turnMs, leftTrim, SPEED);
}

// =====================================================
// Motors   (negative value = reverse, positive = forward)
// =====================================================
void setMotors(int left, int right) {
  int l = constrain(abs(left) * leftTrim / 100, 0, 255);
  int r = constrain(abs(right), 0, 255);
  digitalWrite(IN1, left > 0);  digitalWrite(IN2, left < 0);
  digitalWrite(IN3, right > 0); digitalWrite(IN4, right < 0);
  analogWrite(ENA, l);
  analogWrite(ENB, r);
}

void motorsStop() {
  analogWrite(ENA, 0); analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

// =====================================================
// Ultrasonic distance
// =====================================================
int readOnce() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long dur = pulseIn(ECHO_PIN, HIGH, 25000);
  if (dur == 0) return -1;                    // no echo = nothing in range
  return (int)(dur * 0.0343 / 2.0);
}

// Fast reading; an "obstacle" reading is confirmed once to avoid false stops
int readDistanceCm() {
  int d = readOnce();
  if (d >= 0 && d <= STOP_DISTANCE_CM) {
    delay(5);
    int d2 = readOnce();
    if (!(d2 >= 0 && d2 <= STOP_DISTANCE_CM)) d = d2;
  }
  lastDistance = d;
  return d;
}

// =====================================================
// Wi-Fi / MQTT (reconnects only when the robot is not moving)
// =====================================================
void publishStatus(int distance) {
  if (!mqtt.connected()) return;
  char buf[220];
  snprintf(buf, sizeof(buf),
           "{\"robot_id\"😕"%s\",\"distance_cm\":%d,\"status\"😕"%s\",\"led\":%s,"
           "\"stops\":%lu,\"trips\":%lu,\"uptime_s\":%lu}",
           ROBOT_ID, distance, stateStr,
           digitalRead(LED_PIN) ? "true" : "false",
           stopCount, tripCount, millis() / 1000);
  mqtt.publish(MQTT_TOPIC, buf);
}

void ensureConnections() {
  static unsigned long lastTry = 0;
  if (millis() - lastTry < 10000 && lastTry != 0) return;
  if (WiFi.status() != WL_CONNECTED) {
    lastTry = millis();
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);     // non-blocking
    return;
  }
  if (!mqtt.connected()) {
    lastTry = millis();
    mqtt.connect(ROBOT_ID);                   // can block up to the socket timeout
  }
}

void service(bool allowReconnect) {
  if (allowReconnect) ensureConnections();
  if (mqtt.connected()) mqtt.loop();
  if (millis() - lastPublish >= PUBLISH_INTERVAL_MS) {
    lastPublish = millis();
    publishStatus(lastDistance);
  }
}

// =====================================================
// Movement primitives
// =====================================================
unsigned long cmToMs(float cm) {
  return (unsigned long)(cm / cmPerSec * 1000.0);
}

// dir: +1 forward, -1 reverse. Obstacle check only when going forward.
// The distance timer pauses while the robot is stopped by an obstacle,
// so the robot still travels the full distance after the path is clear.
bool drive(int dir, unsigned long durMs) {
  const char* resumeState = stateStr;
  bool moving = true;
  unsigned long moved = 0, last = millis();
  setMotors(dir * SPEED, dir * SPEED);

  while (true) {
    unsigned long now = millis();
    if (moving) moved += now - last;
    last = now;
    if (moved >= durMs) break;

    if (Serial.available() && Serial.peek() == 's') {   // emergency stop
      Serial.read();
      motorsStop();
      digitalWrite(LED_PIN, LOW);
      Serial.println("ABORTED");
      return false;
    }

    if (dir > 0) {
      int d = readDistanceCm();
      bool blocked = (d >= 0 && d <= (moving ? STOP_DISTANCE_CM : CLEAR_DISTANCE_CM));
      if (moving && blocked) {
        motorsStop();
        moving = false;
        digitalWrite(LED_PIN, HIGH);
        stopCount++;
        stateStr = "STOPPED";
        publishStatus(d);
      } else if (!moving && !blocked) {
        digitalWrite(LED_PIN, LOW);
        stateStr = resumeState;
        setMotors(dir * SPEED, dir * SPEED);
        moving = true;
        last = millis();
      }
    }
    service(false);
  }

  motorsStop();
  digitalWrite(LED_PIN, LOW);
  delay(SETTLE_MS);
  return true;
}

// dir: +1 = pivot right (left wheel forward, right wheel reverse), -1 = pivot left
void pivotMs(int dir, unsigned long ms) {
  setMotors(dir * SPEED, -dir * SPEED);
  delay(ms);
  motorsStop();
  delay(SETTLE_MS);
}

void rawDrive(int dir, unsigned long ms) {      // for calibration tests only
  setMotors(dir * SPEED, dir * SPEED);
  delay(ms);
  motorsStop();
}

// =====================================================
// Route execution
// =====================================================
bool execStep(const Step& s, bool inverted) {
  switch (s.type) {
    case FWD:
      return drive(inverted ? -1 : 1, cmToMs(s.value));
    case RIGHT:
    case LEFT: {
      int dir = (s.type == RIGHT) ? 1 : -1;
      if (inverted) dir = -dir;
      pivotMs(dir, turnMs);
      return true;
    }
  }
  return true;
}

void runRoute() {
  digitalWrite(LED_PIN, LOW);

  stateStr = "MOVING";
  for (int i = 0; i < ROUTE_LEN; i++) {
    if (!execStep(ROUTE[i], false)) { stateStr = "IDLE"; return; }
  }

  stateStr = "WAITING";                          // arrived at Table 1
  unsigned long t0 = millis();
  while (millis() - t0 < TABLE_WAIT_MS) {
    readDistanceCm();
    service(true);
    delay(20);
  }

  stateStr = "RETURNING";                        // retrace the route in reverse
  for (int i = ROUTE_LEN - 1; i >= 0; i--) {
    if (!execStep(ROUTE[i], true)) { stateStr = "IDLE"; return; }
  }

  tripCount++;
  stateStr = "DONE";
  publishStatus(lastDistance);
  Serial.println("Route complete.");
}

// =====================================================
// Serial command handler
// =====================================================
void handleSerial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char c1[8] = {0}, c2[8] = {0};
  float v = 0;
  sscanf(line.c_str(), "%7s %7s %f", c1, c2, &v);
  float a = atof(c2);                            // single-argument commands: "f 30"
  String cmd = String(c1);

  if      (cmd == "go")   { delay(START_DELAY_MS); runRoute(); }
  else if (cmd == "f")    { drive(1,  cmToMs(a)); }
  else if (cmd == "b")    { drive(-1, cmToMs(a)); }
  else if (cmd == "r")    { pivotMs(1,  turnMs); }
  else if (cmd == "l")    { pivotMs(-1, turnMs); }
  else if (cmd == "tf")   { rawDrive(1,  (unsigned long)a); }
  else if (cmd == "tb")   { rawDrive(-1, (unsigned long)a); }
  else if (cmd == "tr")   { pivotMs(1,  (unsigned long)a); }
  else if (cmd == "tl")   { pivotMs(-1, (unsigned long)a); }
  else if (cmd == "set") {
    String key = String(c2);
    if      (key == "cps")  cmPerSec = v;
    else if (key == "turn") turnMs   = (int)v;
    else if (key == "trim") leftTrim = constrain((int)v, 50, 150);
    showCal();
  }
  else if (cmd == "show") { showCal(); }
  else if (cmd == "save") { saveCal(); }
  else if (cmd == "s")    { motorsStop(); }
  else Serial.println("Unknown command.");
}

// =====================================================
// Arduino entry points
// =====================================================
void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  motorsStop();
  digitalWrite(LED_PIN, LOW);

  loadCal();
  showCal();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);          // non-blocking
  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setSocketTimeout(2);

  Serial.println("Ready. Press BOOT button or type 'go'.");
}

void loop() {
  handleSerial();
  readDistanceCm();

  if (digitalRead(BUTTON_PIN) == LOW) {          // start button
    delay(50);
    if (digitalRead(BUTTON_PIN) == LOW) {
      while (digitalRead(BUTTON_PIN) == LOW) delay(10);
      delay(START_DELAY_MS);
      runRoute();
    }
  }

  service(true);
  delay(50);
}
