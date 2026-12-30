/*
 * LAYLA GR - ESP32 robot firmware v2
 * Hardware: ESP32 DevKit V1, L298N, HC-SR04 (front), 2x18650 motor pack, ESP on its own USB power.
 *
 * What changed from v1 (owner-flashed 2026-10-21):
 *   1. FORWARD now really drives the robot forwards (v1's FORWARD/REVERSE were swapped by the motor wiring).
 *      Left/right were already correct and are unchanged.
 *   2. The IR obstacle sensor and its gate are gone (the sensor is removed). GPIO23 is no longer used, so the
 *      3V3->GPIO23 jumper can be taken off.
 *   3. HC-SR04 on the front: publishes distance/state (cm) and refuses / stops FORWARD when something is
 *      closer than FRONT_STOP_CM. No sensor connected = no readings = never blocks.
 *   4. Publishes retained fw = "2" so the Layla server knows the directions are now correct at the source.
 *
 * Safety (unchanged idea): every command carries duration_ms (max 2000) and the motors stop when it runs out.
 * The Layla server sends short 600 ms bursts while a joystick is held, so a dropped link stops the robot.
 *
 * Serial @115200:  F 1000 | B 1000 | L 500 | R 500 | S | V 150 | D (distance) | STATUS
 * MQTT command:    tryvanta/robot/001/motor/set   {"action":"forward","speed":200,"duration_ms":600}
 *
 * OTA: after one USB flash the robot can be updated over Wi-Fi (arduino-cli upload with --protocol network).
 *
 * Wi-Fi and MQTT passwords live in secrets.h (same folder, never committed). See secrets.h.example.
 * Needs: ESP32 Arduino core 2.x (ledcSetup/ledcAttachPin API), library PubSubClient.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <WiFiClientSecure.h>
#include <WiFiUdp.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>
#include <esp_timer.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "secrets.h"

// ================= WIFI / MQTT =================
WiFiMulti wifiMulti;
constexpr char WIFI_SSID[] = WIFI_SSID_VALUE;
constexpr char WIFI_PASS[] = WIFI_PASS_VALUE;

constexpr char MQTT_HOST[] = MQTT_HOST_VALUE;
constexpr uint16_t MQTT_PORT = 8883;
constexpr char MQTT_USER[] = MQTT_USER_VALUE;
constexpr char MQTT_PASS[] = MQTT_PASS_VALUE;
constexpr char MQTT_CLIENT_ID[] = "layla-robot-001";
constexpr char OTA_HOST[] = "layla-gr";        // Wi-Fi updates: no USB cable needed after the first flash
constexpr char OTA_PASS[] = OTA_PASS_VALUE;
constexpr uint16_t UDP_PORT = 4210;            // Local LAN low-latency control for on-board LaylaFace tablet
constexpr bool ENABLE_SONAR = false;           // Camera-only navigation (GPIO 19 reassigned to TB6612FNG BIN2)
constexpr bool ENABLE_SERVO = false;           // Servo disabled (GPIO 18 reassigned to TB6612FNG BIN1)

constexpr char T_STATUS[]  = "tryvanta/robot/001/status";
constexpr char T_FW[]      = "tryvanta/robot/001/fw";
constexpr char T_IP[]      = "tryvanta/robot/001/ip";
constexpr char T_RESET[]   = "tryvanta/robot/001/reset";
constexpr char T_MOTORSET[] = "tryvanta/robot/001/motor/set";
constexpr char T_MOTORST[] = "tryvanta/robot/001/motor/state";
constexpr char T_OBST[]    = "tryvanta/robot/001/obstacle/state";
constexpr char T_DIST[]    = "tryvanta/robot/001/distance/state";
constexpr char T_PIR[]     = "tryvanta/robot/001/pir/state";
constexpr char T_SERVOSET[] = "tryvanta/robot/001/servo/set";
constexpr char T_MODESET[] = "tryvanta/robot/001/mode/set";
constexpr char T_MODEST[]  = "tryvanta/robot/001/mode/state";

// ================= LET'S ENCRYPT ISRG ROOT X1 (valid to 2035) =================
const char ISRG_ROOT_X1[] PROGMEM = R"EOF(
-----BEGIN CERTIFICATE-----
MIIFazCCA1OgAwIBAgIRAIIQz7DSQONZRGPgu2OCiwAwDQYJKoZIhvcNAQELBQAw
TzELMAkGA1UEBhMCVVMxKTAnBgNVBAoTIEludGVybmV0IFNlY3VyaXR5IFJlc2Vh
cmNoIEdyb3VwMRUwEwYDVQQDEwxJU1JHIFJvb3QgWDEwHhcNMTUwNjA0MTEwNDM4
WhcNMzUwNjA0MTEwNDM4WjBPMQswCQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJu
ZXQgU2VjdXJpdHkgUmVzZWFyY2ggR3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBY
MTCCAiIwDQYJKoZIhvcNAQEBBQADggIPADCCAgoCggIBAK3oJHP0FDfzm54rVygc
h77ct984kIxuPOZXoHj3dcKi/vVqbvYATyjb3miGbESTtrFj/RQSa78f0uoxmyF+
0TM8ukj13Xnfs7j/EvEhmkvBioZxaUpmZmyPfjxwv60pIgbz5MDmgK7iS4+3mX6U
A5/TR5d8mUgjU+g4rk8Kb4Mu0UlXjIB0ttov0DiNewNwIRt18jA8+o+u3dpjq+sW
T8KOEUt+zwvo/7V3LvSye0rgTBIlDHCNAymg4VMk7BPZ7hm/ELNKjD+Jo2FR3qyH
B5T0Y3HsLuJvW5iB4YlcNHlsdu87kGJ55tukmi8mxdAQ4Q7e2RCOFvu396j3x+UC
B5iPNgiV5+I3lg02dZ77DnKxHZu8A/lJBdiB3QW0KtZB6awBdpUKD9jf1b0SHzUv
KBds0pjBqAlkd25HN7rOrFleaJ1/ctaJxQZBKT5ZPt0m9STJEadao0xAH0ahmbWn
OlFuhjuefXKnEgV4We0+UXgVCwOPjdAvBbI+e0ocS3MFEvzG6uBQE3xDk3SzynTn
jh8BCNAw1FtxNrQHusEwMFxIt4I7mKZ9YIqioymCzLq9gwQbooMDQaHWBfEbwrbw
qHyGO0aoSCqI3Haadr8faqU9GY/rOPNk3sgrDQoo//fb4hVC1CLQJ13hef4Y53CI
rU7m2Ys6xt0nUW7/vGT1M0NPAgMBAAGjQjBAMA4GA1UdDwEB/wQEAwIBBjAPBgNV
HRMBAf8EBTADAQH/MB0GA1UdDgQWBBR5tFnme7bl5AFzgAiIyBpY9umbbjANBgkq
hkiG9w0BAQsFAAOCAgEAVR9YqbyyqFDQDLHYGmkgJykIrGF1XIpu+ILlaS/V9lZL
ubhzEFnTIZd+50xx+7LSYK05qAvqFyFWhfFQDlnrzuBZ6brJFe+GnY+EgPbk6ZGQ
3BebYhtF8GaV0nxvwuo77x/Py9auJ/GpsMiu/X1+mvoiBOv/2X/qkSsisRcOj/KK
NFtY2PwByVS5uCbMiogziUwthDyC3+6WVwW6LLv3xLfHTjuCvjHIInNzktHCgKQ5
ORAzI4JMPJ+GslWYHb4phowim57iaztXOoJwTdwJx4nLCgdNbOhdjsnvzqvHu7Ur
TkXWStAmzOVyyghqpZXjFaH3pO3JLF+l+/+sKAIuvtd7u+Nxe5AW0wdeRlN8NwdC
jNPElpzVmbUq4JUagEiuTDkHzsxHpFKVK7q4+63SM1N95R1NbdWhscdCb+ZAJzVc
oyi3B43njTOQ5yOf+1CceWxG1bQVs5ZufpsMljq4Ui0/1lvh+wjChP4kqKOJ2qxq
4RgqsahDYVvTH9w7jXbyLeiNdd8XM2w9U/t7y0Ff/9yi0GE44Za4rF2LN9d11TPA
mRGunUHBcnWEvgJBQl9nJEiU0Zsnvgc/ubhPgXRR4Xq37Z0j4r7g1SgEEzwxA57d
emyPxgcYxn/eR44/KJ4EBs+lVDR3veyJm+kXQ99b21/+jh5Xos1AnX5iItreGCc=
-----END CERTIFICATE-----
)EOF";

// ================= PINS (TB6612FNG 4WD: Ch A = Left 2 wheels, Ch B = Right 2 wheels) =================
constexpr uint8_t PIN_ENA  = 25; // TB6612FNG PWMA (Left bank)
constexpr uint8_t PIN_IN1  = 26; // TB6612FNG AIN1
constexpr uint8_t PIN_IN2  = 27; // TB6612FNG AIN2
constexpr uint8_t PIN_STBY = 14; // TB6612FNG STBY (HIGH = active, LOW = standby)
constexpr uint8_t PIN_IN3  = 18; // TB6612FNG BIN1 (Right bank)
constexpr uint8_t PIN_IN4  = 19; // TB6612FNG BIN2
constexpr uint8_t PIN_ENB  = 23; // TB6612FNG PWMB

constexpr uint8_t PIN_TRIG = 5;   // HC-SR04 TRIG (unused when ENABLE_SONAR == false)
constexpr uint8_t PIN_ECHO = 19;  // Unused when ENABLE_SONAR == false (GPIO 19 is BIN2)
constexpr uint8_t PIN_SERVO = 18; // Unused when ENABLE_SERVO == false (GPIO 18 is BIN1)

// ================= SETTINGS =================
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t PWM_FREQ = 20000; // 20 kHz quiet MOSFET PWM for TB6612FNG
constexpr uint8_t  PWM_BITS = 8;

constexpr uint8_t  SERVO_CHANNEL = 2;
constexpr uint32_t SERVO_FREQ    = 50;  // 50 Hz standard SG90
constexpr uint8_t  SERVO_BITS    = 14;  // 14-bit resolution (16384 ticks / 20ms)

constexpr uint32_t MAX_MOVE_MS = 2000;
constexpr uint32_t SENSOR_LOG_MS = 1000;
constexpr uint8_t  DEFAULT_SPEED     = 175;  // Smooth walking cruise under Redmi tablet load
constexpr uint8_t  MAX_SAFE_SPEED    = 195;  // Slightly tamed forward ceiling (~76% PWM)
constexpr uint8_t  MAX_REVERSE_SPEED = 190;  // Safe reverse ceiling
constexpr uint8_t  MIN_TURN_PWM      = 220;  // Crisp 4WD skid-steer torque on TB6612FNG MOSFET driver
constexpr uint8_t  MAX_TURN_SPEED    = 255;  // Full battery PWM ceiling for heavy-chassis turns
constexpr uint8_t  MIN_RAMP_PWM      = 140;  // Lowest PWM that rolls loaded chassis cleanly on TB6612FNG
constexpr uint32_t RAMP_STEP_MS      = 12;   // Crisp 12 ms step
constexpr uint8_t  RAMP_STEP_VAL     = 18;
constexpr uint32_t REVERSE_DEAD_MS   = 45;   // Neutral coast before polarity flip (prevents BMS OCP trip)
constexpr uint8_t  KICKSTART_PWM     = 205;  // Gentle breakaway pulse for forward/reverse roll
constexpr uint32_t KICKSTART_MS      = 55;   // 55 ms overcomes forward stiction cleanly
constexpr uint8_t  TURN_KICKSTART_PWM = 255; // Full-torque punch to overcome 4WD sideways tire friction
constexpr uint32_t TURN_KICKSTART_MS  = 85;  // 85 ms turn breakaway pulse before holding MIN_TURN_PWM..255
constexpr uint8_t  SOFT_BRAKE_STEP1  = 138;  // Step-down brake stage 1 (bleeds inertia)
constexpr uint8_t  SOFT_BRAKE_STEP2  = 100;  // Step-down brake stage 2 (gentle coast-stop)
constexpr uint32_t SOFT_BRAKE_MS     = 65;   // Duration per brake stage (~130 ms total)

// Follow Me Mode parameters
constexpr float    FOLLOW_COMFORT_MIN  = 45.0f;  // Target sweet spot (45-65 cm)
constexpr float    FOLLOW_COMFORT_MAX  = 65.0f;
constexpr float    FOLLOW_TOO_CLOSE    = 35.0f;
constexpr float    FOLLOW_BACKOFF      = 25.0f;
constexpr float    FOLLOW_MAX_DIST     = 130.0f;
constexpr uint8_t  FOLLOW_SPEED        = 115;
constexpr uint8_t  FOLLOW_BACK_SPEED   = 95;
constexpr uint8_t  FOLLOW_TURN_SPEED   = 110;

constexpr uint32_t SONAR_EVERY_MS = 70;      // one ping every 70 ms (HC-SR04 needs >= 60 ms between pings)
constexpr uint32_t SONAR_TIMEOUT_US = 25000; // ~4.3 m round trip; longer = no echo
constexpr float    FRONT_STOP_CM = 30.0f;        // 30 cm safe stopping buffer (ultrasonic safety gate)
constexpr uint8_t  BLOCK_CONFIRM = 2;            // 2 consecutive close pings (140ms) confirms true obstacle
constexpr uint32_t DIST_PUB_MS = 1000;       // publish at least this often while readings exist

constexpr uint32_t MQTT_RETRY_MS = 5000;
constexpr uint32_t WIFI_RETRY_MS = 5000;

// ================= STATE =================
enum class Motion : uint8_t { STOPPED, FORWARD, REVERSE, LEFT, RIGHT };

Motion motion = Motion::STOPPED;
uint8_t motorSpeed = DEFAULT_SPEED;
uint8_t currentAppliedPwm = 0;
uint32_t lastRampTime = 0;
uint32_t kickstartUntil = 0;
uint8_t  softBrakeStage = 0;
uint32_t softBrakeUntil = 0;
uint32_t motionDeadline = 0;
uint32_t lastSensorLog = 0;
esp_timer_handle_t deadmanTimer = nullptr;
volatile bool deadmanTripped = false;
const char* bootResetReason = "UNKNOWN";

// Follow Me Mode state machine
bool followMode = false;
enum class FollowState : uint8_t { IDLE, TRACKING, SEARCH_LEFT, SEARCH_RIGHT, REALIGN_LEFT, REALIGN_RIGHT };
FollowState followState = FollowState::IDLE;
uint32_t followTimer = 0;
float searchDistLeft = -1.0f;
float searchDistRight = -1.0f;

float distanceCm = -1.0f;         // -1 = no valid reading
uint32_t lastSonar = 0;
uint8_t closeCount = 0;
bool frontBlocked = false;
float lastPubDist = -100.0f;
uint32_t lastDistPub = 0;

String inputLine;

WiFiClientSecure net;
PubSubClient mqtt(net);
WiFiUDP udp;
bool udpStarted = false;
bool otaStarted = false;
bool lastCmdViaMqtt = false;
uint32_t lastMqttTry = 0;
uint32_t lastWifiTry = 0;

Motion lastPubMotion = static_cast<Motion>(255);
uint8_t lastPubSpeed = 255;
int lastPubObst = -1;

// ================= HELPERS =================
const char* motionName(Motion m) {
  switch (m) {
    case Motion::FORWARD: return "FORWARD";
    case Motion::REVERSE: return "REVERSE";
    case Motion::LEFT:    return "LEFT";
    case Motion::RIGHT:   return "RIGHT";
    default:              return "STOPPED";
  }
}

bool timeReached(uint32_t now, uint32_t deadline) {
  return static_cast<int32_t>(now - deadline) >= 0;
}

String jsonStr(const String& s, const char* key) {
  String pat = String("\"") + key + "\"";
  int k = s.indexOf(pat);
  if (k < 0) return "";
  int c = s.indexOf(':', k + pat.length());
  if (c < 0) return "";
  int q1 = s.indexOf('"', c + 1);
  if (q1 < 0) return "";
  int q2 = s.indexOf('"', q1 + 1);
  if (q2 < 0) return "";
  return s.substring(q1 + 1, q2);
}

long jsonInt(const String& s, const char* key, long def) {
  String pat = String("\"") + key + "\"";
  int k = s.indexOf(pat);
  if (k < 0) return def;
  int c = s.indexOf(':', k + pat.length());
  if (c < 0) return def;
  int i = c + 1;
  while (i < (int)s.length() && (s[i] == ' ' || s[i] == '\t' || s[i] == '"')) i++;
  bool neg = false;
  if (i < (int)s.length() && s[i] == '-') { neg = true; i++; }
  long v = 0;
  bool any = false;
  while (i < (int)s.length() && isDigit(s[i])) { v = v * 10 + (s[i] - '0'); i++; any = true; }
  if (!any) return def;
  return neg ? -v : v;
}

// ================= MQTT PUBLISH =================
void publishMotorState() {
  if (!mqtt.connected()) return;
  char buf[80];
  snprintf(buf, sizeof(buf), "{\"action\":\"%s\",\"speed\":%u}", motionName(motion), motorSpeed);
  mqtt.publish(T_MOTORST, buf, true);
  lastPubMotion = motion;
  lastPubSpeed = motorSpeed;
}

void publishSensorStates(bool force) {
  if (!mqtt.connected()) return;
  int o = frontBlocked ? 1 : 0;
  if (force || o != lastPubObst) {
    mqtt.publish(T_OBST, o ? "blocked" : "clear", true);
    lastPubObst = o;
  }
  uint32_t now = millis();
  if (distanceCm > 0 && (force || fabsf(distanceCm - lastPubDist) >= 2.0f || now - lastDistPub >= DIST_PUB_MS)) {
    char buf[16];
    snprintf(buf, sizeof(buf), "%.1f", distanceCm);
    mqtt.publish(T_DIST, buf, false);
    lastPubDist = distanceCm;
    lastDistPub = now;
  }
}

void publishModeState() {
  if (!mqtt.connected()) return;
  char buf[40];
  snprintf(buf, sizeof(buf), "{\"mode\":\"%s\"}", followMode ? "follow" : "manual");
  mqtt.publish(T_MODEST, buf, true);
}

// ================= MOTORS =================
void killMotorPins() {
  digitalWrite(PIN_STBY, LOW);
  ledcWrite(0, 0);
  ledcWrite(1, 0);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
}

void onDeadmanTimer(void*) {
  // Runs in esp_timer task even if loop() stalls in Wi-Fi/TLS: force H-bridge coast immediately
  killMotorPins();
  deadmanTripped = true;
}

void stopMotors() {
  if (deadmanTimer) esp_timer_stop(deadmanTimer);
  deadmanTripped = false;
  lastCmdViaMqtt = false;
  kickstartUntil = 0;
  softBrakeStage = 0;
  softBrakeUntil = 0;
  currentAppliedPwm = 0;
  killMotorPins();
  motion = Motion::STOPPED;
  motionDeadline = 0;
}

void startSoftBrake() {
  if (motion == Motion::STOPPED) return;
  if (softBrakeStage != 0) return;
  if (motion == Motion::LEFT || motion == Motion::RIGHT || currentAppliedPwm <= SOFT_BRAKE_STEP2) {
    stopMotors();
    publishMotorState();
    return;
  }
  kickstartUntil = 0;
  softBrakeStage = 1;
  currentAppliedPwm = min(currentAppliedPwm, SOFT_BRAKE_STEP1);
  ledcWrite(0, currentAppliedPwm);
  ledcWrite(1, currentAppliedPwm);
  const uint32_t now = millis();
  softBrakeUntil = now + SOFT_BRAKE_MS;
  const uint32_t boundMs = (SOFT_BRAKE_MS * 2) + 40;
  motionDeadline = now + boundMs;
  if (deadmanTimer) {
    esp_timer_stop(deadmanTimer);
    esp_timer_start_once(deadmanTimer, static_cast<uint64_t>(boundMs) * 1000ULL);
  }
}

uint8_t calibrateSpeedFor(Motion m, uint8_t requestedSpeed) {
  if (m == Motion::LEFT || m == Motion::RIGHT) {
    // 4WD skid-steer turns drag all 4 weighted tires sideways; map throttle -> (MIN_TURN_PWM..MAX_TURN_SPEED)
    if (requestedSpeed <= MAX_SAFE_SPEED) {
      const long clamped = constrain(static_cast<long>(requestedSpeed), static_cast<long>(MIN_RAMP_PWM), static_cast<long>(MAX_SAFE_SPEED));
      return static_cast<uint8_t>(map(clamped, MIN_RAMP_PWM, MAX_SAFE_SPEED, MIN_TURN_PWM, MAX_TURN_SPEED));
    }
    return min(requestedSpeed, MAX_TURN_SPEED);
  }
  const uint8_t cap = (m == Motion::REVERSE) ? MAX_REVERSE_SPEED : MAX_SAFE_SPEED;
  return static_cast<uint8_t>(constrain(static_cast<long>(requestedSpeed), static_cast<long>(MIN_RAMP_PWM), static_cast<long>(cap)));
}

void applyMotion(Motion requested, uint32_t durationMs) {
  if (requested == Motion::STOPPED || motorSpeed == 0) {
    stopMotors();
    Serial.println("OK: motors stopped");
    publishMotorState();
    return;
  }
  motorSpeed = calibrateSpeedFor(requested, motorSpeed);
  if (durationMs == 0 || durationMs > MAX_MOVE_MS) {
    stopMotors();
    Serial.println("ERROR: duration must be 1-2000 ms");
    publishMotorState();
    return;
  }
  // Hardware ultrasonic safety gate (disabled when camera-only mode is active)
  if (ENABLE_SONAR && requested == Motion::FORWARD && frontBlocked) {
    stopMotors();
    Serial.printf("BLOCKED: obstacle detected ahead (%.1f cm)\n", distanceCm);
    publishMotorState();
    return;
  }

  // Re-issuing the SAME motion just extends the deadline: no stop/start stutter while held.
  softBrakeStage = 0;
  softBrakeUntil = 0;
  bool changed = (requested != motion);
  if (changed) {
    bool wasMoving = (motion != Motion::STOPPED);
    stopMotors();
    if (wasMoving) {
      delay(REVERSE_DEAD_MS); // Let motor back-EMF decay before flipping polarity
    }
    switch (requested) {
      case Motion::FORWARD:   // Verified Step 1-3: Ch A (Left) = H/L, Ch B (Right inverted) = L/H
        digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
        digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
        break;
      case Motion::REVERSE:   // Verified Step 1-3: Ch A (Left) = L/H, Ch B (Right inverted) = H/L
        digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
        digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
        break;
      case Motion::LEFT:      // Verified Step 5: Left rev (L/H), Right fwd (L/H)
        digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
        digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
        break;
      case Motion::RIGHT:     // Verified Step 5: Left fwd (H/L), Right rev (H/L)
        digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
        digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
        break;
      default:
        stopMotors();
        return;
    }
    digitalWrite(PIN_STBY, HIGH); // Enable TB6612FNG driver outputs
    const bool isTurn = (requested == Motion::LEFT || requested == Motion::RIGHT);
    if (isTurn) {
      if (durationMs > 60) {
        const uint32_t kickMs = min(TURN_KICKSTART_MS, durationMs - 30);
        currentAppliedPwm = TURN_KICKSTART_PWM;
        kickstartUntil = millis() + kickMs;
      } else {
        currentAppliedPwm = motorSpeed;
        kickstartUntil = 0;
      }
    } else {
      const uint8_t kickTarget = (requested == Motion::REVERSE) ? MAX_REVERSE_SPEED : KICKSTART_PWM;
      if (motorSpeed < kickTarget && durationMs > KICKSTART_MS) {
        currentAppliedPwm = kickTarget;
        kickstartUntil = millis() + KICKSTART_MS;
      } else {
        currentAppliedPwm = motorSpeed;
        kickstartUntil = 0;
      }
    }
    lastRampTime = millis();
  } else if (kickstartUntil == 0) {
    if (motorSpeed < currentAppliedPwm) {
      currentAppliedPwm = motorSpeed;
    } else if (currentAppliedPwm == 0) {
      const uint8_t startFloor = (requested == Motion::LEFT || requested == Motion::RIGHT) ? MIN_TURN_PWM : MIN_RAMP_PWM;
      currentAppliedPwm = min(startFloor, motorSpeed);
      lastRampTime = millis();
    }
  }

  const uint8_t targetPwm = (currentAppliedPwm > 0) ? currentAppliedPwm : motorSpeed;
  ledcWrite(0, targetPwm);
  ledcWrite(1, targetPwm);
  motion = requested;
  motionDeadline = millis() + durationMs;
  if (deadmanTimer) {
    esp_timer_stop(deadmanTimer);
    esp_timer_start_once(deadmanTimer, static_cast<uint64_t>(durationMs) * 1000ULL);
  }
  if (changed) {
    Serial.printf("OK: %s for %lu ms, speed=%u\n", motionName(motion), (unsigned long)durationMs, motorSpeed);
  }
  // motor/state is published from loop() whenever motion or speed actually changes
}

// ================= SENSORS =================
float readSonarCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long us = pulseIn(PIN_ECHO, HIGH, SONAR_TIMEOUT_US);
  if (us == 0) return -1.0f;          // no echo / no sensor
  float cm = us / 58.0f;
  return (cm >= 2.0f && cm <= 400.0f) ? cm : -1.0f;
}

void updateSensors(uint32_t now) {
  if (!ENABLE_SONAR) {
    frontBlocked = false;
    distanceCm = -1.0f;
    return;
  }
  if (now - lastSonar >= SONAR_EVERY_MS) {
    lastSonar = now;
    float cm = readSonarCm();
    distanceCm = cm;
    if (cm > 0 && cm < FRONT_STOP_CM) {
      if (closeCount < 255) closeCount++;
    } else {
      closeCount = 0;
    }
    bool blocked = closeCount >= BLOCK_CONFIRM;
    if (blocked != frontBlocked) {
      frontBlocked = blocked;
      Serial.printf("FRONT: %s (%.1f cm)\n", frontBlocked ? "BLOCKED" : "CLEAR", distanceCm);
    }
  }
  if (motion == Motion::FORWARD && frontBlocked) {
    stopMotors();
    Serial.printf("SAFETY STOP: obstacle entered front path (%.1f cm)\n", distanceCm);
    publishMotorState();
  }
}

void setServoAngle(int angle) {
  if (!ENABLE_SERVO) return;
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  // 50 Hz PWM with 14-bit resolution (period = 20ms = 16384 ticks)
  // 0 deg   = ~0.5ms -> ~410 ticks
  // 180 deg = ~2.4ms -> ~1966 ticks
  uint32_t duty = 410 + ((uint32_t)angle * (1966 - 410)) / 180;
  ledcWrite(SERVO_CHANNEL, duty);
}

void nodServo() {
  Serial.println("Servo: nodding left-right...");
  setServoAngle(35);   // look left
  delay(350);
  setServoAngle(145);  // look right
  delay(400);
  setServoAngle(35);   // look left
  delay(400);
  setServoAngle(145);  // look right
  delay(400);
  setServoAngle(90);   // return straight ahead center
  delay(300);
}

void setFollowMode(bool enable) {
  if (followMode == enable) return;
  followMode = enable;
  followState = FollowState::IDLE;
  followTimer = millis();
  if (!followMode) {
    stopMotors();
    setServoAngle(90); // center head
  }
  publishModeState();
  Serial.printf("MODE: %s\n", followMode ? "FOLLOW_ME" : "MANUAL");
}

void updateRamping(uint32_t now) {
  if (motion == Motion::STOPPED) {
    currentAppliedPwm = 0;
    kickstartUntil = 0;
    softBrakeStage = 0;
    return;
  }
  if (softBrakeStage == 1) {
    if (!timeReached(now, softBrakeUntil)) return;
    softBrakeStage = 2;
    currentAppliedPwm = SOFT_BRAKE_STEP2;
    ledcWrite(0, currentAppliedPwm);
    ledcWrite(1, currentAppliedPwm);
    softBrakeUntil = now + SOFT_BRAKE_MS;
    return;
  }
  if (softBrakeStage == 2) {
    if (!timeReached(now, softBrakeUntil)) return;
    stopMotors();
    publishMotorState();
    Serial.println("SOFT BRAKE: stopped");
    return;
  }
  if (kickstartUntil != 0) {
    if (!timeReached(now, kickstartUntil)) return; // Hold breakaway pulse for KICKSTART_MS
    kickstartUntil = 0;
    currentAppliedPwm = motorSpeed;
    ledcWrite(0, currentAppliedPwm);
    ledcWrite(1, currentAppliedPwm);
    lastRampTime = now;
    return;
  }
  if (currentAppliedPwm > motorSpeed) {
    currentAppliedPwm = motorSpeed;
    ledcWrite(0, currentAppliedPwm);
    ledcWrite(1, currentAppliedPwm);
    lastRampTime = now;
    return;
  }
  if (currentAppliedPwm < motorSpeed && (now - lastRampTime >= RAMP_STEP_MS)) {
    lastRampTime = now;
    uint16_t nextPwm = static_cast<uint16_t>(currentAppliedPwm) + RAMP_STEP_VAL;
    currentAppliedPwm = (nextPwm > motorSpeed) ? motorSpeed : static_cast<uint8_t>(nextPwm);
    ledcWrite(0, currentAppliedPwm);
    ledcWrite(1, currentAppliedPwm);
  }
}

void updateFollowMode(uint32_t now) {
  if (!ENABLE_SONAR || !followMode) return;

  switch (followState) {
    case FollowState::IDLE:
    case FollowState::TRACKING: {
      if (timeReached(now, followTimer)) {
        followTimer = now + 80;
        if (distanceCm >= FOLLOW_COMFORT_MIN && distanceCm <= FOLLOW_COMFORT_MAX) {
          if (motion != Motion::STOPPED) stopMotors();
          setServoAngle(90);
        } else if (distanceCm > FOLLOW_COMFORT_MAX && distanceCm <= FOLLOW_MAX_DIST) {
          setServoAngle(90);
          motorSpeed = FOLLOW_SPEED;
          applyMotion(Motion::FORWARD, 220);
        } else if (distanceCm > 0.0f && distanceCm < FOLLOW_COMFORT_MIN) {
          if (distanceCm < FOLLOW_BACKOFF) {
            motorSpeed = FOLLOW_BACK_SPEED;
            applyMotion(Motion::REVERSE, 180);
          } else {
            if (motion != Motion::STOPPED) stopMotors();
          }
        } else {
          if (motion != Motion::STOPPED) stopMotors();
          followState = FollowState::SEARCH_LEFT;
          setServoAngle(45);
          followTimer = now + 250;
        }
      }
      break;
    }

    case FollowState::SEARCH_LEFT: {
      if (timeReached(now, followTimer)) {
        searchDistLeft = readSonarCm();
        followState = FollowState::SEARCH_RIGHT;
        setServoAngle(135);
        followTimer = now + 280;
      }
      break;
    }

    case FollowState::SEARCH_RIGHT: {
      if (timeReached(now, followTimer)) {
        searchDistRight = readSonarCm();
        setServoAngle(90);
        followTimer = now + 150;

        bool foundLeft = (searchDistLeft >= 30.0f && searchDistLeft <= FOLLOW_MAX_DIST);
        bool foundRight = (searchDistRight >= 30.0f && searchDistRight <= FOLLOW_MAX_DIST);

        if (foundLeft && (!foundRight || searchDistLeft < searchDistRight)) {
          followState = FollowState::REALIGN_LEFT;
        } else if (foundRight) {
          followState = FollowState::REALIGN_RIGHT;
        } else {
          followState = FollowState::IDLE;
          followTimer = now + 500;
        }
      }
      break;
    }

    case FollowState::REALIGN_LEFT: {
      if (timeReached(now, followTimer)) {
        motorSpeed = FOLLOW_TURN_SPEED;
        applyMotion(Motion::LEFT, 200);
        followState = FollowState::TRACKING;
        followTimer = now + 250;
      }
      break;
    }

    case FollowState::REALIGN_RIGHT: {
      if (timeReached(now, followTimer)) {
        motorSpeed = FOLLOW_TURN_SPEED;
        applyMotion(Motion::RIGHT, 200);
        followState = FollowState::TRACKING;
        followTimer = now + 250;
      }
      break;
    }
  }
}

void printStatus(uint32_t now) {
  Serial.printf("STATUS fw=2 motion=%s speed=%u dist=%.1fcm front=%s mode=%s wifi=%s ssid=%s ip=%s mqtt=%s",
                motionName(motion), motorSpeed, distanceCm, frontBlocked ? "BLOCKED" : "CLEAR",
                followMode ? "FOLLOW" : "MANUAL",
                WiFi.status() == WL_CONNECTED ? "up" : "down",
                WiFi.status() == WL_CONNECTED ? WiFi.SSID().c_str() : "-",
                WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "-",
                mqtt.connected() ? "up" : "down");
  Serial.println();
}

// ================= MQTT IN =================
Motion actionToMotion(const String& a) {
  String u = a;
  u.trim();
  u.toUpperCase();
  if (u == "FORWARD") return Motion::FORWARD;
  if (u == "BACKWARD" || u == "REVERSE") return Motion::REVERSE;
  if (u == "LEFT") return Motion::LEFT;
  if (u == "RIGHT") return Motion::RIGHT;
  return Motion::STOPPED;
}

void executeMotorCommand(const String& act, long spd, long dur, bool fromMqtt, const char* tag) {
  if (act.equalsIgnoreCase("STOP")) {
    stopMotors();
    if (fromMqtt) publishMotorState();
    return;
  }
  if (act.equalsIgnoreCase("SOFT_STOP")) {
    startSoftBrake();
    if (fromMqtt && motion == Motion::STOPPED) publishMotorState();
    return;
  }
  if (spd < 0 || spd > 255) {
    stopMotors();
    Serial.printf("%s ERROR: speed must be 0..255\n", tag);
    if (fromMqtt) publishMotorState();
    return;
  }
  Motion m = actionToMotion(act);
  if (m == Motion::STOPPED) {
    stopMotors();
    Serial.printf("%s ERROR: invalid action\n", tag);
    if (fromMqtt) publishMotorState();
    return;
  }
  if (dur < 1 || dur > (long)MAX_MOVE_MS) {
    stopMotors();
    Serial.printf("%s ERROR: duration must be 1..2000 ms\n", tag);
    if (fromMqtt) publishMotorState();
    return;
  }
  lastCmdViaMqtt = fromMqtt;
  motorSpeed = static_cast<uint8_t>(spd);
  applyMotion(m, static_cast<uint32_t>(dur));
}

void mqttCallback(char* topic, byte* payload, unsigned int len) {
  String t = String(topic);
  String msg;
  msg.reserve(len + 1);
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];

  if (t == T_SERVOSET) {
    String act = jsonStr(msg, "action");
    if (act.equalsIgnoreCase("nod")) {
      nodServo();
      return;
    }
    long ang = jsonInt(msg, "angle", -1);
    if (ang >= 0 && ang <= 180) {
      setServoAngle((int)ang);
      return;
    }
    return;
  }

  if (t == T_MODESET) {
    String m = jsonStr(msg, "mode");
    if (m.equalsIgnoreCase("follow") || m.equalsIgnoreCase("on")) {
      setFollowMode(true);
    } else {
      setFollowMode(false);
    }
    return;
  }

  if (t != T_MOTORSET) return;

  if (followMode) {
    setFollowMode(false); // manual control overrides follow mode
  }

  String act = jsonStr(msg, "action");
  long spd = jsonInt(msg, "speed", motorSpeed);
  long dur = jsonInt(msg, "duration_ms", 600);
  executeMotorCommand(act, spd, dur, true, "MQTT");
}

void mqttReconnect(uint32_t now) {
  if (mqtt.connected() || WiFi.status() != WL_CONNECTED) return;
  if (lastCmdViaMqtt && motion != Motion::STOPPED) {
    stopMotors(); // Never leave MQTT-driven motors spinning while MQTT is disconnected
    Serial.println("MQTT lost: motors stopped");
  }
  // Never stall local LAN UDP visual-follow steering with blocking TLS handshake while moving
  if (!lastCmdViaMqtt && motion != Motion::STOPPED) return;
  if (lastMqttTry != 0 && now - lastMqttTry < MQTT_RETRY_MS) return;
  lastMqttTry = now;
  net.stop();
  if (mqtt.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASS, T_STATUS, 1, true, "offline")) {
    Serial.println("MQTT connected");
    mqtt.publish(T_STATUS, "online", true);
    mqtt.publish(T_FW, "2", true);
    mqtt.publish(T_IP, WiFi.localIP().toString().c_str(), true);
    mqtt.publish(T_RESET, bootResetReason, true);
    publishMotorState();
    publishSensorStates(true);
    publishModeState();
    mqtt.subscribe(T_MOTORSET, 0); // QoS 0 avoids stale queued joystick bursts on reconnect/stall
    mqtt.subscribe(T_SERVOSET, 1);
    mqtt.subscribe(T_MODESET, 1);
  } else {
    char errBuf[128] = {0};
    int err = net.lastError(errBuf, sizeof(errBuf));
    Serial.printf("MQTT connect failed, rc=%d, tls_err=%d (%s), heap=%u\n", mqtt.state(), err, errBuf, ESP.getFreeHeap());
  }
}

void startOta() {
  if (otaStarted || WiFi.status() != WL_CONNECTED) return;
  ArduinoOTA.setHostname(OTA_HOST);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([]() {
    stopMotors();                       // never flash a moving robot
    Serial.println("OTA: update starting, motors stopped");
  });
  ArduinoOTA.onEnd([]() { Serial.println("OTA: done, rebooting"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.printf("OTA error %u\n", (unsigned)e); });
  ArduinoOTA.begin();
  otaStarted = true;
  Serial.printf("OTA ready: %s.local / %s\n", OTA_HOST, WiFi.localIP().toString().c_str());
}

void startUdp() {
  if (udpStarted || WiFi.status() != WL_CONNECTED) return;
  if (udp.begin(UDP_PORT)) {
    udpStarted = true;
    Serial.printf("UDP ready: %s:%u\n", WiFi.localIP().toString().c_str(), UDP_PORT);
  }
}

void handleUdp() {
  if (!udpStarted || WiFi.status() != WL_CONNECTED) return;
  int pktLen = udp.parsePacket();
  while (pktLen > 0) {
    char buf[256];
    int n = udp.read(buf, min(pktLen, (int)sizeof(buf) - 1));
    if (n > 0) {
      buf[n] = '\0';
      String msg(buf);
      msg.trim();
      if (msg == "PING" || msg == "DISCOVER") {
        udp.beginPacket(udp.remoteIP(), udp.remotePort());
        udp.printf("LAYLA_GR %s", WiFi.localIP().toString().c_str());
        udp.endPacket();
      } else {
        String key = jsonStr(msg, "k");
        if (key == OTA_PASS) {
          String act = jsonStr(msg, "a");
          if (act.length() == 0) act = jsonStr(msg, "action");
          long spd = jsonInt(msg, "s", -1);
          if (spd < 0) spd = jsonInt(msg, "speed", motorSpeed);
          long dur = jsonInt(msg, "d", -1);
          if (dur < 0) dur = jsonInt(msg, "duration_ms", 550);
          if (act.length() > 0) {
            if (followMode) setFollowMode(false);
            executeMotorCommand(act, spd, dur, false, "UDP");
            udp.beginPacket(udp.remoteIP(), udp.remotePort());
            udp.print("OK\n");
            udp.endPacket();
          }
        }
      }
    }
    pktLen = udp.parsePacket();
  }
}

void ensureWifi(uint32_t now) {
  if (WiFi.status() == WL_CONNECTED) return;
  if (!followMode && motion != Motion::STOPPED) {      // lost network while moving over Wi-Fi: stop
    stopMotors();
    Serial.println("WiFi lost: motors stopped");
  }
  if (lastWifiTry != 0 && now - lastWifiTry < WIFI_RETRY_MS) return;
  lastWifiTry = now;
  Serial.println("WiFi: connecting...");
  wifiMulti.run();
}

void handleCommand(String line);

// ================= SERIAL COMMAND HANDLER =================
void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) return;
  const int sep = line.indexOf(' ');
  String command = sep < 0 ? line : line.substring(0, sep);
  String argument = sep < 0 ? "" : line.substring(sep + 1);
  argument.trim();

  if (command == "FOLLOW") {
    if (argument == "ON" || argument == "1") setFollowMode(true);
    else if (argument == "OFF" || argument == "0") setFollowMode(false);
    else Serial.printf("MODE: %s (use FOLLOW ON / FOLLOW OFF)\n", followMode ? "FOLLOW" : "MANUAL");
    return;
  }
  if (command == "MODE") {
    Serial.printf("MODE: %s\n", followMode ? "FOLLOW" : "MANUAL");
    return;
  }
  if (command == "S" || command == "STOP") {
    if (followMode) setFollowMode(false);
    stopMotors();
    publishMotorState();
    Serial.println("OK: STOP");
    return;
  }
  if (command == "NOD") { nodServo(); Serial.println("OK: NOD"); return; }
  if (command == "SERVO") {
    long value = argument.toInt();
    if (argument.length() == 0 || value < 0 || value > 180) { Serial.println("ERROR: use SERVO 0..180"); return; }
    setServoAngle((int)value);
    Serial.printf("OK: servo=%ld\n", value);
    return;
  }
  if (command == "STATUS") { printStatus(millis()); return; }
  if (command == "D") { Serial.printf("distance=%.1f cm front=%s\n", distanceCm, frontBlocked ? "BLOCKED" : "CLEAR"); return; }
  if (command == "V") {
    long value = argument.toInt();
    if (argument.length() == 0 || value < 0 || value > 255) { Serial.println("ERROR: use V 0..255"); return; }
    motorSpeed = (uint8_t)value;
    if (motion != Motion::STOPPED) { ledcWrite(0, motorSpeed); ledcWrite(1, motorSpeed); }
    publishMotorState();
    Serial.printf("OK: speed=%u\n", motorSpeed);
    return;
  }
  Motion requested;
  if (command == "F") requested = Motion::FORWARD;
  else if (command == "B") requested = Motion::REVERSE;
  else if (command == "L") requested = Motion::LEFT;
  else if (command == "R") requested = Motion::RIGHT;
  else { Serial.println("ERROR: use F/B/L/R <ms>, S, V <0-255>, D, STATUS, FOLLOW ON/OFF"); return; }
  if (followMode) setFollowMode(false);
  int secondSep = argument.indexOf(' ');
  long duration = (secondSep > 0) ? argument.substring(0, secondSep).toInt() : argument.toInt();
  if (secondSep > 0) {
    long spd = argument.substring(secondSep + 1).toInt();
    if (spd >= 0 && spd <= 255) motorSpeed = (uint8_t)spd;
  }
  if (duration < 1 || duration > (long)MAX_MOVE_MS) { Serial.println("ERROR: duration must be 1..2000 ms"); return; }
  applyMotion(requested, (uint32_t)duration);
}

const char* resetReasonStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_SW:        return "SW_RESET";
    case ESP_RST_PANIC:     return "CRASH_PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "OTHER_WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

// ================= SETUP / LOOP =================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0); // Disable BOD so motor inrush voltage dip does not reset CPU
  bootResetReason = resetReasonStr(esp_reset_reason());
  Serial.begin(SERIAL_BAUD);
  delay(200);

  // Pull TB6612FNG STBY LOW immediately on boot before touching direction/PWM pins
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  if (ENABLE_SONAR) {
    pinMode(PIN_TRIG, OUTPUT);
    digitalWrite(PIN_TRIG, LOW);
    pinMode(PIN_ECHO, INPUT);
  }

  ledcSetup(0, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_ENB, 1);
  if (ENABLE_SERVO) {
    ledcSetup(SERVO_CHANNEL, SERVO_FREQ, SERVO_BITS);
    ledcAttachPin(PIN_SERVO, SERVO_CHANNEL);
    setServoAngle(90);
  }
  stopMotors();

  const esp_timer_create_args_t deadmanArgs = {
    .callback = &onDeadmanTimer,
    .arg = nullptr,
    .dispatch_method = ESP_TIMER_TASK,
    .name = "motor_deadman",
    .skip_unhandled_events = true
  };
  esp_timer_create(&deadmanArgs, &deadmanTimer);

  WiFi.mode(WIFI_STA);
  // Connect to primary home router first so tablet LAN UDP stays on the same subnet
  WiFi.begin(WIFI_SSID_1, WIFI_PASS_1);
  const uint32_t wifiWaitStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiWaitStart < 4500) {
    delay(100);
  }
  wifiMulti.addAP(WIFI_SSID_1, WIFI_PASS_1);
  wifiMulti.addAP(WIFI_SSID_2, WIFI_PASS_2);
#ifdef WIFI_SSID_3
  wifiMulti.addAP(WIFI_SSID_3, WIFI_PASS_3);
#endif
  if (WiFi.status() != WL_CONNECTED) wifiMulti.run();
  net.setInsecure();
  net.setTimeout(2);
  net.setHandshakeTimeout(3);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setKeepAlive(30);
  mqtt.setBufferSize(512);

  Serial.println();
  Serial.printf("=== LAYLA GR BOOT (firmware v2 - Pure WiFi, reset=%s) ===\n", bootResetReason);
  Serial.println("Commands: F 500 | B 500 | L 300 | R 300 | S | V 125 | D | STATUS | FOLLOW ON/OFF");
}

void enforceMotionSafety(uint32_t now) {
  if (deadmanTripped) {
    stopMotors();
    publishMotorState();
    Serial.println("DEADMAN HW TIMER: motors stopped");
  }
  if (motion != Motion::STOPPED && motionDeadline != 0 && timeReached(now, motionDeadline)) {
    if (softBrakeStage == 0 && (motion == Motion::FORWARD || motion == Motion::REVERSE)) {
      startSoftBrake();
      Serial.println("AUTO SOFT BRAKE: duration elapsed");
    } else {
      stopMotors();
      publishMotorState();
      Serial.println("AUTO STOP: duration elapsed");
    }
  }
}

void loop() {
  const uint32_t now = millis();
  enforceMotionSafety(now);
  ensureWifi(now);
  startUdp();
  handleUdp();
  mqttReconnect(now);
  mqtt.loop();
  startOta();
  if (otaStarted) ArduinoOTA.handle();

  updateSensors(now);
  updateRamping(now);
  updateFollowMode(now);
  publishSensorStates(false);
  if (motion != lastPubMotion || motorSpeed != lastPubSpeed) publishMotorState();

  enforceMotionSafety(millis());

  if (ENABLE_SONAR && now - lastSensorLog >= SENSOR_LOG_MS) {
    lastSensorLog = now;
    Serial.printf("SENSORS dist=%.1fcm front=%s\n", distanceCm, frontBlocked ? "BLOCKED" : "CLEAR");
  }

  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { handleCommand(inputLine); inputLine = ""; }
    else if (inputLine.length() < 80) inputLine += c;
    else { inputLine = ""; stopMotors(); Serial.println("ERROR: command too long; motors stopped"); }
  }
  delay(2);
}
