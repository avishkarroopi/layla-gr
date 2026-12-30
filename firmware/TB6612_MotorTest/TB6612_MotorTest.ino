/*
 * LAYLA GR - TB6612FNG 4WD Motor & GPIO Diagnostic Sketch
 *
 * Step 1: Tests Channel A motors individually (Forward, Reverse, PWM speed ramp)
 * Step 2: Tests Channel B motors individually (Forward, Reverse, PWM speed ramp)
 * Step 3: Tests 4WD coordinated movements (Forward, Reverse, Left, Right)
 * Step 4: Tests STBY pin enable/standby behavior
 *
 * ESP32 GPIO Mapping:
 *   PWMA -> 25 | AIN1 -> 26 | AIN2 -> 27
 *   STBY -> 14
 *   BIN1 -> 18 | BIN2 -> 19 | PWMB -> 23
 *
 * NOTE: GPIO 18/19 were previously Servo/Echo on L298N wiring — ensure those old
 *       wires are disconnected from GPIO 18 & 19 before running this sketch.
 *
 * Serial Monitor @ 115200 baud commands:
 *   AUTO          -> Run full guided sequence (Ch A -> Ch B -> PWM ramp -> 4WD F/R/L/R)
 *   A [speed]     -> Test Channel A only (Forward then Reverse)
 *   B [speed]     -> Test Channel B only (Forward then Reverse)
 *   PWM           -> Test PWM speed control (130 -> 190 -> 255) on both channels
 *   F [speed]     -> 4WD Forward (1.5s)
 *   R [speed]     -> 4WD Reverse (1.5s)
 *   L [speed]     -> 4WD Turn Left (1.0s)
 *   T [speed]     -> 4WD Turn Right (1.0s)
 *   STBY ON/OFF   -> Enable or standby TB6612FNG driver
 *   S             -> Emergency Stop + Standby
 */

#include <Arduino.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ================= PIN MAPPING (TB6612FNG) =================
constexpr uint8_t PIN_PWMA = 25;
constexpr uint8_t PIN_AIN1 = 26;
constexpr uint8_t PIN_AIN2 = 27;
constexpr uint8_t PIN_STBY = 14;
constexpr uint8_t PIN_BIN1 = 18;
constexpr uint8_t PIN_BIN2 = 19;
constexpr uint8_t PIN_PWMB = 23;

// Flip to true if BOTH wheels on a side spin backwards when commanded Forward
constexpr bool INVERT_CHANNEL_A = false;
constexpr bool INVERT_CHANNEL_B = true;  // Right side (Ch B) was reversed in Step 2

// Swap A/B logical sides if Left turns Right and Right turns Left
// Step 1 & 2 verified: Channel A = Left side motors, Channel B = Right side motors
constexpr bool SWAP_LEFT_RIGHT_CHANNELS = true;

// ================= PWM CONFIG (ESP32 Arduino Core 2.x) =================
constexpr uint8_t  PWM_CH_A   = 0;
constexpr uint8_t  PWM_CH_B   = 1;
constexpr uint32_t PWM_FREQ   = 20000; // 20 kHz quiet PWM for TB6612FNG (supports up to 100 kHz)
constexpr uint8_t  PWM_BITS   = 8;     // 0..255

constexpr uint8_t DEFAULT_TEST_SPEED = 180;
constexpr uint32_t DEAD_TIME_MS      = 120;

String cmdLine;

// Drive a single TB6612 channel: dir > 0 = forward, dir < 0 = reverse, dir == 0 = coast stop
void driveChannelRaw(bool isChannelA, int8_t dir, uint8_t pwm) {
  const uint8_t in1 = isChannelA ? PIN_AIN1 : PIN_BIN1;
  const uint8_t in2 = isChannelA ? PIN_AIN2 : PIN_BIN2;
  const uint8_t ch  = isChannelA ? PWM_CH_A : PWM_CH_B;
  const bool inv    = isChannelA ? INVERT_CHANNEL_A : INVERT_CHANNEL_B;

  int8_t actualDir = inv ? -dir : dir;

  if (actualDir > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    ledcWrite(ch, pwm);
  } else if (actualDir < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    ledcWrite(ch, pwm);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    ledcWrite(ch, 0);
  }
}

void setStandby(bool activeEnable) {
  digitalWrite(PIN_STBY, activeEnable ? HIGH : LOW);
  Serial.printf("[STBY] Driver %s (GPIO %u = %s)\n",
                activeEnable ? "ENABLED" : "STANDBY",
                PIN_STBY,
                activeEnable ? "HIGH" : "LOW");
}

void stopAll(bool enterStandby = false) {
  driveChannelRaw(true, 0, 0);
  driveChannelRaw(false, 0, 0);
  if (enterStandby) {
    setStandby(false);
  }
}

void setSides(int8_t leftDir, uint8_t leftPwm, int8_t rightDir, uint8_t rightPwm) {
  setStandby(true);
  if (SWAP_LEFT_RIGHT_CHANNELS) {
    // Channel A = Left, Channel B = Right
    driveChannelRaw(true, leftDir, leftPwm);
    driveChannelRaw(false, rightDir, rightPwm);
  } else {
    // Channel A = Right, Channel B = Left
    driveChannelRaw(false, leftDir, leftPwm);
    driveChannelRaw(true, rightDir, rightPwm);
  }
}

void testSingleChannel(bool isChannelA, uint8_t speed) {
  const char* label = isChannelA ? "Channel A (AO1/AO2, GPIOs 25/26/27)" : "Channel B (BO1/BO2, GPIOs 23/18/19)";
  Serial.printf("\n--- Testing %s individually (speed=%u) ---\n", label, speed);
  stopAll(false);
  delay(DEAD_TIME_MS);

  setStandby(true);
  Serial.printf("  -> %s FORWARD for 2000 ms\n", label);
  driveChannelRaw(isChannelA, +1, speed);
  delay(2000);

  Serial.println("  -> COAST STOP (1000 ms)");
  driveChannelRaw(isChannelA, 0, 0);
  delay(1000);

  Serial.printf("  -> %s REVERSE for 2000 ms\n", label);
  driveChannelRaw(isChannelA, -1, speed);
  delay(2000);

  stopAll(true);
  Serial.printf("--- %s test complete ---\n", label);
}

void testPwmSpeedControl() {
  Serial.println("\n--- Testing PWM Speed Control on Both Channels (Forward) ---");
  stopAll(false);
  delay(DEAD_TIME_MS);
  setStandby(true);

  const uint8_t levels[] = {130, 185, 255};
  for (uint8_t pwm : levels) {
    Serial.printf("  -> Both channels FORWARD at PWM=%u for 1200 ms\n", pwm);
    setSides(+1, pwm, +1, pwm);
    delay(1200);
  }

  stopAll(true);
  Serial.println("--- PWM test complete ---");
}

void runCoordinatedMove(const char* name, int8_t leftDir, int8_t rightDir, uint8_t speed, uint32_t ms) {
  Serial.printf("  -> 4WD %-8s (speed=%u, %lu ms)\n", name, speed, (unsigned long)ms);
  stopAll(false);
  delay(DEAD_TIME_MS);
  setSides(leftDir, speed, rightDir, speed);
  delay(ms);
  stopAll(false);
  delay(400);
}

void test4WDMovements(uint8_t speed) {
  Serial.printf("\n--- Testing 4WD Coordinated Movements (speed=%u) ---\n", speed);
  runCoordinatedMove("FORWARD", +1, +1, speed, 1500);
  runCoordinatedMove("REVERSE", -1, -1, speed, 1500);
  runCoordinatedMove("LEFT",    -1, +1, max<uint8_t>(speed, 210), 1000);
  runCoordinatedMove("RIGHT",   +1, -1, max<uint8_t>(speed, 210), 1000);
  stopAll(true);
  Serial.println("--- 4WD movements complete (Driver in STANDBY) ---");
}

void runFullAutoSuite() {
  Serial.println("\n====================================================");
  Serial.println("  TB6612FNG FULL DIAGNOSTIC SEQUENCE STARTING");
  Serial.println("  (Ensure wheels are lifted off the floor!)");
  Serial.println("====================================================");
  delay(1500);

  // Step 1: Test Channel A motors separately
  testSingleChannel(true, DEFAULT_TEST_SPEED);
  delay(600);

  // Step 2: Test Channel B motors separately
  testSingleChannel(false, DEFAULT_TEST_SPEED);
  delay(600);

  // Step 3: Test PWM speed steps (Low -> Medium -> Max)
  testPwmSpeedControl();
  delay(600);

  // Step 4: Test 4WD Forward / Reverse / Left / Right
  test4WDMovements(DEFAULT_TEST_SPEED);

  Serial.println("\nALL TESTS FINISHED. Send AUTO, A, B, PWM, F, R, L, T, STBY ON/OFF, or S.");
}

void printHelp() {
  Serial.println("\nCommands: AUTO | A [spd] | B [spd] | PWM | F [spd] | R [spd] | L [spd] | T [spd] | STBY ON/OFF | S");
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  line.toUpperCase();

  int sp = line.indexOf(' ');
  String cmd = (sp < 0) ? line : line.substring(0, sp);
  String arg = (sp < 0) ? "" : line.substring(sp + 1);
  arg.trim();
  uint8_t spd = (arg.length() > 0) ? static_cast<uint8_t>(constrain(arg.toInt(), 0, 255)) : DEFAULT_TEST_SPEED;

  if (cmd == "AUTO") {
    runFullAutoSuite();
  } else if (cmd == "A") {
    testSingleChannel(true, spd);
  } else if (cmd == "B") {
    testSingleChannel(false, spd);
  } else if (cmd == "PWM") {
    testPwmSpeedControl();
  } else if (cmd == "F") {
    runCoordinatedMove("FORWARD", +1, +1, spd, 1500);
    stopAll(true);
  } else if (cmd == "R") {
    runCoordinatedMove("REVERSE", -1, -1, spd, 1500);
    stopAll(true);
  } else if (cmd == "L") {
    runCoordinatedMove("LEFT", -1, +1, spd, 1000);
    stopAll(true);
  } else if (cmd == "T") {
    runCoordinatedMove("RIGHT", +1, -1, spd, 1000);
    stopAll(true);
  } else if (cmd == "STBY") {
    setStandby(arg == "ON" || arg == "1");
  } else if (cmd == "S") {
    stopAll(true);
    Serial.println("STOPPED + STANDBY");
  } else {
    printHelp();
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  // Pull STBY LOW immediately on boot before configuring PWM/direction pins
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);

  ledcSetup(PWM_CH_A, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_PWMA, PWM_CH_A);
  ledcSetup(PWM_CH_B, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_PWMB, PWM_CH_B);

  stopAll(true);

  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== TB6612FNG ESP32 TEST READY (Interactive Mode, Motors STOPPED) ===");
  printHelp();
}

void loop() {
  while (Serial.available()) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      handleCommand(cmdLine);
      cmdLine = "";
    } else if (cmdLine.length() < 64) {
      cmdLine += c;
    }
  }
}
