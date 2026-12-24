// Self-balancing robot: one program for both motor versions.
//
// Board: "ESP32 Dev Module", esp32 by Espressif Systems, version 3.x or 4.x.
// No extra libraries. Choose the motor version in config.h before uploading.
// Open the Serial Monitor at 115200 baud, line ending "Newline", type: help
//
// Wi-Fi and Bluetooth stay off. A network controller can later call the same
// robot.drive(speed, turn) that the "drive" command uses.

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

#include "config.h"
#include "balance_core.h"

using namespace balance;

#if MOTOR_VERSION == ENCODER_MOTORS
static const Hardware HARDWARE = encoderHardware();
static Params defaultParams() { return encoderDefaults(); }
static const char *VERSION_NAME = "encoder motors + TB6612FNG";
static const char *SETTINGS_KEY = "enc1";
#else
static const Hardware HARDWARE = kitHardware();
static Params defaultParams() { return kitDefaults(); }
static const char *VERSION_NAME = "kit motors + L298N";
static const char *SETTINGS_KEY = "kit1";
#endif

static Params params = defaultParams();  // changed only by loop()
static Balancer robot(HARDWARE, params);
// The control task and loop() both use `robot`, so each locks it first.
static SemaphoreHandle_t robotLock;
static Preferences store;
static bool settingsChanged = false;
static bool logOn = false;
static volatile float batteryVolts = BATTERY_FULL_V;
static volatile uint32_t lateSteps = 0;

// ================================================================= motors ===
constexpr int PWM_BITS = 10;
constexpr int PWM_MAX = (1 << PWM_BITS) - 1;

static void motorPins(int pwm, int in1, int in2, float volts, int8_t dir) {
  volts *= dir;
  // The motor voltage is an average: a full pack is chopped down to it.
  const float supply = fmaxf(batteryVolts, BATTERY_CUTOFF_V) - DRIVER_DROP_V;
  const float duty = clampf(fabsf(volts) / supply, 0.0f, 1.0f);
  digitalWrite(in1, volts > 0 ? HIGH : LOW);
  digitalWrite(in2, volts < 0 ? HIGH : LOW);
  ledcWrite(pwm, (uint32_t)(duty * PWM_MAX));
}

static void setMotors(const Outputs &o, const Params &p, bool enabled) {
  if (!enabled) {
    ledcWrite(PIN_LEFT_PWM, 0);
    ledcWrite(PIN_RIGHT_PWM, 0);
    digitalWrite(PIN_STBY, LOW);
    return;
  }
  motorPins(PIN_LEFT_PWM, PIN_LEFT_IN1, PIN_LEFT_IN2, o.leftVolts, p.leftDir);
  motorPins(PIN_RIGHT_PWM, PIN_RIGHT_IN1, PIN_RIGHT_IN2, o.rightVolts, p.rightDir);
  digitalWrite(PIN_STBY, HIGH);
}

static void setupMotors() {
  const int outputs[] = {PIN_LEFT_IN1, PIN_LEFT_IN2, PIN_RIGHT_IN1, PIN_RIGHT_IN2,
                         PIN_STBY, PIN_LEFT_PWM, PIN_RIGHT_PWM};
  for (int pin : outputs) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  ledcAttach(PIN_LEFT_PWM, PWM_HZ, PWM_BITS);
  ledcAttach(PIN_RIGHT_PWM, PWM_HZ, PWM_BITS);
  ledcWrite(PIN_LEFT_PWM, 0);
  ledcWrite(PIN_RIGHT_PWM, 0);
}

// =============================================================== encoders ===
static volatile int32_t leftCount = 0, rightCount = 0;

#if MOTOR_VERSION == ENCODER_MOTORS
// Old and new A/B levels together say which way the wheel moved.
static DRAM_ATTR const int8_t QUAD[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
static volatile uint8_t leftAB = 0, rightAB = 0;

static void ARDUINO_ISR_ATTR leftEncoderISR() {
  leftAB = ((leftAB << 2) | (digitalRead(PIN_LEFT_ENC_A) << 1) | digitalRead(PIN_LEFT_ENC_B)) & 15;
  leftCount = leftCount + QUAD[leftAB];
}
static void ARDUINO_ISR_ATTR rightEncoderISR() {
  rightAB = ((rightAB << 2) | (digitalRead(PIN_RIGHT_ENC_A) << 1) | digitalRead(PIN_RIGHT_ENC_B)) & 15;
  rightCount = rightCount + QUAD[rightAB];
}
static void setupEncoders() {
  const int pins[] = {PIN_LEFT_ENC_A, PIN_LEFT_ENC_B, PIN_RIGHT_ENC_A, PIN_RIGHT_ENC_B};
  for (int pin : pins) pinMode(pin, INPUT_PULLUP);
  leftAB = (digitalRead(PIN_LEFT_ENC_A) << 1) | digitalRead(PIN_LEFT_ENC_B);
  rightAB = (digitalRead(PIN_RIGHT_ENC_A) << 1) | digitalRead(PIN_RIGHT_ENC_B);
  attachInterrupt(PIN_LEFT_ENC_A, leftEncoderISR, CHANGE);
  attachInterrupt(PIN_LEFT_ENC_B, leftEncoderISR, CHANGE);
  attachInterrupt(PIN_RIGHT_ENC_A, rightEncoderISR, CHANGE);
  attachInterrupt(PIN_RIGHT_ENC_B, rightEncoderISR, CHANGE);
}
#else
static void setupEncoders() {}
#endif

// ============================================================ tilt sensor ===
static uint8_t imuAddress = 0;
static volatile uint8_t imuId = 0;

static bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool imuReadBytes(uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)imuAddress, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static bool imuBegin() {
  for (uint8_t address : {0x68, 0x69}) {
    imuAddress = address;
    uint8_t id = 0;
    if (!imuReadBytes(0x75, &id, 1)) continue;
    imuId = id;
    if (!imuWrite(0x6B, 0x80)) continue;  // reset
    delay(100);
    bool ok = imuWrite(0x6B, 0x01);       // wake up, use the gyro clock
    delay(20);
    ok &= imuWrite(0x19, 0x00);           // new readings 1000 times a second
    ok &= imuWrite(0x1A, 0x02);           // smooth out vibration above ~95 Hz
    ok &= imuWrite(0x1B, 0x08);           // gyro range 500 deg/s
    ok &= imuWrite(0x1C, 0x08);           // accelerometer range 4 g
    // MPU-6500 family chips, often sold as MPU-6050, filter the accelerometer
    // with a separate register.
    if (id == 0x70 || id == 0x71 || id == 0x73) ok &= imuWrite(0x1D, 0x02);
    delay(20);
    if (ok) return true;
  }
  imuAddress = 0;
  return false;
}

static bool imuRead(Inputs &in) {
  static uint8_t previous[14];
  static int sameCount = 0;
  if (imuAddress == 0) return false;
  uint8_t b[14];
  if (!imuReadBytes(0x3B, b, sizeof b)) return false;
  // Real readings always flicker. Identical ones mean the sensor has frozen.
  sameCount = memcmp(b, previous, sizeof b) == 0 ? sameCount + 1 : 0;
  memcpy(previous, b, sizeof b);
  if (sameCount >= 10) return false;
  auto axis = [&](int i) { return (float)(int16_t)((b[i] << 8) | b[i + 1]); };
  in.ax = axis(0) / 8192.0f;
  in.ay = axis(2) / 8192.0f;
  in.az = axis(4) / 8192.0f;
  in.gx = axis(8) / 65.5f;
  in.gy = axis(10) / 65.5f;
  in.gz = axis(12) / 65.5f;
  return true;
}

// ================================================================ battery ===
static void readBattery() {
#if BATTERY_SENSE_FITTED
  static bool first = true;
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(PIN_BATTERY);
  const float v = mv / 8 / 1000.0f * BATTERY_DIVIDER;
  batteryVolts = first ? v : batteryVolts + 0.1f * (v - batteryVolts);
  first = false;
#endif
}

// =========================================================== control task ===
// Runs 200 times a second, ahead of everything in loop().
static void controlTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t failures = 0;
  for (;;) {
    // Returns false when this step is already late.
    if (xTaskDelayUntil(&wake, pdMS_TO_TICKS(5)) == pdFALSE) lateSteps = lateSteps + 1;

    Inputs in{};
    in.imuOk = imuRead(in);
    in.leftCount = leftCount;
    in.rightCount = rightCount;
    in.battery = batteryVolts;
    in.batteryOkToStart = in.battery >= BATTERY_MIN_START_V && in.battery <= BATTERY_MAX_V;
    in.batteryOkToRun = in.battery >= BATTERY_CUTOFF_V;

    xSemaphoreTake(robotLock, portMAX_DELAY);
    const Outputs out = robot.step(in);
    const State s = robot.state();
    const Params p = params;
    xSemaphoreGive(robotLock);
    setMotors(out, p, s == State::Balancing || s == State::Testing);

    // Look for a missing sensor once a second. The motors are off by then.
    failures = in.imuOk ? 0 : failures + 1;
    if (failures >= 200) {
      imuBegin();
      failures = 0;
      wake = xTaskGetTickCount();
    }
  }
}

// ========================================================== settings store ===
static void loadSettings() {
  store.begin("balancer", false);
  Params saved;
  if (store.getBytesLength(SETTINGS_KEY) == sizeof saved &&
      store.getBytes(SETTINGS_KEY, &saved, sizeof saved) == sizeof saved)
    params = saved;
  robot.setParams(params);
}

// Saving pauses the processor briefly, so it waits until the motors are off.
static void saveIfSafe(State s) {
  if (!settingsChanged || s == State::Balancing || s == State::Testing) return;
  if (store.putBytes(SETTINGS_KEY, &params, sizeof params) == sizeof params) Serial.println("Settings saved.");
  else Serial.println("Could not save the settings.");
  settingsChanged = false;
}

static void applyParams(const Params &p) {
  xSemaphoreTake(robotLock, portMAX_DELAY);
  params = p;
  robot.setParams(p);
  xSemaphoreGive(robotLock);
  settingsChanged = true;
}

// ============================================================ serial words ===
static const char *stateName(State s) {
  switch (s) {
    case State::Calibrating: return "calibrating, keep it still";
    case State::Idle: return "stopped";
    case State::Testing: return "testing a motor";
    case State::Balancing: return "balancing";
    default: return "safety stop";
  }
}
static const char *reasonName(Reason r) {
  switch (r) {
    case Reason::Stopped: return "you stopped it";
    case Reason::Fell: return "it leaned too far";
    case Reason::WheelStuck: return "a wheel is stuck, or its encoder isn't counting";
    case Reason::FullPower: return "full power for half a second (stuck, lifted, or a motor or sensor direction is wrong)";
    case Reason::Battery: return "battery too low, or its voltage reading is wrong";
    case Reason::Sensor: return "no tilt sensor reading, check its wires";
    case Reason::NotUpright: return "it wasn't held upright and still within 15 s";
    default: return "";
  }
}

static Balancer snapshot() {
  xSemaphoreTake(robotLock, portMAX_DELAY);
  Balancer copy = robot;
  xSemaphoreGive(robotLock);
  return copy;
}

static void printStatus() {
  const Balancer r = snapshot();
  Serial.printf("State: %s%s%s\n", stateName(r.state()), r.reason() == Reason::None ? "" : ", because ", reasonName(r.reason()));
  Serial.printf("Tilt: %.1f deg from balance (sensor reads %.1f)\n", r.tilt(), r.rawTilt());
#if BATTERY_SENSE_FITTED
  Serial.printf("Battery: %.2f V\n", (float)batteryVolts);
#else
  Serial.println("Battery: not measured (BATTERY_SENSE_FITTED is 0)");
#endif
  Serial.printf("Tilt sensor: %s, chip id 0x%02X\n", imuAddress ? "found" : "NOT FOUND", imuId);
#if MOTOR_VERSION == ENCODER_MOTORS
  Serial.printf("Encoder counts: left %ld, right %ld\n", (long)leftCount * params.leftEncDir, (long)rightCount * params.rightEncDir);
#endif
  Serial.printf("Late control steps: %lu\n", (unsigned long)lateSteps);
}

static void printSettings() {
  Serial.printf("kp %.3f   kd %.4f   kv %.2f   kx %.2f   lean %.1f   deadband %.2f   trim %.2f\n",
                params.kp, params.kd, params.kv, params.kx, params.maxLean, params.deadband, params.trim);
  Serial.printf("left motor %+d   right motor %+d   left encoder %+d   right encoder %+d   tilt %+d   front %s   auto %s\n",
                params.leftDir, params.rightDir, params.leftEncDir, params.rightEncDir, params.tiltDir,
                params.frontIsY ? "y" : "x", params.autoStart ? "on" : "off");
}

static void printHelp() {
  Serial.println(
      "\nstatus              what the robot is doing, tilt and battery\n"
      "log on | log off    stream numbers for the Serial Plotter\n"
      "test left 2         turn one wheel at 2 V for 1.5 s (right, or -2, also work)\n"
      "flip left           reverse a direction: left, right, tilt, leftenc, rightenc\n"
      "front x | front y   which arrow on the tilt sensor points to the front or back\n"
      "calibrate           measure the sensor's zero again (keep it still)\n"
      "trim                save the present angle as the balance point\n"
      "start               begin balancing once held upright and still for 1 s\n"
      "stop                motors off (just pressing Enter also stops it)\n"
      "auto on | auto off  start by itself whenever held upright\n"
      "drive 0.1 0         roll at 0.1 m/s; second number turns. Lasts 2 s\n"
      "set kp 1.5          change a setting: kp kd kv kx lean deadband trim\n"
      "settings            show every setting\n"
      "defaults            go back to the original settings\n"
      "The BOOT button also starts and stops the robot.\n");
}

static void stopRobot() {
  xSemaphoreTake(robotLock, portMAX_DELAY);
  robot.stop();
  xSemaphoreGive(robotLock);
}
static void startRobot() {
  xSemaphoreTake(robotLock, portMAX_DELAY);
  robot.start();
  const State s = robot.state();
  xSemaphoreGive(robotLock);
  Serial.println(s == State::Idle ? "Hold the robot upright and still."
                                  : "Not ready yet: wait for calibration, or type stop first.");
}

static bool setNumber(Params &p, const char *name, float v) {
  struct Item { const char *name; float *value; float lo, hi; } items[] = {
      {"kp", &p.kp, 0, 10},       {"kd", &p.kd, 0, 1},          {"kv", &p.kv, 0, 100},
      {"kx", &p.kx, 0, 100},      {"lean", &p.maxLean, 0, 12},  {"deadband", &p.deadband, 0, 3},
      {"trim", &p.trim, -20, 20}};
  for (auto &i : items)
    if (!strcmp(name, i.name)) {
      if (!(v >= i.lo && v <= i.hi)) {
        Serial.printf("%s must be between %.0f and %.0f.\n", name, i.lo, i.hi);
        return false;
      }
      *i.value = v;
      return true;
    }
  Serial.println("Settings are: kp kd kv kx lean deadband trim");
  return false;
}

static void runCommand(char *line) {
  char word[16] = "", a[16] = "", b[16] = "";
  const int n = sscanf(line, "%15s %15s %15s", word, a, b);
  auto is = [&](const char *w) { return !strcmp(word, w); };
  auto number = [](const char *s, float &v) {
    char *end;
    v = strtof(s, &end);
    return end != s && *end == 0 && isfinite(v);
  };
  float v = 0, w = 0;
  Params p = params;

  if (n < 1 || is("stop")) {
    stopRobot();
    Serial.println("Stopped.");
  } else if (is("help")) printHelp();
  else if (is("status")) printStatus();
  else if (is("settings")) printSettings();
  else if (is("start")) startRobot();
  else if (is("log")) logOn = !strcmp(a, "on");
  else if (is("calibrate")) {
    xSemaphoreTake(robotLock, portMAX_DELAY);
    robot.calibrate();
    xSemaphoreGive(robotLock);
  } else if (is("test") && (!strcmp(a, "left") || !strcmp(a, "right"))) {
    if (!number(b, v)) v = 2.0f;
    xSemaphoreTake(robotLock, portMAX_DELAY);
    const bool ok = robot.testMotor(!strcmp(a, "left"), v);
    xSemaphoreGive(robotLock);
    Serial.println(ok ? "Turning. A positive voltage should roll the robot forward." : "Type stop first, then try again.");
  } else if (is("flip")) {
    int8_t *d = !strcmp(a, "left") ? &p.leftDir : !strcmp(a, "right") ? &p.rightDir : !strcmp(a, "tilt") ? &p.tiltDir
              : !strcmp(a, "leftenc") ? &p.leftEncDir : !strcmp(a, "rightenc") ? &p.rightEncDir : nullptr;
    if (!d) {
      Serial.println("Use: flip left, right, tilt, leftenc or rightenc");
    } else if (snapshot().state() == State::Balancing) {
      Serial.println("Type stop first.");
    } else {
      *d = -*d;
      applyParams(p);
    }
  } else if (is("front") && (!strcmp(a, "x") || !strcmp(a, "y"))) {
    if (snapshot().state() == State::Balancing) {
      Serial.println("Type stop first.");
    } else {
      p.frontIsY = a[0] == 'y';
      applyParams(p);
    }
  } else if (is("trim")) {
    const Balancer r = snapshot();
    if (r.state() == State::Balancing || r.state() == State::Calibrating) {
      Serial.println("Type stop first, or wait for calibration.");
    } else if (fabsf(r.rawTilt()) > 20) {
      Serial.println("That is more than 20 degrees from level. Check front x/y and hold it upright.");
    } else {
      p.trim = r.rawTilt();
      applyParams(p);
      Serial.printf("Balance point set to %.2f degrees.\n", p.trim);
    }
  } else if (is("auto") && (!strcmp(a, "on") || !strcmp(a, "off"))) {
    p.autoStart = !strcmp(a, "on");
    applyParams(p);
  } else if (is("drive") && number(a, v)) {
    if (!number(b, w)) w = 0;
    xSemaphoreTake(robotLock, portMAX_DELAY);
    robot.drive(v, w);
    xSemaphoreGive(robotLock);
  } else if (is("set") && number(b, v)) {
    if (setNumber(p, a, v)) {
      applyParams(p);
      printSettings();
    }
  } else if (is("defaults")) {
    if (snapshot().state() == State::Balancing) {
      Serial.println("Type stop first.");
    } else {
      applyParams(defaultParams());
      printSettings();
    }
  } else {
    Serial.println("I don't know that command. Type help.");
  }
}

static void readSerial() {
  static char line[64];
  static size_t len = 0;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[len] = 0;
      len = 0;
      runCommand(line);
    } else if (len < sizeof line - 1) {
      line[len++] = tolower(c);
    }
  }
}

// ======================================================= button and light ===
static void readButton() {
  static uint32_t changedAt = 0;
  static bool wasDown = false;
  const bool down = digitalRead(PIN_BUTTON) == LOW;
  if (down == wasDown || millis() - changedAt < 50) return;
  changedAt = millis();
  wasDown = down;
  if (!down) return;
  const Balancer r = snapshot();
  if (r.state() == State::Balancing || r.state() == State::Testing || r.waitingToStart()) stopRobot();
  else startRobot();
}

// On: balancing. Slow blink: ready. Fast blink: safety stop. Flicker: calibrating.
static void showLight(State s) {
  const uint32_t t = millis();
  bool on = true;
  if (s == State::Idle) on = t % 1000 < 100;
  else if (s == State::Fault) on = t % 250 < 125;
  else if (s == State::Calibrating) on = t % 100 < 50;
  digitalWrite(PIN_LED, on);
}

// ================================================================== setup ===
void setup() {
  setupMotors();  // first, so the wheels stay still
  Serial.begin(115200);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  setupEncoders();
  readBattery();
  delay(200);
  Serial.printf("\nSelf-balancing robot, %s. Type help for commands.\n", VERSION_NAME);

  robotLock = xSemaphoreCreateMutex();
  loadSettings();
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(4);  // ms, so a loose wire can't freeze the control loop
  if (!imuBegin()) Serial.println("Tilt sensor not found. Check SDA 21, SCL 22, 3V3 and GND.");
  Serial.println("Keep the robot still for 2 seconds.");
  xTaskCreatePinnedToCore(controlTask, "control", 4096, nullptr, configMAX_PRIORITIES - 3, nullptr, 1);
}

void loop() {
  static State lastState = State::Calibrating;
  static Reason lastReason = Reason::None;
  static uint32_t batteryAt = 0, logAt = 0;

  readSerial();
  readButton();
  const Balancer r = snapshot();
  showLight(r.state());
  if (r.state() != lastState || r.reason() != lastReason) {
    lastState = r.state();
    lastReason = r.reason();
    Serial.printf("> %s%s%s\n", stateName(lastState), lastReason == Reason::None ? "" : ": ", reasonName(lastReason));
  }
  saveIfSafe(r.state());
  if (millis() - batteryAt >= 50) {
    batteryAt = millis();
    readBattery();
  }
  if (logOn && millis() - logAt >= 50) {
    logAt = millis();
    Serial.printf("tilt:%.2f,target:%.2f,volts:%.2f,speed_cm_s:%.1f,battery:%.2f\n", r.tilt(), r.targetTilt(),
                  r.volts(), r.speed() * 100, (float)batteryVolts);
  }
  delay(5);
}
