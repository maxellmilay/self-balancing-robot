// config.h - everything you may need to change before uploading.
#pragma once

// ---------------------------------------------------------------- version ---
#define KIT_MOTORS 1      // line follower motors + L298N, no wheel sensors
#define ENCODER_MOTORS 2  // JGA25-370 12 V motors with encoders + TB6612FNG

#define MOTOR_VERSION KIT_MOTORS   // <-- choose KIT_MOTORS or ENCODER_MOTORS

// Set to 0 only while the 100k/27k battery divider on pin 35 is not fitted.
// The program then assumes a full 12.6 V pack and CANNOT warn about a low one.
#define BATTERY_SENSE_FITTED 1

// ------------------------------------------------------------------- pins ---
// Same pin map for both versions. Names in brackets are the L298N labels.
constexpr int PIN_SDA = 21;
constexpr int PIN_SCL = 22;

constexpr int PIN_LEFT_PWM = 25;    // PWMA  [ENA]
constexpr int PIN_LEFT_IN1 = 26;    // AIN1  [IN1]
constexpr int PIN_LEFT_IN2 = 27;    // AIN2  [IN2]
constexpr int PIN_RIGHT_PWM = 33;   // PWMB  [ENB]
constexpr int PIN_RIGHT_IN1 = 32;   // BIN1  [IN3]
constexpr int PIN_RIGHT_IN2 = 13;   // BIN2  [IN4]
constexpr int PIN_STBY = 23;        // TB6612FNG only

constexpr int PIN_LEFT_ENC_A = 16;  // encoder version only
constexpr int PIN_LEFT_ENC_B = 17;
constexpr int PIN_RIGHT_ENC_A = 18;
constexpr int PIN_RIGHT_ENC_B = 19;

constexpr int PIN_BATTERY = 35;     // middle of the 100k / 27k divider
constexpr int PIN_BUTTON = 0;       // BOOT button on the ESP32 board
constexpr int PIN_LED = 2;          // blue LED on most ESP32 DevKit boards

// Pin 34 (tilt sensor INT) is wired in the design but this program doesn't
// need it: the ESP32's own clock starts each reading.

// ---------------------------------------------------------------- battery ---
constexpr float BATTERY_DIVIDER = (100.0f + 27.0f) / 27.0f;
constexpr float BATTERY_FULL_V = 12.6f;
constexpr float BATTERY_MIN_START_V = 10.2f;  // 3.4 V per cell: won't start below
constexpr float BATTERY_CUTOFF_V = 9.6f;      // 3.2 V per cell: stops the motors
constexpr float BATTERY_MAX_V = 13.2f;        // above this the divider is wrong

// ----------------------------------------------------------------- driver ---
#if MOTOR_VERSION == KIT_MOTORS
constexpr float DRIVER_DROP_V = 1.4f;   // voltage lost inside the L298N
constexpr int PWM_HZ = 5000;
#elif MOTOR_VERSION == ENCODER_MOTORS
constexpr float DRIVER_DROP_V = 0.3f;   // voltage lost inside the TB6612FNG
constexpr int PWM_HZ = 20000;
#else
#error "MOTOR_VERSION must be KIT_MOTORS or ENCODER_MOTORS"
#endif
