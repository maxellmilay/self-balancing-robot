// balance_core.h - the balancing logic, with no ESP32 code in it.
// The same file runs on the robot and in the computer simulation.
//
// Signs: forward is positive. Leaning forward is a positive tilt, and a
// positive voltage rolls the robot forward.
#pragma once
#include <math.h>
#include <stdint.h>

namespace balance {

constexpr float DT = 0.005f;  // 200 steps a second
constexpr float DEG = 57.29578f;

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// ---------------------------------------------------- fixed robot numbers ---
struct Hardware {
  bool hasEncoders;
  float wheelRadius;      // m
  float countsPerRev;     // encoder counts for one wheel turn
  float maxVolts;         // most the motors may be given
  float noLoadRadPerVolt; // free wheel speed per volt
  float fallAngle;        // deg, motors stop beyond this
};

inline Hardware kitHardware() {
  return {false, 0.0325f, 0.0f, 6.0f, 26.2f / 6.0f, 25.0f};
}
inline Hardware encoderHardware() {
  return {true, 0.0325f, 937.0f, 12.0f, 29.5f / 12.0f, 40.0f};
}

// ------------------------------------- settings you can change over serial ---
struct Params {
  float kp;         // volts per degree of tilt
  float kd;         // volts per degree/second
  float kv;         // degrees of lean per m/s of speed error
  float kx;         // degrees of lean per metre rolled away
  float maxLean;    // deg, most the speed loop may ask for
  float deadband;   // volts needed before a wheel starts to turn
  float trim;       // deg, sensor reading at the balance point
  float filterTau;  // s, how slowly the accelerometer corrects the gyro
  int8_t leftDir, rightDir;        // +1 or -1
  int8_t leftEncDir, rightEncDir;  // +1 or -1
  int8_t tiltDir;                  // +1 or -1
  uint8_t frontIsY;                // 0: sensor X arrow faces front/back, 1: Y
  uint8_t autoStart;               // 1: start by itself when held upright
};

inline Params kitDefaults() {
  return {1.5f, 0.045f, 12.0f, 0.0f, 6.0f, 0.4f, 0.0f, 1.0f, 1, 1, 1, 1, 1, 0, 0};
}
inline Params encoderDefaults() {
  return {1.2f, 0.04f, 25.0f, 12.0f, 8.0f, 0.3f, 0.0f, 1.0f, 1, 1, 1, 1, 1, 0, 0};
}

// ----------------------------------------------------------- in and out ---
struct Inputs {
  bool imuOk;
  float ax, ay, az;            // g
  float gx, gy, gz;            // deg/s
  int32_t leftCount, rightCount;
  float battery;               // V
  bool batteryOkToStart, batteryOkToRun;
};

enum class State : uint8_t { Calibrating, Idle, Testing, Balancing, Fault };
enum class Reason : uint8_t { None, Stopped, Fell, WheelStuck, FullPower, Battery, Sensor, NotUpright };

struct Outputs {
  float leftVolts, rightVolts;
};

class Balancer {
 public:
  Balancer(const Hardware &hw, const Params &p) : hw_(hw), p_(p) {}

  void setParams(const Params &p) {
    // A different sensor direction makes the present angle meaningless.
    if (p.tiltDir != p_.tiltDir || p.frontIsY != p_.frontIsY) seeded_ = false;
    p_ = p;
  }

  void calibrate() {
    if (state_ == State::Balancing) return;
    state_ = State::Calibrating;
    calN_ = 0;
  }
  void start() {
    if (state_ == State::Idle || state_ == State::Fault) {
      startRequested_ = true;
      startWait_ = 0;
      uprightTime_ = 0;
      state_ = State::Idle;
      reason_ = Reason::None;
    }
  }
  void stop() {
    startRequested_ = false;
    autoHold_ = true;  // stay stopped, even with automatic start on
    if (state_ == State::Balancing || state_ == State::Testing) {
      state_ = State::Idle;
      reason_ = Reason::Stopped;
    }
  }
  // Turns one wheel for 1.5 s. Only works while the robot is idle.
  bool testMotor(bool left, float volts) {
    if (state_ != State::Idle || startRequested_) return false;
    testLeft_ = left;
    testVolts_ = clampf(volts, -hw_.maxVolts * 0.6f, hw_.maxVolts * 0.6f);
    testTime_ = 1.5f;
    state_ = State::Testing;
    return true;
  }
  // speed in m/s; turn in volts of difference between the wheels.
  // Forgotten after 2 s, so a lost connection can't leave the robot driving.
  void drive(float speed, float turn) {
    driveSpeed_ = clampf(speed, -0.3f, 0.3f);
    driveTurn_ = clampf(turn, -0.25f * hw_.maxVolts, 0.25f * hw_.maxVolts);
    driveTime_ = 2.0f;
  }

  Outputs step(const Inputs &in) {
    Outputs out{0, 0};
    if (!in.imuOk) {
      if (++badReads_ >= 4) {
        if (state_ != State::Fault || reason_ != Reason::Sensor) fault(Reason::Sensor);
        startRequested_ = false;
        seeded_ = false;
        return out;
      }
      // One lost reading: carry on with the last command.
      if (state_ == State::Balancing) return last_;
      return out;
    }
    if (badReads_ >= 4) {  // the sensor came back: its gyro zero may differ
      badReads_ = 0;
      seeded_ = false;
      state_ = State::Calibrating;
      calN_ = 0;
    }
    badReads_ = 0;

    if (state_ == State::Calibrating) {
      calibrateStep(in);
      last_ = out;
      return out;
    }

    updateTilt(in);
    updateSpeed(in);
    const float tilt = tilt_ - p_.trim;

    switch (state_) {
      case State::Testing:
        testTime_ -= DT;
        if (testTime_ <= 0) {
          state_ = State::Idle;
          break;
        }
        (testLeft_ ? out.leftVolts : out.rightVolts) = testVolts_;
        break;
      case State::Idle:
      case State::Fault:
        waitStep(in, tilt);
        break;
      case State::Balancing:
        out = balanceStep(in, tilt);
        break;
      default:
        break;
    }
    last_ = out;
    return out;
  }

  State state() const { return state_; }
  Reason reason() const { return reason_; }
  bool waitingToStart() const { return startRequested_; }
  float rawTilt() const { return tilt_; }
  float tilt() const { return tilt_ - p_.trim; }
  float rate() const { return rate_; }
  float speed() const { return speed_; }
  float position() const { return position_; }
  float targetTilt() const { return target_; }
  float volts() const { return drive_; }
  float gyroNoise() const { return calNoise_; }

 private:
  void fault(Reason r) {
    state_ = State::Fault;
    reason_ = r;
    startRequested_ = false;
    last_ = {0, 0};
  }

  // Robot must stay still for 2 s, so the gyro's zero error can be measured.
  void calibrateStep(const Inputs &in) {
    const float g[3] = {in.gx, in.gy, in.gz};
    if (calN_ == 0)
      for (int i = 0; i < 3; i++) calSum_[i] = 0, calMin_[i] = calMax_[i] = g[i];
    calN_++;
    float spread = 0;
    for (int i = 0; i < 3; i++) {
      calSum_[i] += g[i];
      calMin_[i] = fminf(calMin_[i], g[i]);
      calMax_[i] = fmaxf(calMax_[i], g[i]);
      spread = fmaxf(spread, calMax_[i] - calMin_[i]);
    }
    calNoise_ = spread;
    if (spread > 3.0f) {  // it moved: start again
      calN_ = 0;
      return;
    }
    if (calN_ >= 400) {
      for (int i = 0; i < 3; i++) bias_[i] = calSum_[i] / calN_;
      seeded_ = false;
      state_ = State::Idle;
      reason_ = Reason::None;
    }
  }

  void updateTilt(const Inputs &in) {
    const float fwd = p_.frontIsY ? in.ay : in.ax;
    const float spin = p_.frontIsY ? -(in.gx - bias_[0]) : (in.gy - bias_[1]);
    const float accTilt = atan2f(-fwd * p_.tiltDir, in.az) * DEG;
    rate_ = spin * p_.tiltDir;
    if (!seeded_) {
      tilt_ = accTilt;
      seeded_ = true;
      return;
    }
    tilt_ += rate_ * DT;
    // Trust the accelerometer only when it feels roughly 1 g.
    const float g = sqrtf(in.ax * in.ax + in.ay * in.ay + in.az * in.az);
    if (g > 0.8f && g < 1.2f) tilt_ += (accTilt - tilt_) * (DT / p_.filterTau);
  }

  void updateSpeed(const Inputs &in) {
    if (hw_.hasEncoders) {
      const float perCount = 6.2831853f / hw_.countsPerRev;
      const int32_t dl = (in.leftCount - lastLeft_) * p_.leftEncDir;
      const int32_t dr = (in.rightCount - lastRight_) * p_.rightEncDir;
      lastLeft_ = in.leftCount;
      lastRight_ = in.rightCount;
      if (!haveCounts_) {
        haveCounts_ = true;
        return;
      }
      wheelLeft_ += (dl * perCount / DT - wheelLeft_) * (DT / 0.02f);
      wheelRight_ += (dr * perCount / DT - wheelRight_) * (DT / 0.02f);
      heading_ += (dr - dl) * perCount;
      // The encoder turns with the body, so add the body's own rotation.
      speed_ = (0.5f * (wheelLeft_ + wheelRight_) + rate_ / DEG) * hw_.wheelRadius;
    } else {
      // No wheel sensors: guess the speed from the voltage sent to the motors.
      const float guess = drive_ * hw_.noLoadRadPerVolt * hw_.wheelRadius;
      speed_ += (guess - speed_) * (DT / 0.15f);
    }
  }

  void waitStep(const Inputs &in, float tilt) {
    drive_ = 0;
    speed_ = hw_.hasEncoders ? speed_ : 0;
    const bool upright = fabsf(tilt) < 3.0f && fabsf(rate_) < 15.0f;
    // After a stop, automatic start needs the robot laid down first.
    if (autoHold_ && fabsf(tilt) > 20.0f) autoHold_ = false;

    const bool wantsAuto = p_.autoStart && state_ == State::Idle && !autoHold_;
    if (!startRequested_ && !wantsAuto) {
      uprightTime_ = 0;
      return;
    }
    if (startRequested_ && !upright) {
      startWait_ += DT;
      if (startWait_ > 15.0f) {
        startRequested_ = false;
        reason_ = Reason::NotUpright;
      }
    }
    uprightTime_ = upright ? uprightTime_ + DT : 0;
    if (uprightTime_ < 1.0f) return;
    uprightTime_ = 0;
    startRequested_ = false;
    if (!in.batteryOkToStart) {
      fault(Reason::Battery);
      return;
    }
    state_ = State::Balancing;
    reason_ = Reason::None;
    autoHold_ = false;
    position_ = heading_ = headingGoal_ = speed_ = target_ = 0;
    fullTime_ = stuckLeft_ = stuckRight_ = batteryTime_ = 0;
    driveTime_ = 0;
    tick_ = 0;
  }

  Outputs balanceStep(const Inputs &in, float tilt) {
    Outputs off{0, 0};
    if (fabsf(tilt) > hw_.fallAngle) {
      state_ = State::Idle;  // lets automatic start work after a fall
      reason_ = Reason::Fell;
      drive_ = 0;
      return off;
    }
    batteryTime_ = in.batteryOkToRun ? 0 : batteryTime_ + DT;
    if (batteryTime_ > 1.0f) {
      fault(Reason::Battery);
      return off;
    }

    driveTime_ -= DT;
    const bool driving = driveTime_ > 0;
    const float wantSpeed = driving ? driveSpeed_ : 0;
    const float wantTurn = driving ? driveTurn_ : 0;

    // Speed loop, 50 times a second: lean against any unwanted rolling.
    const float speedError = speed_ - wantSpeed;
    if (tick_++ % 4 == 0) {
      if (hw_.hasEncoders)
        position_ = clampf(position_ + speedError * DT * 4, -0.5f, 0.5f);
      target_ = clampf(-(p_.kv * speedError + p_.kx * position_), -p_.maxLean, p_.maxLean);
    }

    // Tilt loop, 200 times a second.
    float u = p_.kp * (tilt - target_) + p_.kd * rate_;
    u = clampf(u, -hw_.maxVolts, hw_.maxVolts);
    drive_ = u;

    // Steering. With encoders the robot also holds its heading.
    float turn = wantTurn;
    if (hw_.hasEncoders) {
      if (fabsf(wantTurn) > 0.01f) headingGoal_ = heading_;
      else turn = clampf(1.5f * (headingGoal_ - heading_), -2.0f, 2.0f);
    }

    Outputs out;
    out.leftVolts = shape(u - turn);
    out.rightVolts = shape(u + turn);

    // Protection against stalled motors.
    if (hw_.hasEncoders) {
      stuckLeft_ = stuck(out.leftVolts, wheelLeft_) ? stuckLeft_ + DT : 0;
      stuckRight_ = stuck(out.rightVolts, wheelRight_) ? stuckRight_ + DT : 0;
      if (stuckLeft_ > 0.3f || stuckRight_ > 0.3f) {
        fault(Reason::WheelStuck);
        return off;
      }
    }
    fullTime_ = fabsf(u) > 0.95f * hw_.maxVolts ? fullTime_ + DT : 0;
    if (fullTime_ > 0.5f) {  // also catches wheels spinning in the air
      fault(Reason::FullPower);
      return off;
    }
    return out;
  }

  bool stuck(float volts, float wheel) const {
    return fabsf(volts) > 0.4f * hw_.maxVolts && fabsf(wheel) < 0.5f;
  }

  // Adds the voltage lost to friction, smoothly around zero so it won't buzz.
  float shape(float u) const {
    const float extra = p_.deadband * clampf(u / 0.3f, -1.0f, 1.0f);
    return clampf(u + extra, -hw_.maxVolts, hw_.maxVolts);
  }

  Hardware hw_;
  Params p_;
  State state_ = State::Calibrating;
  Reason reason_ = Reason::None;
  Outputs last_{0, 0};
  int badReads_ = 0;

  int calN_ = 0;
  float calSum_[3]{}, calMin_[3]{}, calMax_[3]{}, bias_[3]{}, calNoise_ = 0;

  bool seeded_ = false;
  float tilt_ = 0, rate_ = 0;

  bool haveCounts_ = false;
  int32_t lastLeft_ = 0, lastRight_ = 0;
  float wheelLeft_ = 0, wheelRight_ = 0, speed_ = 0, position_ = 0;
  float heading_ = 0, headingGoal_ = 0;

  bool startRequested_ = false, autoHold_ = false;
  float startWait_ = 0, uprightTime_ = 0;

  bool testLeft_ = true;
  float testVolts_ = 0, testTime_ = 0;

  float driveSpeed_ = 0, driveTurn_ = 0, driveTime_ = 0;
  float target_ = 0, drive_ = 0;
  float fullTime_ = 0, stuckLeft_ = 0, stuckRight_ = 0, batteryTime_ = 0;
  uint32_t tick_ = 0;
};

}  // namespace balance
