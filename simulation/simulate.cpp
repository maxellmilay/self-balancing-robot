// Runs the robot's real balance_core.h against a simplified robot model.
// Build: g++ -O2 -std=c++17 -I../balancing_robot simulate.cpp -o simulate
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <random>
#include <string>
#include <functional>
#include "balance_core.h"
using namespace balance;

struct Plant {
  // Estimated sizes from the design document, not measurements.
  double M = 0.50, L = 0.075, Jb = 0.0016;  // body mass, height above axle, inertia
  double mw = 0.10, r = 0.0325, Jw = 5e-5;  // both wheels
  double kt, w0;                            // N·m per volt (both), rad/s per volt
  double fric;                              // V lost to friction
  double slack = 0;                         // rad of gear play at the wheel
  double Jr;                                // both rotors seen at the wheel
  double sensorH = 0.02;
};
inline Plant kitPlant() { Plant p; p.kt = 2 * 0.078 / 6; p.w0 = 26.2 / 6; p.fric = 0.8; p.slack = 3 / DEG; p.Jr = 2e-4; return p; }
inline Plant encPlant() { Plant p; p.M = 0.60; p.L = 0.065; p.kt = 2 * 0.245 / 12; p.w0 = 29.5 / 12; p.fric = 0.6; p.slack = 1 / DEG; p.Jr = 2e-4; return p; }

struct Test {
  Hardware hw; Params prm; Plant pl;
  double tilt0 = 0;       // deg at the moment it starts
  double sensorErr = 0;   // deg
  double pushAt = -1, pushNs = 0;
  double seconds = 10;
  double driveFrom = -1, driveTo = -1, driveSpeed = 0;
  bool lockWheels = false; double imuDeadAt = -1; double lowBatteryAt = -1; bool lifted = false;
  unsigned seed = 1;
  bool print = false;
  bool wrongMotorDir = false;
};
struct Result { bool up; double maxTilt, x, rmsTilt, xAtDriveEnd, xMin, xMax; Reason why; State st; double tEnd; double rmsV; };

Result run(const Test &t) {
  std::mt19937 rng(t.seed); std::normal_distribution<double> n(0, 1);
  Balancer b(t.hw, t.prm);
  const Plant &p = t.pl;
  double th = 0, thd = 0, x = 0, v = 0, m = 0, md = 0;  // m: motor shaft angle relative to body, at wheel scale
  double fwdAcc = 0;
  const double g = 9.81, h = 2e-5; const int sub = (int)std::lround(DT / h);
  double bias[3] = {1.2, -0.8, 0.5};
  Outputs cmd{0, 0}, pending{0, 0};
  auto sense = [&](double now) {
    Inputs in{}; double e = t.sensorErr / DEG;
    in.imuOk = !(t.imuDeadAt >= 0 && now > t.imuDeadAt);
    double a = fwdAcc / g;
    double fx = -std::sin(th + e) + a * std::cos(th + e), fz = std::cos(th + e) + a * std::sin(th + e);
    in.ax = fx + 0.02 * n(rng); in.ay = 0.01 * n(rng); in.az = fz + 0.02 * n(rng);
    in.gx = bias[0] + 0.1 * n(rng); in.gy = thd * DEG + bias[1] + 0.1 * n(rng); in.gz = bias[2] + 0.1 * n(rng);
    if (t.hw.hasEncoders) in.leftCount = in.rightCount = (int32_t)std::floor(m / 6.2831853 * t.hw.countsPerRev);
    in.batteryOkToStart = true; in.batteryOkToRun = !(t.lowBatteryAt >= 0 && now > t.lowBatteryAt); in.battery = 11.5;
    return in;
  };
  // Calibrate while still, then hold it upright until it starts.
  int guard = 0;
  while (b.state() == State::Calibrating && guard++ < 2000) b.step(sense(-1));
  b.start();
  while (b.state() != State::Balancing && guard++ < 4000) b.step(sense(-1));
  Result R{}; if (b.state() != State::Balancing) { R.why = b.reason(); R.st = b.state(); return R; }

  if (t.tilt0 != 0) {  // the hand tips it over 0.1 s, motors held off
    double w = t.tilt0 / DEG / 0.1; thd = w;
    for (int k = 0; k < 20; k++) { th += w * DT; m = -th; b.step(sense(-1)); }
    thd = 0;
  }
  x = v = 0; double s2 = 0, v2 = 0; long c = 0; R.up = true;
  int steps = (int)(t.seconds / DT);
  for (int k = 0; k < steps; k++) {
    double now = k * DT;
    if (now >= t.driveFrom && now < t.driveTo) b.drive(t.driveSpeed, 0);
    else if (t.driveTo > 0 && now >= t.driveTo && now < t.driveTo + DT) { b.drive(0, 0); R.xAtDriveEnd = x; }
    cmd = pending; pending = b.step(sense(now));  // one step late, like the real loop
    double u = 0.5 * (cmd.leftVolts + cmd.rightVolts) * (t.wrongMotorDir ? -1 : 1);
    if (b.state() != State::Balancing) { R.up = false; R.tEnd = now; break; }
    if (t.pushAt >= 0 && std::fabs(now - t.pushAt) < DT / 2) thd += t.pushNs / (p.M * p.L + 1e-9) * (p.M * p.L * p.L) / (p.Jb + p.M * p.L * p.L);
    for (int i = 0; i < sub; i++) {
      // Motor side: voltage, back-EMF, friction. Then gear play to the wheel.
      double tq = p.kt * (u - md / p.w0);
      double tf = p.kt * p.fric * std::tanh(md / 0.3); tq -= tf;
      double wrel = v / p.r - thd, rel = x / p.r - th;
      double d = m - rel, dd = md - wrel, tc = 0;
      const double K = 60, C = 0.05;
      if (d > p.slack / 2) tc = std::fmax(0, K * (d - p.slack / 2) + C * dd);
      else if (d < -p.slack / 2) tc = std::fmin(0, K * (d + p.slack / 2) + C * dd);
      double mdd = (tq - tc) / p.Jr;
      if (t.lifted) { md += mdd * h; m += md * h; continue; }
      if (t.lockWheels) { v = 0; md = 0; double tdd = (p.M * g * p.L * std::sin(th)) / (p.Jb + p.M * p.L * p.L); thd += tdd * h; th += thd * h; if (std::fabs(th) > 0.2) { th = std::copysign(0.2, th); thd = 0; } continue; }
      double A = p.M + p.mw + p.Jw / (p.r * p.r), B = p.M * p.L * std::cos(th), D = p.Jb + p.M * p.L * p.L;
      double f1 = tc / p.r + p.M * p.L * thd * thd * std::sin(th), f2 = p.M * g * p.L * std::sin(th) - tc;
      double det = A * D - B * B, xdd = (D * f1 - B * f2) / det, tdd = (A * f2 - B * f1) / det;
      v += xdd * h; thd += tdd * h; md += mdd * h; x += v * h; th += thd * h; m += md * h;
      fwdAcc += (xdd + p.sensorH * tdd - fwdAcc) * (h / 0.002);  // sensor's own low-pass
    }
    double deg = std::fabs(th) * DEG; R.maxTilt = std::fmax(R.maxTilt, deg);
    R.xMin = std::fmin(R.xMin, x); R.xMax = std::fmax(R.xMax, x);
    if (now > t.seconds / 2) { s2 += th * th * DEG * DEG; v2 += u * u; c++; }
    if (t.print && k % 20 == 0) std::printf("%.2f tilt=%.2f x=%.3f v=%.3f est=%.3f u=%.2f\n", now, th * DEG, x, v, b.speed(), u);
  }
  R.x = x; R.rmsTilt = c ? std::sqrt(s2 / c) : 0; R.rmsV = c ? std::sqrt(v2 / c) : 0; R.why = b.reason(); R.st = b.state();
  if (R.up) R.tEnd = t.seconds;
  return R;
}

#ifndef NO_MAIN
int failures = 0;
void check(const char *what, bool ok, const std::string &detail) {
  std::printf("%s  %-52s %s\n", ok ? "PASS" : "FAIL", what, detail.c_str()); failures += !ok;
}
std::string fmt(const char *f, double a, double b = 0, double c = 0) { char s[200]; std::snprintf(s, sizeof s, f, a, b, c); return s; }

int main() {
  for (int enc = 0; enc < 2; enc++) {
    Test base; base.hw = enc ? encoderHardware() : kitHardware(); base.prm = enc ? encoderDefaults() : kitDefaults(); base.pl = enc ? encPlant() : kitPlant();
    std::printf("\n%s\n", enc ? "ENCODER MOTORS" : "KIT MOTORS");
    { auto r = run(base); check("stands for 10 s", r.up, fmt("wobble %.2f deg rms, moved %.0f cm, %.1f V rms", r.rmsTilt, r.x * 100, r.rmsV)); }
    { Test t = base; t.sensorErr = 0.5; auto r = run(t); check("stands with a 0.5 deg sensor error", r.up, fmt("moved %.0f cm", r.x * 100)); }
    { double best = 0; for (double a = 2; a <= 38; a += 1) { Test t = base; t.tilt0 = a; if (!run(t).up) break; best = a; } check("recovers from a held tilt", best >= (enc ? 15 : 8), fmt("largest %.0f deg", best)); }
    { Test t = base; t.pushAt = 3; t.pushNs = 0.05; auto r = run(t); check("survives a push of 0.05 N s", r.up, fmt("tilt reached %.1f deg", r.maxTilt)); }
    { Test t = base; t.driveFrom = 2; t.driveTo = 5; t.driveSpeed = 0.1; auto r = run(t); check("drives forward, 0.1 m/s for 3 s", r.up && r.xAtDriveEnd > 0.05, fmt("went %.0f cm", r.xAtDriveEnd * 100)); }
    int ok = 0, all = 0; std::mt19937 rng(7); std::uniform_real_distribution<double> U(-1, 1);
    for (int i = 0; i < 200; i++) { Test t = base; t.seed = i + 1; t.tilt0 = 3 * U(rng); t.sensorErr = 0.5 * U(rng);
      t.pl.M *= 1 + .25 * U(rng); t.pl.L *= 1 + .25 * U(rng); t.pl.Jb *= 1 + .4 * U(rng); t.pl.kt *= 1 + .2 * U(rng); t.pl.fric *= 1 + .4 * U(rng); t.pl.slack *= 1 + .5 * U(rng);
      ok += run(t).up; all++; }
    check("200 robots with random weights, motors, slack", ok >= 190, fmt("%.0f of %.0f stayed up", ok, all));
    std::printf("  safety stops\n");
    { Test t = base; t.wrongMotorDir = true; t.tilt0 = 2; auto r = run(t); check("motors wired backwards: stops", !r.up, fmt("after %.2f s", r.tEnd)); }
    { Test t = base; t.lockWheels = true; t.tilt0 = 6; auto r = run(t); check("wheels jammed: stops", !r.up && r.st == State::Fault, fmt("after %.2f s", r.tEnd)); }
    { Test t = base; t.imuDeadAt = 3; auto r = run(t); check("sensor wire falls off: stops", !r.up && r.why == Reason::Sensor && r.tEnd < 3.05, fmt("%.0f ms later", (r.tEnd - 3) * 1000)); }
    { Test t = base; t.lowBatteryAt = 3; auto r = run(t); check("battery runs low: stops", !r.up && r.why == Reason::Battery, fmt("%.1f s later", r.tEnd - 3)); }
    { Test t = base; t.tilt0 = enc ? 45 : 30; auto r = run(t); check("tipped too far: stops", !r.up, fmt("after %.2f s", r.tEnd)); }
  }
  std::printf("\n%s\n", failures ? "SOME CHECKS FAILED" : "All checks passed");
  return failures != 0;
}
#endif
