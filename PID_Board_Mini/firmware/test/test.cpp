// Runs the real flight code (lib/flight) on a PC, against a model of the analog PID board and of the quad.
// Numbers: circuit from the schematic, quad from sim/quad_plant/quad_params.m.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include "flight.h"

static int fails = 0;
#define CHECK(c, ...) do { bool k_ = (c); if (!k_) fails++; printf("%s  ", k_ ? "ok  " : "FAIL"); printf(__VA_ARGS__); puts(""); } while (0)
static unsigned seed = 1;
static double rnd() { seed = seed * 1664525u + 1013904223u; return (seed >> 8) / 8388608.0 - 1; }
static double gauss() { return (rnd() + rnd() + rnd() + rnd()) * 0.866; }
static double lim(double x, double a) { return x < -a ? -a : x > a ? a : x; }

struct Pots { double kp = 20e3, ki = 80e3, kd = 90e3, go = 23.8e3; bool fitted = true; };

struct Axis {                       // one analog channel, voltages from VG
  Pots p; bool yaw = false;
  double fr = 0, fc = 0, fa = 0, i = 0, d1 = 0, d2 = 0, u = 0, offset = 0;
  static void rc(double &v, double in, double rin, double dt) { v += ((in - v) / 1e3 - v / rin) / 1e-6 * dt; }
  void step(double rate, double cmd, double ang_n, bool run, double dt) {
    double e;
    rc(fr, rate, 10e3, dt);
    if (yaw) { rc(fc, cmd, 10e3, dt); e = -(fr + fc); }
    else { rc(fc, cmd, 22e3, dt); rc(fa, ang_n, 22e3, dt); e = lim((fc + fa) * (10e3 + p.go) / 22e3, 2.3) - fr; }
    e = lim(e, 2.3);
    if (!p.fitted) { u = 2.3; return; }                         // open feedback: the op-amps hit a rail
    double kp = lim(e * (4.7e3 + p.kp) / 47e3, 2.3);
    if (run) i += (e / (((yaw ? 15e3 : 33e3) + p.ki) * 1e-6) - i) * dt; else i *= exp(-dt / 100e-6);
    i = lim(i, 0.75);
    double d = 0;
    if (!yaw) {                                                 // Kd s / ((1 + 2.7 ms s)(1 + Rd 10 nF s))
      double hp = (e - d1) / 2.7e-3; d1 += hp * dt;
      d2 += ((47e3 + p.kd) * 100e-9 * hp - d2) / ((47e3 + p.kd) * 10e-9) * dt; d = lim(d2, 2.3);
    }
    u = lim(kp + i + d + offset, 2.3);
  }
};
struct Board {
  Axis ax[3]; double dac[D_COUNT] = {};
  Board() { ax[2].yaw = true; ax[2].p.kp = 70e3; ax[2].p.ki = 20e3; ax[1].p.go = 22.5e3; }
  void latch(const Outputs &o) { for (int k = 0; k < D_COUNT; k++) dac[k] = lround(lim(o.dac[k], 2.49) / 2.5 * 2048) * 2.5 / 2048; }
  void step(bool run, double dt) {
    ax[0].step(dac[D_ROLL_RATE], dac[D_ROLL_CMD], dac[D_ROLL_ANGLE_N], run, dt);
    ax[1].step(dac[D_PITCH_RATE], dac[D_PITCH_CMD], dac[D_PITCH_ANGLE_N], run, dt);
    ax[2].step(dac[D_YAW_RATE], dac[D_YAW_CMD_N], 0, run, dt);
  }
};

struct Quad {                       // rigid body, FRD axes
  double w[4] = {}, om[3] = {}, R[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, v[3] = {}, f[3] = {0, 0, -9.80665}; bool held = true;
  void step(const double us[4], double dt) {
    static const double x[4] = {-.0745, .0745, -.0745, .0745}, y[4] = {.087, .087, -.087, -.087}, spin[4] = {1, -1, -1, 1}, J[3] = {1.62e-3, 1.87e-3, 3.14e-3};
    const double Kt = 1 / 188.5, m = 0.65, V = 15.2;
    double T = 0, M[3] = {};
    for (int k = 0; k < 4; k++) {
      double duty = us[k] < 1045 ? 0 : (us[k] - 1000) / 1000, I = duty > 0 ? lim((duty * V - w[k] * Kt) / 0.14, 30) : 0;
      double Q = Kt * (I - 1.2 * tanh(w[k] / 50)), t = 1.32e-6 * w[k] * w[k];
      w[k] += (Q - 1.4e-8 * w[k] * w[k]) / 5.3e-6 * dt; if (w[k] < 0) w[k] = 0;
      T += t; M[0] += -y[k] * t; M[1] += x[k] * t; M[2] += -spin[k] * Q;
    }
    if (held) return;
    double a[3] = {(M[0] + (J[1] - J[2]) * om[1] * om[2]) / J[0], (M[1] + (J[2] - J[0]) * om[2] * om[0]) / J[1], (M[2] + (J[0] - J[1]) * om[0] * om[1]) / J[2]};
    for (int k = 0; k < 3; k++) om[k] += a[k] * dt;
    double vb[3];
    for (int k = 0; k < 3; k++) vb[k] = R[0][k] * v[0] + R[1][k] * v[1] + R[2][k] * v[2];
    for (int k = 0; k < 3; k++) f[k] = -0.3 * vb[k]; f[2] -= T / m;
    for (int k = 0; k < 3; k++) v[k] += (R[k][0] * f[0] + R[k][1] * f[1] + R[k][2] * f[2] + (k == 2 ? 9.80665 : 0)) * dt;
    double N[3][3];
    for (int r = 0; r < 3; r++) { N[r][0] = R[r][0] + (R[r][1] * om[2] - R[r][2] * om[1]) * dt; N[r][1] = R[r][1] + (R[r][2] * om[0] - R[r][0] * om[2]) * dt; N[r][2] = R[r][2] + (R[r][0] * om[1] - R[r][1] * om[0]) * dt; }
    double n0 = 0, n1 = 0, dd = 0;
    for (int r = 0; r < 3; r++) n0 += N[r][0] * N[r][0];
    for (int r = 0; r < 3; r++) { N[r][0] /= sqrt(n0); dd += N[r][0] * N[r][1]; }
    for (int r = 0; r < 3; r++) { N[r][1] -= dd * N[r][0]; n1 += N[r][1] * N[r][1]; }
    for (int r = 0; r < 3; r++) N[r][1] /= sqrt(n1);
    for (int r = 0; r < 3; r++) { int p = (r + 1) % 3, q = (r + 2) % 3; N[r][2] = N[p][0] * N[q][1] - N[q][0] * N[p][1]; }
    memcpy(R, N, sizeof R);
  }
  double roll() { return atan2(R[2][1], R[2][2]) * 57.29578; }
  double pitch() { return asin(-lim(R[2][0], 1)) * 57.29578; }
  double tilt() { return acos(lim(R[2][2], 1)) * 57.29578; }
};

static int crc(const uint8_t *p, int n) { int c = 0; while (n--) { c ^= *p++; for (int i = 0; i < 8; i++) c = (c & 128 ? c << 1 ^ 0xD5 : c << 1) & 255; } return c; }
static std::vector<uint8_t> frame(const uint16_t ch[16]) {
  std::vector<uint8_t> f = {0xC8, 24, 0x16}; f.resize(25);
  for (int i = 0; i < 176; i++) if (ch[i / 11] >> (i % 11) & 1) f[3 + i / 8] |= 1 << (i % 8);
  f.push_back(crc(&f[2], 23)); return f;
}

struct World {
  Flight fl; Board bd; Quad q; Inputs in = {}; Outputs out = {}; double t = 0;
  double roll = 0, pitch = 0, yaw = 0, thr = 0; bool sw = false, radio = true;  // sticks, -1..1
  double gyro_bias[3] = {2.1, -3.0, 0.8}, noise = 1; int n = 0; double us[4] = {1000, 1000, 1000, 1000}, max_tilt = 0;
  World() { in.imu_ok = in.dac_ok = true; in.vg = 2.5; in.vbat = 16; bd.ax[0].offset = 0.02; bd.ax[1].offset = -0.03; }
  void tick() {
    const double DT = 1 / 1660.0; const int SUB = 12;
    if (radio && n % 11 == 0) {                                 // 150 packets a second
      uint16_t c[16]; for (auto &x : c) x = 992;
      c[0] = lround(992 + 819.5 * roll); c[1] = lround(992 + 819.5 * pitch); c[2] = lround(172 + 1639 * thr / THROTTLE_LIMIT); c[3] = lround(992 + 819.5 * yaw); c[4] = sw ? 1811 : 172;
      for (uint8_t b : frame(c)) fl.rx.byte(b, in.ms);
    }
    in.ms = (uint32_t)(t * 1000); in.dt = DT;
    for (int k = 0; k < 3; k++) {
      in.gyro[k] = q.om[k] * 57.29578 + gyro_bias[k] + 0.08 * noise * gauss();
      in.acc[k] = q.f[k] / 9.80665 + 0.01 * noise * gauss();
      in.u[k] = bd.ax[k].u + 0.0015 * noise * gauss();
    }
    fl.step(in, out);
    for (int s = 0; s < SUB; s++) {
      if (s == 4) bd.latch(out);                                // I2C takes 0.2 ms
      if ((n * SUB + s) % 50 == 0) for (int k = 0; k < 4; k++) us[k] = out.esc_us[k];   // new pulse every 2.5 ms
      bd.step(out.integrators_run, DT / SUB); q.step(us, DT / SUB);
    }
    t += DT; n++; if (q.tilt() > max_tilt) max_tilt = q.tilt();
  }
  void run(double s) { for (double e = t + s; t < e;) tick(); }
  void takeoff() { run(2); sw = true; run(0.3); thr = 0.36; run(0.25); q.held = false; }
};
static bool stopped(const Outputs &o) { for (float e : o.esc_us) if (e != 1000) return false; return !o.integrators_run; }

int main() {
  puts("-- radio");
  { uint16_t c[16]; for (int i = 0; i < 16; i++) c[i] = (i * 397 + 172) % 2048;
    auto f = frame(c); Crsf r; for (uint8_t b : f) r.byte(b, 5);
    CHECK(r.frames == 1 && !memcmp(r.ch, c, sizeof c), "decodes 16 channels");
    auto g = f; g[9] ^= 4; Crsf s; for (uint8_t b : g) s.byte(b, 5); CHECK(s.frames == 0, "rejects a damaged frame");
    Crsf j; int sent = 0; for (int k = 0; k < 3000; k++) { for (int i = 0; i < (int)((rnd() + 1) * 6); i++) j.byte((uint8_t)(rnd() * 127 + 128), 1); for (uint8_t b : f) j.byte(b, 1); sent++; }
    CHECK(j.frames > sent * 0.9 && !memcmp(j.ch, c, sizeof c), "finds frames between random bytes (%u of %d)", j.frames, sent); }

  puts("-- trimpot measurement");
  { double worst[4] = {}; bool all = true;
    for (int k = 0; k < 40; k++) {
      World w; w.sw = false;
      if (k) for (auto &a : w.bd.ax) { a.p.kp = 50e3 * (1 + rnd()); a.p.ki = 50e3 * (1 + rnd()); a.p.kd = 50e3 * (1 + rnd()); a.p.go = 25e3 * (1 + rnd()); }
      w.run(1); w.fl.pots.start(); w.fl.bench = Flight::POTS; w.run(3);
      if (!w.fl.pots.done) { all = false; continue; }
      for (int a = 0; a < 3; a++) {
        auto &p = w.bd.ax[a].p; auto &m = w.fl.pots; all &= m.ok[a];
        double e[4] = {PotMeter::ohms(a, 'P', m.kp[a]) - p.kp, PotMeter::ohms(a, 'I', m.ki[a]) - p.ki, a < 2 ? PotMeter::ohms(a, 'D', m.kd[a]) - p.kd : 0, a < 2 ? PotMeter::ohms(a, 'G', m.go_cmd[a]) - p.go : 0};
        for (int j = 0; j < 4; j++) worst[j] = fmax(worst[j], fabs(e[j]));
      }
    }
    CHECK(all && worst[0] < 3e3 && worst[1] < 5e3 && worst[2] < 5e3 && worst[3] < 3e3, "40 random settings, worst error: KP %.1fk KI %.1fk KD %.1fk GO %.1fk", worst[0] / 1e3, worst[1] / 1e3, worst[2] / 1e3, worst[3] / 1e3);
    World w; for (auto &a : w.bd.ax) a.p.fitted = false; w.run(2); w.fl.pots.start(); w.fl.bench = Flight::POTS; w.run(3);
    CHECK(!w.fl.pots.ok[0] && !w.fl.pots.ok[1] && !w.fl.pots.ok[2], "missing trimpots are reported");
    w.sw = true; w.run(1); CHECK(!w.fl.armed && w.fl.blocks & ANALOG_BAD, "missing trimpots stop arming"); }

  puts("-- arming");
  { World w; w.sw = true; w.run(3); CHECK(!w.fl.armed && stopped(w.out), "switch already on at power-up: stays off"); w.sw = false; w.run(0.2); w.sw = true; w.run(0.1); CHECK(w.fl.armed, "switch off, then on: arms");
    w.run(0.2); CHECK(w.out.esc_us[0] >= 1050 && !w.out.integrators_run, "armed at zero throttle: idles, integrators held"); w.sw = false; w.run(0.05); CHECK(!w.fl.armed && stopped(w.out), "switch off: stops"); }
  struct Case { const char *name; uint16_t bit; void (*f)(World &); } cases[] = {
    {"throttle up", THROTTLE_UP, [](World &w) { w.thr = 0.2; }}, {"USB open", USB_OPEN, [](World &w) { w.in.usb_open = true; }},
    {"no battery", NO_BATTERY, [](World &w) { w.in.vbat = 0.1; }}, {"battery low", LOW_BATTERY, [](World &w) { w.in.vbat = 13.5; }},
    {"sensor dead", IMU_BAD, [](World &w) { w.in.imu_ok = false; }}, {"DAC dead", DAC_BAD, [](World &w) { w.in.dac_ok = false; }},
    {"no radio", NO_RADIO, [](World &w) { w.radio = false; }}, {"VG wrong", ANALOG_BAD, [](World &w) { w.in.vg = 1.6; }},
    {"tilted 30 deg", TILTED, [](World &w) { w.q.f[1] = -4.9; w.q.f[2] = -8.49; }}};
  for (auto &c : cases) { World w; w.run(2); c.f(w); w.run(2); bool bit = w.fl.blocks & c.bit; w.sw = true; w.run(0.5); CHECK(!w.fl.armed && bit && stopped(w.out), "refuses: %s", c.name); }
  { World w; w.run(2); w.thr = .3; w.run(.1); w.sw = true; w.run(.2); w.thr = 0; w.run(.5); CHECK(!w.fl.armed, "refused once: does not arm later by itself"); }
  { World w; for (int k = 0; k < 40; k++) { w.gyro_bias[0] = k % 2 ? 12 : -12; w.run(0.1); } CHECK(w.fl.blocks & GYRO_CAL, "moving at power-up: no gyro zero"); w.gyro_bias[0] = 2; w.run(1.5); CHECK(w.fl.calibrated && fabs(w.fl.bias[0] - 2) < 0.05, "still: gyro zero found"); }

  puts("-- wiring (against DESIGN.md)");
  { World w; w.takeoff(); w.noise = 0; w.run(1); w.in.ms++;
    // roll right: left motors M3 M4 speed up. Nose down: rear M1 M3. Turn right: the CCW ones, M2 M3
    static const int up[3] = {0b1100, 0b0101, 0b0110}; bool good = true;
    for (int a = 0; a < 3; a++) { for (int k = 0; k < 3; k++) w.in.u[k] = w.fl.u_zero[k] + (k == a ? 0.2f : 0); w.fl.step(w.in, w.out); float mid = 1050 + 950 * w.fl.throttle; for (int m = 0; m < 4; m++) good &= fabsf(w.out.esc_us[m] - mid - ((up[a] >> m & 1) ? 1 : -1) * 0.2f * K_RPY[a]) < 0.1f; }
    CHECK(good, "each PID output speeds up the right motors");
    Flight f; Inputs in = {}; Outputs o; in.imu_ok = in.dac_ok = true; in.vg = 2.5; in.vbat = 16; in.dt = 1 / 1660.0f; in.acc[2] = -1;
    while (!f.settled) f.step(in, o);
    f.calibrated = true; uint16_t c[16]; for (auto &x : c) x = 992; c[2] = 172; c[0] = 1811; c[1] = 582; c[3] = 1811;
    in.gyro[0] = 20; in.gyro[1] = 30; in.gyro[2] = 40; in.acc[0] = 0.0872f; in.acc[1] = -0.1736f; in.acc[2] = -0.981f;    // 10 deg right side down, 5 deg nose up
    for (int k = 0; k < 20000; k++) { in.ms = k; if (k % 50 == 0) for (uint8_t b : frame(c)) f.rx.byte(b, in.ms); f.att = Attitude(); f.att.down[0] = -0.0872f; f.att.down[1] = 0.1736f; f.att.down[2] = 0.981f; f.step(in, o); }
    float want[8] = {-10 * .025f, 20 * .006f, 30 * .025f, 40 * .006f, -150 * .006f, -14.7f * .025f, -30 * .006f, 5 * .025f}; good = true;
    for (int k = 0; k < 8; k++) good &= fabsf(o.dac[k] - want[k]) < 0.01f;
    CHECK(good, "each DAC channel carries the right signal and sign"); }

  puts("-- flight (simulated)");
  { World w; w.takeoff(); w.run(4); CHECK(w.max_tilt < 8 && w.fl.armed, "take-off and 4 s hover, worst tilt %.1f deg", w.max_tilt);
    w.roll = 0.5; w.run(1); CHECK(w.q.roll() > 10 && w.q.roll() < 20, "stick right half: rolls right to %.1f deg (asked 14.7)", w.q.roll()); w.roll = 0; w.run(1); CHECK(fabs(w.q.roll()) < 3, "stick centred: back to %.1f deg", w.q.roll());
    w.pitch = 0.5; w.run(1); CHECK(w.q.pitch() < -10 && w.q.pitch() > -20, "stick forward half: nose down to %.1f deg", w.q.pitch()); w.pitch = 0; w.run(1); CHECK(fabs(w.q.pitch()) < 3, "stick centred: back to %.1f deg", w.q.pitch());
    w.yaw = 0.5; w.run(1.5); double r = w.q.om[2] * 57.3; CHECK(r > 60 && r < 88, "yaw right half: turns right at %.0f deg/s (asked 73)", r); w.yaw = 0; w.run(1); CHECK(fabs(w.q.om[2] * 57.3) < 8, "yaw centred: stops");
    w.max_tilt = 0; w.q.om[0] += 4; w.q.om[1] -= 4; w.run(1.5); CHECK(w.q.tilt() < 4, "hard bump (230 deg/s on two axes): peak %.0f deg, back to %.1f", w.max_tilt, w.q.tilt());
    w.roll = 1; w.pitch = 1; w.max_tilt = 0; w.run(1.5); CHECK(w.max_tilt < 55, "both sticks at the stop: peak tilt %.0f deg", w.max_tilt); w.roll = w.pitch = 0; w.run(1);
    w.thr = THROTTLE_LIMIT; w.run(0.7); w.thr = 0.36; w.run(0.7); CHECK(w.q.tilt() < 5, "throttle punch: tilt %.1f deg after", w.q.tilt());
    double e = fmax(fabs(w.fl.att.roll_deg() - w.q.roll()), fabs(w.fl.att.pitch_deg() - w.q.pitch())); w.run(30); double e2 = fmax(fabs(w.fl.att.roll_deg() - w.q.roll()), fabs(w.fl.att.pitch_deg() - w.q.pitch()));
    CHECK(e < 3 && e2 < 3, "attitude error %.1f deg, after 30 s more hover %.1f deg", e, e2);
    w.radio = false; w.run(0.2); bool still = w.fl.armed; w.run(0.1); CHECK(still && !w.fl.armed && stopped(w.out) && w.fl.last_disarm & NO_RADIO, "radio lost: stops after 0.25 s");
    w.radio = true; w.thr = 0; w.run(0.5); CHECK(!w.fl.armed, "radio back with the switch still on: stays off"); }
  { World w; w.takeoff(); w.run(1); w.in.imu_ok = false; w.tick(); CHECK(stopped(w.out), "sensor fails in flight: stops"); }
  { World w; w.takeoff(); w.run(1); w.in.dac_ok = false; w.tick(); CHECK(stopped(w.out), "DAC fails in flight: stops"); }
  { World w; w.takeoff(); w.run(.5); w.fl.bench = Flight::MOTOR; w.fl.test_us = 1200; w.fl.test_until = w.in.ms + 500; w.tick(); CHECK(w.fl.armed && w.out.esc_us[1] > 1250, "bench test request is ignored while armed"); }
  { World w; w.run(2); w.fl.test_motor = 2; w.fl.test_us = 1900; w.fl.test_until = w.in.ms + 2000; w.fl.bench = Flight::MOTOR; w.run(1); CHECK(w.out.esc_us[2] == MOTOR_TEST_MAX_US && w.out.esc_us[0] == 1000, "motor test: one motor, limited to %.0f us", MOTOR_TEST_MAX_US); w.run(1.1); CHECK(stopped(w.out), "motor test ends by itself"); }

  printf(fails ? "\n%d FAILED\n" : "\nAll passed\n", fails);
  return fails != 0;
}
