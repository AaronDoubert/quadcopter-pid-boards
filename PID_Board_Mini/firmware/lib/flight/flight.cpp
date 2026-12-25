#include "flight.h"
#include <math.h>
#include <string.h>

static constexpr float RAD = 0.01745329252f;
static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }

// ---------------------------------------------------------------- radio
static uint8_t crc8(const uint8_t *p, int n) {
  uint8_t c = 0;
  while (n--) { c ^= *p++; for (int i = 0; i < 8; i++) c = c & 0x80 ? (c << 1) ^ 0xD5 : c << 1; }
  return c;
}

void Crsf::byte(uint8_t b, uint32_t now_ms) {
  buf[n++] = b;
  // Frame: 0xC8, length (type + payload + crc), type, payload, crc
  while (n) {
    if (buf[0] == 0xC8 && (n < 2 || (buf[1] >= 2 && buf[1] <= 62))) {
      if (n < 2 || n < buf[1] + 2) return;                       // wait for the rest
      int len = buf[1];
      if (crc8(buf + 2, len - 1) == buf[len + 1]) {
        if (buf[2] == 0x16 && len == 24) {                       // 16 channels of 11 bits
          uint32_t acc = 0; int bits = 0, c = 0;
          for (int i = 0; i < 22; i++) {
            acc |= (uint32_t)buf[3 + i] << bits; bits += 8;
            if (bits >= 11) { ch[c++] = acc & 0x7FF; acc >>= 11; bits -= 11; }
          }
          last_ms = now_ms; seen = true; frames++;
        }
        n = 0; return;
      }
      errors++;
    }
    int k = 1; while (k < n && buf[k] != 0xC8) k++;              // resynchronise on the next possible start
    n -= k; memmove(buf, buf + k, n);
  }
}

static float stick(uint16_t raw) {
  float x = clampf((raw - 992.0f) / 819.5f, -1, 1);
  return fabsf(x) < STICK_DEADBAND ? 0 : (x - copysignf(STICK_DEADBAND, x)) / (1 - STICK_DEADBAND);
}

// ---------------------------------------------------------------- attitude
void Attitude::step(const float g[3], const float a[3], float dt, float tau) {
  float p = g[0] * RAD * dt, q = g[1] * RAD * dt, r = g[2] * RAD * dt, *d = down;
  float n[3] = {d[0] - (q * d[2] - r * d[1]), d[1] - (r * d[0] - p * d[2]), d[2] - (p * d[1] - q * d[0])};
  float m = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (m > 0.8f && m < 1.2f) {                                    // at rest the accelerometer reads 1 g upwards
    float k = clampf(dt / tau, 0, 1);
    for (int i = 0; i < 3; i++) n[i] += k * (-a[i] / m - n[i]);
  }
  m = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  if (m > 0.1f) for (int i = 0; i < 3; i++) d[i] = n[i] / m;
}
float Attitude::roll_deg() const { return atan2f(down[1], down[2]) / RAD; }
float Attitude::pitch_deg() const { return atan2f(-down[0], sqrtf(down[1] * down[1] + down[2] * down[2])) / RAD; }
float Attitude::tilt_deg() const { return acosf(clampf(down[2], -1, 1)) / RAD; }

// ---------------------------------------------------------------- calibration
// Gyro zero: average one second in which nothing moved. Repeats while disarmed, which follows the warm-up drift.
void Flight::calibrate(const Inputs &in) {
  if (cal_n == 0) { cal_t = 0; for (int i = 0; i < 3; i++) { cal_sum[i] = 0; cal_first[i] = in.gyro[i]; } }
  float m = sqrtf(in.acc[0] * in.acc[0] + in.acc[1] * in.acc[1] + in.acc[2] * in.acc[2]);
  bool still = m > 0.9f && m < 1.1f;
  for (int i = 0; i < 3; i++) still &= fabsf(in.gyro[i] - cal_first[i]) < 0.7f && (calibrated ? fabsf(in.gyro[i] - bias[i]) < 1.5f : fabsf(in.gyro[i]) < 15.0f);
  if (!still) { cal_n = 0; return; }
  for (int i = 0; i < 3; i++) cal_sum[i] += in.gyro[i];
  cal_n++; cal_t += in.dt;
  if (cal_t < 1.0f) return;
  for (int i = 0; i < 3; i++) bias[i] = cal_sum[i] / cal_n;
  cal_n = 0; calibrated = true;
}

// ---------------------------------------------------------------- one control step
void Flight::step(const Inputs &in, Outputs &out) {
  memset(&out, 0, sizeof out);                                   // DACs centred, integrators held
  for (float &e : out.esc_us) e = US_OFF;

  // First 0.3 s: all DACs centred. The PID outputs should then sit at VG; what is left is op-amp offset.
  if (!settled) {
    t_boot += in.dt;
    if (t_boot > 0.2f) { for (int i = 0; i < 3; i++) z_sum[i] += in.u[i]; z_n++; }
    if (t_boot > 0.3f) { for (int i = 0; i < 3; i++) u_zero[i] = z_sum[i] / z_n; settled = true; }
    return;
  }
  bool analog_ok = in.vg > 2.2f && in.vg < 2.65f;
  for (float z : u_zero) analog_ok &= fabsf(z) < 0.15f;

  // Radio
  bool radio = rx.seen && in.ms - rx.last_ms < FAILSAFE_MS;
  float want[3] = {}; bool sw = false; throttle = 0;
  if (radio) {
    want[0] = stick(rx.ch[CH_ROLL]) * MAX_ANGLE_DEG;
    want[1] = stick(rx.ch[CH_PITCH]) * MAX_ANGLE_DEG;            // stick forward = nose down
    want[2] = stick(rx.ch[CH_YAW]) * MAX_YAW_DPS;
    throttle = THROTTLE_LIMIT * clampf((rx.ch[CH_THROTTLE] - 172.0f) / 1639.0f, 0, 1);
    sw = rx.ch[CH_ARM] > 1500;
    if (!sw) switch_seen_low = true;
  } else switch_seen_low = false;                                // after a dropout the switch must go off again
  for (int i = 0; i < 3; i++) cmd[i] += clampf(in.dt / COMMAND_TAU_S, 0, 1) * (want[i] - cmd[i]);

  // Attitude
  if (!armed) calibrate(in);
  for (int i = 0; i < 3; i++) rate[i] = in.gyro[i] - bias[i];
  att.step(rate, in.acc, in.dt, armed ? ATT_TAU_FLIGHT_S : ATT_TAU_GROUND_S);

  // May we arm, or stay armed?
  blocks = 0;
  if (!radio) blocks |= NO_RADIO;
  if (!in.imu_ok) blocks |= IMU_BAD;
  if (!in.dac_ok) blocks |= DAC_BAD;
  if (!armed) {
    if (!switch_seen_low) blocks |= SWITCH_ON;
    if (throttle > THROTTLE_LOW) blocks |= THROTTLE_UP;
    if (att.tilt_deg() > ARM_MAX_TILT_DEG) blocks |= TILTED;
    if (!calibrated) blocks |= GYRO_CAL;
    if (!analog_ok) blocks |= ANALOG_BAD;
    if (in.vbat < VBAT_MIN) blocks |= NO_BATTERY;
    else if (in.vbat < CELL_MIN * BATTERY_CELLS) blocks |= LOW_BATTERY;
    if (in.usb_open && !allow_usb) blocks |= USB_OPEN;
    if (bench != IDLE) blocks |= BENCH;
    if (sw && !switch_was_on && !blocks) { armed = true; crash_t = 0; cal_n = 0; }   // only on the flick, never later by itself
  } else {
    crash_t = att.tilt_deg() > CRASH_TILT_DEG ? crash_t + in.dt : 0;
    if (crash_t > 0.1f) blocks |= TILTED;
    if (blocks || !sw) { armed = false; last_disarm = blocks; }
  }
  switch_was_on = sw;

  // Bench modes, disarmed only
  if (!armed && bench != IDLE) {
    if (bench == POTS) { if (pots.running) pots.step(in, out); else bench = IDLE; return; }
    if (bench == SETDAC) { memcpy(out.dac, test_dac, sizeof out.dac); return; }
    if (bench == MOTOR) {
      if ((int32_t)(in.ms - test_until) >= 0) bench = IDLE;
      else out.esc_us[test_motor] = clampf(test_us, US_OFF, MOTOR_TEST_MAX_US);
    }
  }

  // To the analog PID. Pitch is nose DOWN positive there, so body pitch angle and rate flip sign here.
  float ang_r = att.roll_deg() - LEVEL_TRIM_ROLL_DEG, ang_p = -(att.pitch_deg() - LEVEL_TRIM_PITCH_DEG);
  out.dac[D_ROLL_ANGLE_N] = -ang_r * V_PER_DEG;
  out.dac[D_ROLL_CMD] = cmd[0] * V_PER_DEG;
  out.dac[D_ROLL_RATE] = rate[0] * V_PER_DPS;
  out.dac[D_PITCH_ANGLE_N] = -ang_p * V_PER_DEG;
  out.dac[D_PITCH_CMD] = cmd[1] * V_PER_DEG;
  out.dac[D_PITCH_RATE] = -rate[1] * V_PER_DPS;
  out.dac[D_YAW_RATE] = rate[2] * V_PER_DPS;
  out.dac[D_YAW_CMD_N] = -cmd[2] * V_PER_DPS;

  if (!armed) return;
  out.integrators_run = throttle > THROTTLE_LOW;
  float base = US_IDLE + throttle * (US_MAX - US_IDLE);
  for (int m = 0; m < 4; m++) {
    float us = base;
    for (int a = 0; a < 3; a++) us += MIX[m][a] * K_RPY[a] * (in.u[a] - u_zero[a]);
    out.esc_us[m] = clampf(us, US_IDLE, US_MAX);
  }
}

// ---------------------------------------------------------------- trimpot measurement
// With E the error voltage: U = Kp E + Ki integral(E) + Kd dE/dt. The rate input makes E = -(10k/11k) V.
// Kp: size of a step. Kd: area of the spike after a step. Ki: ramp in 60 ms with the integrators released.
static constexpr float A_RATE = 0.10f, A_ANG = 0.05f, G_IN = 10.0f / 11.0f;
static constexpr float RC_S = 0.909e-3f + 0.2e-3f;               // DAC filter plus DAC write time
static constexpr float SEG_S = 0.10f, AVG_S = 0.02f, KI_S = 0.06f;
static constexpr int CYCLES = 4;

void PotMeter::start() { memset(this, 0, sizeof *this); running = true; }

float PotMeter::ohms(int axis, char pot, float g) {
  switch (pot) {
    case 'P': return g * 47e3f - 4.7e3f;
    case 'I': return 1.0f / (g * 1e-6f) - (axis == 2 ? 15e3f : 33e3f);
    case 'D': return g / 100e-9f - 47e3f;
    default:  return g * 23e3f - 10e3f;
  }
}

void PotMeter::step(const Inputs &in, Outputs &out) {
  // Segments: 0 rate low, 1 rate high (repeated CYCLES times), 2/3 command low/high, 4/5 angle low/high,
  //           6 rate low held, 7 released, 8 rate high held, 9 released
  float s = (seg == 1 || seg == 3 || seg == 5 || seg >= 8) ? 1 : -1;
  if (seg <= 1 || seg >= 6) out.dac[D_ROLL_RATE] = out.dac[D_PITCH_RATE] = out.dac[D_YAW_RATE] = s * A_RATE;
  else if (seg <= 3) { out.dac[D_ROLL_CMD] = out.dac[D_PITCH_CMD] = s * A_ANG; out.dac[D_YAW_CMD_N] = -s * A_ANG; }
  else out.dac[D_ROLL_ANGLE_N] = out.dac[D_PITCH_ANGLE_N] = -s * A_ANG;
  bool ramp = seg == 7 || seg == 9;
  out.integrators_run = ramp;

  float len = ramp ? KI_S : SEG_S;
  for (int i = 0; i < 3; i++) {
    if (t > 0) area[i] += 0.5f * (in.u[i] + prev[i]) * in.dt;    // trapezoid, starts from the sample before the step
    prev[i] = in.u[i];
    if (t > len - AVG_S) sum[i] += in.u[i];
  }
  if (t > len - AVG_S) avg_n++;
  t += in.dt;
  if (t < len) return;

  for (int i = 0; i < 3; i++) {
    float mean = sum[i] / avg_n;
    if (seg == 1) {
      float dE = -G_IN * 2 * A_RATE, k = (mean - lo[i]) / dE;
      acc_kp[i] += k;
      acc_kd[i] += (area[i] - mean * (t - in.dt)) / dE + k * RC_S;
    }
    if (seg == 3) go_cmd[i] = (mean - lo[i]) / (2 * A_ANG);
    if (seg == 5) go_ang[i] = -(mean - lo[i]) / (2 * A_ANG);     // more angle must give less U
    if (seg == 7 || seg == 9) ki[i] += (mean - lo[i]) * (seg == 7 ? 1 : -1);
    lo[i] = mean; sum[i] = area[i] = 0;
  }
  t = 0; avg_n = 0;
  if (seg == 1 && ++cycle < CYCLES) { seg = 0; return; }
  if (++seg < 10) return;

  for (int i = 0; i < 3; i++) {
    kp[i] = acc_kp[i] / CYCLES; kd[i] = acc_kd[i] / CYCLES;
    // 1 rad/s leak: ramp = Ki E (1 - exp(-T)), T at the middle of the averaging window
    ki[i] /= 2 * G_IN * A_RATE * (1 - expf(-(KI_S - AVG_S / 2)));
    go_cmd[i] /= kp[i]; go_ang[i] /= kp[i];
    ok[i] = kp[i] > 0.05f && kp[i] < 2.6f && ki[i] > 4 && ki[i] < 90 && go_cmd[i] > 0.3f && go_cmd[i] < 3.2f;
    if (i < 2) ok[i] &= kd[i] > 3e-3f && kd[i] < 18e-3f && fabsf(go_ang[i] / go_cmd[i] - 1) < 0.1f;
    else kd[i] = go_ang[i] = 0;                                  // yaw has no D stage and no angle stage
  }
  running = false; done = true;
}
