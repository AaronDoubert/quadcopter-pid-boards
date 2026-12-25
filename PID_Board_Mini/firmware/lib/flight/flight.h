// Flight logic with no hardware access, so test/ can run exactly this code on a PC.
//
// The PID itself is analog. This code estimates attitude, sends measurements and commands to the DACs,
// and mixes the three PID outputs into four ESC pulses.
//
// Body axes: x forward, y right, z down. Angles: roll + = right side down, pitch + = nose up.
// The analog pitch axis is the other way round (nose DOWN positive); that flip happens in one place, in flight.cpp.
#pragma once
#include <stdint.h>
#include "config.h"

// DAC channels, in the order of the chips' outputs: U3 A-D, then U4 A-D. *_N are sent negated.
enum { D_ROLL_ANGLE_N, D_ROLL_RATE, D_ROLL_CMD, D_YAW_RATE, D_YAW_CMD_N, D_PITCH_CMD, D_PITCH_RATE, D_PITCH_ANGLE_N, D_COUNT };

struct Crsf {                       // CRSF receiver parser
  uint16_t ch[16] = {};
  uint32_t last_ms = 0, frames = 0, errors = 0;
  bool seen = false;
  void byte(uint8_t b, uint32_t now_ms);
private:
  uint8_t buf[64]; uint8_t n = 0;
};

struct Attitude {                   // tracks which way is down, in body axes
  float down[3] = {0, 0, 1};
  void step(const float gyro_dps[3], const float acc_g[3], float dt, float tau);
  float roll_deg() const, pitch_deg() const, tilt_deg() const;
};

// Why the board will not arm (bits)
enum : uint16_t { NO_RADIO = 1, SWITCH_ON = 2, THROTTLE_UP = 4, TILTED = 8, GYRO_CAL = 16, IMU_BAD = 32, DAC_BAD = 64,
                  ANALOG_BAD = 128, NO_BATTERY = 256, LOW_BATTERY = 512, USB_OPEN = 1024, BENCH = 2048 };

struct Inputs {
  bool imu_ok, dac_ok, usb_open;
  float gyro[3], acc[3];            // body axes, deg/s and g
  float u[3];                       // PID outputs roll, pitch, yaw: volts from VG
  float vg, vbat;
  uint32_t ms; float dt;
};

struct Outputs {
  float dac[D_COUNT];               // volts from VG
  float esc_us[4];
  bool integrators_run;             // false: I_HOLD released, integrators shorted
};

// Works out the trimpot gains by stepping the DACs and watching the PID outputs (all three axes at once, about 2 s)
struct PotMeter {
  bool running = false, done = false;
  float kp[3], ki[3], kd[3], go_cmd[3], go_ang[3];   // go_* : volts of rate setpoint per volt. Yaw go_cmd is the fixed input, about 0.91
  bool ok[3];                                        // signs and sizes plausible
  void start();
  void step(const Inputs &in, Outputs &out);
  static float ohms(int axis, char pot, float gain); // pot: P, I, D or G
private:
  int seg = 0, cycle = 0, count = 0; float t = 0, sum[3], avg_n = 0, area[3], prev[3], lo[3], acc_kp[3], acc_kd[3], base[3];
};

struct Flight {
  Crsf rx;
  Attitude att;
  PotMeter pots;
  enum Bench { IDLE, MOTOR, SETDAC, POTS } bench = IDLE;
  int test_motor = 0; float test_us = 0; uint32_t test_until = 0;
  float test_dac[D_COUNT] = {};

  bool armed = false, calibrated = false, settled = false, allow_usb = false;
  uint16_t blocks = 0xFFFF;         // reasons that stop arming, live
  uint16_t last_disarm = 0;         // what caused the last disarm (0 = the switch)
  float bias[3] = {}, u_zero[3] = {}, rate[3] = {}, cmd[3] = {}, throttle = 0;   // rate: body axes, bias removed

  void step(const Inputs &in, Outputs &out);
private:
  float t_boot = 0, cal_t = 0, cal_sum[3] = {}, cal_first[3] = {}, z_sum[3] = {}; int cal_n = 0, z_n = 0;
  bool switch_seen_low = false, switch_was_on = false; float crash_t = 0;
  void calibrate(const Inputs &in);
};
