// The chip-specific half: pins, sensor, DACs, ADC, ESC pulses. Pins are in ../../DESIGN.md.
#pragma once
#include <Arduino.h>
#include "flight.h"

namespace hw {
void boot();                               // everything off and safe; call first
bool imu_begin();                          // true if the LSM6DS3TR-C answers
bool imu_read(float gyro[3], float acc[3]);// body axes, deg/s and g. false if the data is dead
bool dacs_begin();                         // sets the VDD reference and mid-scale, also in the DACs' own memory
bool dacs_send(const float v[D_COUNT], float vg);  // starts both I2C writes and returns; false if the last one failed
void adc_begin();
void adc_read(float u[3]);                 // PID outputs, volts from VG. Also updates vg, vbat, current_v
extern float vg, vbat, current_v;
void esc_write(const float us[4]);
void integrators(bool run);
void led(bool on);
void watchdog_start();
void watchdog_kick();
void reboot(bool to_usb_loader);
extern volatile uint32_t dac_errors;
extern uint8_t imu_id, dac_found;          // dac_found: bit 0 = U3, bit 1 = U4
}
