// Everything you may want to change is in this file.
#pragma once

// ---- Sticks ----
constexpr float MAX_ANGLE_DEG = 30.0f;      // roll/pitch at full stick. The simulation used 60; 30 is gentler
constexpr float MAX_YAW_DPS = 150.0f;       // yaw rate at full stick (simulation: 250)
constexpr float STICK_DEADBAND = 0.02f;
constexpr float COMMAND_TAU_S = 0.015f;     // smooths the steps between radio packets

// ---- Radio (CRSF from an ELRS receiver) ----
constexpr int CH_ROLL = 0, CH_PITCH = 1, CH_THROTTLE = 2, CH_YAW = 3, CH_ARM = 4;  // channels 1,2,3,4,5
constexpr unsigned FAILSAFE_MS = 250;       // no radio for this long: motors stop

// ---- Motors ----
// Outputs M1..M4 are J1 pins 3..6. Position and spin seen from above:
//   M1 rear right CW, M2 front right CCW, M3 rear left CCW, M4 front left CW  ("props in")
// Columns: roll (+ = right side down), pitch (+ = nose DOWN), yaw (+ = nose right)
constexpr float MIX[4][3] = {{-1, +1, -1}, {-1, -1, +1}, {+1, +1, +1}, {+1, -1, -1}};
constexpr float K_RPY[3] = {150.0f, 200.0f, 200.0f};  // us of ESC pulse per volt of U (sim/gains/first_flight_gains.md)
constexpr float US_OFF = 1000.0f;           // disarmed
constexpr float US_IDLE = 1050.0f;          // armed, throttle at zero
constexpr float US_MAX = 2000.0f;
constexpr float THROTTLE_LIMIT = 0.75f;     // full stick gives this much. Full power is above the ESC's continuous rating (../STACK.md)
constexpr float MOTOR_TEST_MAX_US = 1200.0f;

// ---- Arming ----
constexpr float THROTTLE_LOW = 0.05f;       // below this: arming allowed, integrators held at zero
constexpr float ARM_MAX_TILT_DEG = 20.0f;
constexpr float CRASH_TILT_DEG = 80.0f;     // armed and tilted past this: motors stop
constexpr int BATTERY_CELLS = 4;            // CHANGE THIS if you fly 3S. A flat 4S pack and a full 3S pack look the same
constexpr float VBAT_MIN = 6.0f;            // no battery below this
constexpr float CELL_MIN = 3.5f;            // refuse to arm below this per cell

// ---- Attitude ----
constexpr float LEVEL_TRIM_ROLL_DEG = 0.0f; // from the console command "level"
constexpr float LEVEL_TRIM_PITCH_DEG = 0.0f;
constexpr float ATT_TAU_FLIGHT_S = 20.0f;   // the accelerometer sees thrust in flight, so trust it slowly (see sim/)
constexpr float ATT_TAU_GROUND_S = 0.3f;

// ---- Analog scales. The trimpot settings in sim/gains assume these: change them and the loop gains change ----
constexpr float V_PER_DPS = 0.006f;
constexpr float V_PER_DEG = 0.025f;
