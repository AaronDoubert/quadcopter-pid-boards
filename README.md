# Analog PID flight controller for a 5" quadcopter

The roll, pitch and yaw loops run in op-amp circuits and are tuned with trimpots. A microcontroller handles what has to be digital: reading the
gyro and the radio receiver, estimating attitude, and mixing the three loop outputs into four motor signals.

![PID_Board_Mini](docs/img/mini_3d.png)

## Architecture

![Signal path of one axis](docs/img/architecture.svg)

The diagram shows roll on the Mini. Pitch is identical. Yaw has no angle stage, so its stick command is a rate setpoint and goes straight to the error sum.

1. The MCU reads the IMU and estimates roll and pitch angle. It scales the stick commands and writes commands, angles and gyro rates to the DACs as voltages.
2. The angle stage turns angle error into a rate setpoint.
3. The rate stage subtracts the gyro rate and drives the P, I and D stages in parallel. Yaw uses P and I only.
4. The three stages are summed into U. The MCU samples U for each axis, adds throttle, mixes the result to four motors and sends PWM to the ESC.

The analog section runs from 5 V with all signals centred on a virtual ground, about 2 V on the first four boards and 2.5 V on the Mini.
An analog switch across each integrator capacitor lets the MCU hold it discharged while the craft is disarmed.

| Trimpot | Sets | Value |
|---|---|---|
| GO | angle gain | (10k + R) / 20k |
| KP | rate P | (4.7k + R) / 47k |
| KI | rate I | 1 / ((33k + R) × 1 µF), yaw 15k in place of 33k |
| KD | rate D | (47k + R) × 100 nF |

## Board revisions

![All five boards at the same scale](docs/img/to_scale.png)

| | [THT v1](revisions/01_tht_v1/) | [SMT digipot](revisions/02_smt_digipot/) | [THT rev A](revisions/03_tht_rev_a/) | [THT rev B](revisions/04_tht_rev_b/) | [**Mini**](PID_Board_Mini/) |
|---|---|---|---|---|---|
| Date | 2026-10-20 | 2026-10-21 | 2026-10-25 | 2026-10-25 | 2026-12-25 |
| Size, mm | 250 × 100 | 100 × 100 | 250 × 100 | 90 × 210 | 50 × 50 |
| Copper layers | 2 | 2 | 2 | 4 | 4 |
| MCU | 2 × ATtiny1614 | 2 × ATtiny1614 | 2 × ATtiny1614 | 2 × ATtiny1614 | STM32G431 |
| DAC | 5 × MCP4822 | 5 × MCP4822 | 5 × MCP4822 | 5 × MCP4822 | 2 × MCP4728 |
| Quad op-amps | 7 × MCP6004 | 7 × LMV324B | 7 × MCP6004 | 7 × MCP6004 | 4 × TLV9004 |
| Tuning | 12 trimpots | 3 × MCP4451 digital pots | 12 trimpots | 12 trimpots | 10 trimpots |
| IMU | GY-521 module | GY-521 module | GY-521 module | GY-521 module | LSM6DS3TR-C on board |
| 5 V supply | plug-in module | TPS54202 on board | plug-in module | plug-in module | AP63205 on board |

### Mini
Surface mount apart from the trimpots, on 30.5 × 30.5 mm M3 holes. One STM32 replaces both ATtinys, the 74HC138 and the level shifters, and the
IMU and buck converter move onto the board. The analog stages were redrawn as inverting summers, which cuts the op-amp count from 28 to 16 at the same
gain per ohm. USB is used for flashing and as a console.
[Design notes](PID_Board_Mini/DESIGN.md) · [Schematic](PID_Board_Mini/PID_Board_Mini_schematic.pdf) · [Firmware](PID_Board_Mini/firmware/README.md) · [Wiring](PID_Board_Mini/STACK.md) · [Ordering](PID_Board_Mini/ORDER.md)

<img src="docs/img/mini_top.png" width="400" alt="Mini, top"> <img src="docs/img/mini_bottom.png" width="400" alt="Mini, bottom">

### THT rev B
Same circuit as rev A, laid out as a long board that bolts along the frame. The ESC sits under the rear section and the IMU over the centre of
gravity. Tall parts are kept clear of the prop disks so the trimpots can be reached. Ground and 5 V planes were added on the inner layers.
[Mounting](revisions/04_tht_rev_b/MOUNTING.md) · [Known issues](revisions/04_tht_rev_b/KNOWN_ISSUES.md) · [Fabrication files](revisions/04_tht_rev_b/fab/JLC_PCBWay_THT/)

<img src="docs/img/tht_rev_b_3d.png" width="800" alt="THT rev B">

### THT rev A
v1 with 10k pull-downs on the motor-arm and integrator-hold lines, so both are defined while the ATtinys boot.
[Known issues](revisions/03_tht_rev_a/KNOWN_ISSUES_revA.md)

<img src="docs/img/tht_rev_a_3d.png" width="800" alt="THT rev A">

### SMT digipot
v1 in surface mount at lower cost. I2C digital pots replace the trimpots, so gains are set in firmware.
[Design notes](revisions/02_smt_digipot/SMT_NOTES.md) · [Fabrication files](revisions/02_smt_digipot/fab/)

<img src="docs/img/smt_digipot_3d.png" width="600" alt="SMT digipot">

### THT v1
Bench layout. The three PID sections, the DACs and the reference each have their own area, with a test point on every stage.

<img src="docs/img/tht_v1_3d.png" width="800" alt="THT v1">

## Simulation

[`sim/`](sim/README.md) has a Simulink model (R2024b) of the quad: 6-DOF airframe, 2207 1800KV motors, 5x4.3x3 props, 4S battery, ESC and IMU.
It flies against either an ideal PID or a model of the rev B board, whose analog section is available as transfer functions or as a Simscape circuit.
The [first-flight trimpot values](sim/gains/first_flight_gains.md) come from it.

## Repository layout

| Path | Contents |
|---|---|
| [`PID_Board_Mini/`](PID_Board_Mini/) | Latest board: KiCad project, firmware, fabrication files |
| [`revisions/`](revisions/) | Earlier boards, oldest first |
| [`sim/`](sim/) | Simulink models and tuning |
| [`docs/`](docs/) | Images on this page and the script that renders them |
| [`CHANGELOG.md`](CHANGELOG.md) | Changes per revision |

Boards are KiCad 10 projects.
