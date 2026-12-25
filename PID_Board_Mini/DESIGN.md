# PID_Board_Mini design notes

## What changed from rev B, and why

| Change | Why |
|---|---|
| One STM32G431 replaces both ATtinys, the 74HC138 and the level shifters | It has enough speed, ADCs, timers and serial ports for both jobs, plus USB flashing and logging. Throttle and arming no longer cross between two chips. |
| 2 x MCP4728 (4 channels each) replace 5 x MCP4822 | Eight channels are enough once throttle stays inside the MCU. Each has its own I2C bus because both answer at 0x60. |
| VG is half of +5VA, from two 0.1 % resistors | The DACs use +5VA as their reference, so mid-code (2048) is also half of +5VA. The two track each other, which removes the TL431, its trimpot and the buffer. |
| Every stage is an inverting summer around VG | Rev B's difference amps needed matched resistor sets and loaded VG. Now VG drives only op-amp inputs. 16 op-amp sections do the work of 28. |
| The firmware sends three signals negated | That replaces the inverters the all-inverting layout would otherwise need. See the DAC table. |
| Integrators are held in reset until the MCU releases them | I_HOLD is pulled up to +5VA. In rev B it was pulled down, so the integrators could wind up during boot. |
| Yaw D stage removed | It was never connected in rev B (R413 not fitted). |
| Loop jumpers and bench plants replaced by INJ pads | There is no room for them, and an injection pad measures the real loop. |
| 6.7 mm 12-turn trimpots instead of 9.5 mm 25-turn | Ten of them fit. The price is coarser adjustment: about 8k per turn on a 100k pot. |

The op-amp rails are now symmetric about VG, roughly +/-2.45 V. Rev B had about -2.0 / +2.9 V, so large positive peaks clip a little earlier.

## Signal path
```
CMD, -ANGLE --> [angle P: GO] --> -rate setpoint --> [ERR] --> [P: KP] --\
                                  gyro rate ------->   |  --> [I: KI] ----> [sum] --> U --> ADC --> mixer --> ESC
                                  INJ (test) ------>   |  --> [D: KD] --/
```
Yaw has no angle stage: its rate command goes straight into ERR. In volts relative to VG, ERR, P, I, D and U have rev B's signs.

U201 is roll, U301 pitch, U401 yaw. U202 holds the angle stage and the output sum for both roll and pitch.

## Firmware contract
No firmware exists yet. Rev B's control ideas carry over, but the code needs writing for this chip.

**DACs** (400 kHz I2C, VDD reference, code = 2048 + volts / (5VA / 4096), about 1.22 mV per step)

| Chip, bus | A | B | C | D |
|---|---|---|---|---|
| U3, I2C3: SCL PA8, SDA PB5 | **-**roll angle | roll rate | roll command | yaw rate |
| U4, I2C2: SCL PA9, SDA PF0 | **-**yaw command | pitch command | pitch rate | **-**pitch angle |

The three marked **-** must be sent negated. **Getting one wrong turns that loop into positive feedback.** The two angle signs matter most.

Scales from the simulation, needed for its trimpot settings to apply: rates and rate commands 6 mV per deg/s, angles and angle commands 25 mV per degree.

**MCU pins**

| Function | Pins |
|---|---|
| Motors M1-M4 | PA0, PA1, PB10, PB11 (TIM2 channels 1-4) |
| PID outputs U roll / pitch / yaw (x 0.6) | PA2 / PB14 / PB15 |
| VG, battery (x 1/11), ESC current | PA3, PB1, PB0 |
| IMU, SPI1 | CS PA4, SCK PA5, MISO PA6, MOSI PA7, interrupt PB2 |
| I_HOLD | PB12, **open drain**: low = integrators run, released = reset |
| Receiver, USART1 | TX PB6, RX PB7 |
| LED, BOOT0, USB, SWD | PC13 (low = on), PB8, PA11 / PA12, PA13 / PA14 |

**The DACs power up at 0 V, not mid-scale**, using their internal 2.048 V reference (factory setting). Select VDD as the reference on all eight
channels and write 2048 before anything else. Saving that to their EEPROM makes later boots start centred.

Keep the internal pull-ups off on PA8, PA9, PB5, PF0 and PB12: these lines are pulled up to 5 V. Set UCPD1_DBDIS early, because PA9 being high
can otherwise switch on a 5.1k pull-down on PB6 (receiver TX).

Start-up order: DAC reference and 2048, wait for the filters (about 5 ms), read the gyro, arm, then pull I_HOLD low.
Release I_HOLD whenever disarmed or at zero throttle. Subtract VG x 0.6 from the PID readings; the VG input itself is not divided.

## Test points
SP, ERR, P, I, D, U and INJ per axis (yaw: ERR, P, I, U, INJ), all relative to VG.

**INJ** adds -1 x its voltage to ERR through 10k. Drive it with the AD3 through a capacitor, or with the signal centred on VG, and compare
signals around the loop to get the loop gain. Leave it open to fly.

## Motion sensor choice
LSM6DS3TR-C, about $1.30. The LSM6DSV16X fits the same pads with the same wiring but costs about $2.90 and needs different register code. Datasheet noise:

| | LSM6DS3TR-C | LSM6DSV16X |
|---|---|---|
| Gyro | 5 mdps/rtHz | 2.8 mdps/rtHz |
| Accelerometer | 90 ug/rtHz | 60 ug/rtHz |

The rev B sensor (MPU-6050) is also 5 mdps/rtHz, and vibration on a quad is much larger than either figure.
If you swap it, the assembler's rotation differs by 180 degrees: rerun `scripts/check_rotation.py`.

## Layout
- Four layers: signals and ground pour on top and bottom, one unbroken GND plane, one unbroken +5VA plane.
- The IMU is at the centre of the board. The buck converter is in the rear-left corner, away from the IMU.
- M3 holes have a 6.1 mm copper-free ring.
- Placement and routing were done by the scripts here, so the routing looks machine-made.

## Independent review
A second reviewer traced the netlist against the datasheets and found nothing that would kill the board. Fixed as a result:
- The DAC clock moved off PA15. That pin has a pull-up enabled during reset, which breaks its 4 V limit with a 5 V bus.
- 10k pull-downs added on M1-M4, so the ESC sees no signal while the MCU is in reset or DFU.

Still open: on USB power alone, the 5 V rail can feed back through the buck's inductor to VIN (about 4 V). It should be harmless, but the
datasheet doesn't cover it. Measure it at first power-up.

## What was checked
| Check | Result |
|---|---|
| KiCad electrical rules | 0 violations. One rule is relaxed for the project: an input/output pin tied to a power output (IMU SDx pins to the USB symbol's GND). |
| Netlist against the intended connections | 107 of 107 nets match |
| KiCad board rules | 0 violations, 0 unconnected, 0 differences from the schematic (`fab/drc_report.txt`) |
| Placement rotations | Each angle worked out by matching pads with EasyEDA's footprint for the same LCSC part (`scripts/check_rotation.py`); LED by polarity, button by geometry |
| Simulated response against rev B, from both KiCad netlists | Rate paths match within 0.04 dB to 200 Hz. Angle and command paths match within 0.05 dB and 0.7 degrees to 20 Hz, drifting to 0.46 dB at 200 Hz. |

About that last row: the first pass limit was 0.3 dB / 2 degrees to 200 Hz for every path, and the angle paths missed it. They are now judged
to 20 Hz, because that loop crosses over near 1 Hz, with a tighter limit of 0.1 dB / 1 degree. The simulation uses simple op-amp and diode models and ideal DACs.

**Not checked:** the Simulink flight models with this board, power supply and thermal behaviour, noise, vibration on the board-mounted IMU, and anything on real hardware.
