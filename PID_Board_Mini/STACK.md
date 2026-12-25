# The rest of the stack: battery, ESC, receiver

```
4S battery --XT60--> ESC power pads (+ capacitor) --> 4 motors
                          |
                     8-wire cable
                          |
                     J1  PID_Board_Mini  J2 --4 wires--> ELRS receiver ))) radio
```
The battery connects **only to the ESC**. The flight controller gets its power through the 8-wire cable, so it needs no battery connector.

## Parts to get
| Part | Notes |
|---|---|
| XT60 lead, 12-14 AWG, about 10 cm | Must mate with the battery's plug: the battery normally has the female shell, so the lead is male. Use XT30 only if the battery has XT30. |
| Capacitor, 35 V, about 470-1000 uF, low ESR | Across the ESC's battery pads with short legs. It absorbs voltage spikes. Watch the polarity. |
| ELRS 2.4 GHz receiver, for example RadioMaster RP1 | 5 V, CRSF output |
| JST-SH 1.0 mm 4-pin pigtail | For J2. Solder the free ends to the receiver. |
| JST-SH 1.0 mm 8-pin cable | For J1, if one didn't come with the ESC |
| ELRS 2.4 GHz radio, for example RadioMaster T8L | It must be the ELRS version, on the same band as the receiver. The T8L needs two 18650 cells. |
| Smoke stopper with an XT60, or a current-limited bench supply | For every first power-up |
| Balance charger for 4S LiPo | Never charge without the balance plug, or unattended |

XT60 is rated about 30 A continuous / 60 A peak and XT30 about 15 A / 30 A (Amass figures; many sellers quote higher).
The simulation puts hover near 7 A, but full throttle is far higher.

## ESC: Aero Selfie 30A 4in1
The listing says 6-18 V, 10 A continuous and 30 A for 30 s per channel, and PWM / OneShot / DShot. A full 4S pack is 16.8 V, so voltage margin
is thin: fit the capacitor. The simulated motors draw 12-16 A each at full throttle, above the continuous rating, so **limit throttle in firmware**.

**8-pin order.** The leaflet that came with the ESC gives this order, which is what J1 uses:

| J1 pin | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| | BAT- | BAT+ | M1 | M2 | M3 | M4 | unused | current |

The leaflet doesn't say which end of the connector is pin 1, and some 8-pin cables swap end for end. Either would put battery voltage on the
wrong pins, so still do step 5 below. The leaflet's pulse range is 800-1050 us for idle and arming, and 1050-2000 us to run.

## Test the ESC now, before buying anything around it
No props at any point. Stop if anything gets hot or smells.

1. **Look** for burnt parts, solder bridges and lifted pads.
2. **Unpowered, meter on ohms.** BAT+ to BAT- must not be a dead short. The reading may climb as capacitors charge.
3. **Unpowered, diode mode.** Black probe on BAT+, red on each of the 12 motor pads. Then red on BAT-, black on each motor pad.
   Within each set, all 12 readings should be nearly the same. One near zero means a blown transistor on that motor.
4. **First power, no motors.** 12 V bench supply limited to 0.5 A, or the battery through a smoke stopper. The current should settle to a small steady value.
5. **Find the 8-pin order.** With power on, measure each cable wire against BAT- **at the end that plugs into J1**. Battery voltage must be on the
   J1 pin 2 wire and nowhere else. With power off, check that the pin 1 wire beeps to BAT-. Don't let the probes bridge pins.
6. **Spin one motor.** Connect one motor to channel 1, and join the signal generator's ground to BAT-. Drive the M1 wire with 3.3 V pulses, 1000 us
   wide, 50 times a second. The ESC should beep that it has armed. Raise the width slowly to about 1150 us: the motor should turn smoothly.
   Return to 1000 us. An Analog Discovery digital output can make this signal. Repeat for each channel with its own motor pads.

If a channel fails, replace the ESC. Any 20 x 20 mm 4in1 rated for 4S will do; compare its 8-pin order with J1 before plugging it in.

## Receiver on J2
| J2 pin | Wire to |
|---|---|
| 1 | receiver 5V |
| 2 | receiver GND |
| 3 | receiver TX |
| 4 | receiver RX |

TX and RX are already crossed on the board, so match the names. Fit the antenna before powering the receiver, and keep it clear of carbon fibre.

## Order of first power-up
1. ESC alone, as above.
2. Flight controller alone, from USB, as in the [README](README.md#first-power-up).
3. Flight controller and receiver, from USB. Bind the radio and check that the sticks arrive.
4. Check the cable once more with a meter, then connect the ESC and use a smoke stopper.
5. Props off: check each motor's position and direction, and that tilting the quad speeds up the side that drops.
6. Props on only after all of that passes.
