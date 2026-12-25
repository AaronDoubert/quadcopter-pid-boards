# PID_Board_Mini firmware

The PID itself is analog. This firmware reads the motion sensor and radio, feeds the analog PID through the DACs, and turns its three outputs into four ESC pulses.

**Status: tested on a computer only. It has never run on a real board.** Keep the propellers off until every check below has passed.

## Put it on the board
No programmer or build tools needed.
1. Install [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html).
2. Hold the **BOOT** button while plugging in USB.
3. In STM32CubeProgrammer pick **USB** instead of ST-LINK, refresh, Connect.
4. Open `prebuilt/PID_Board_Mini.hex`, Download, then unplug and replug.

Later updates: type `dfu` in the console instead of holding BOOT.

## First test: only a USB cable
Open the board's COM port in any serial terminal (PuTTY, Arduino Serial Monitor) and press Enter. `help` lists the commands.

| Type | Expect |
|---|---|
| `status` | motion sensor ok, DAC U3 ok, DAC U4 ok, VG about 2.3 V, loop about 1660 per second |
| `live imu` | flat: roll 0, pitch 0. **Right side down: roll goes positive. Nose up: pitch goes positive.** The FRONT mark is the nose |

If either sign is wrong, stop. The board must not fly until the axes in `imu_read()` (`src/hw.cpp`) are fixed.

Without the trimpots, `status` complains about the PID outputs. That is expected.

## With the trimpots fitted, still on USB
`live pots` measures all ten through the real circuit and says which way to turn each one. The targets are the first-flight settings from
[`sim/gains`](../../sim/gains/first_flight_gains.md). It judges KI and KD by the gain, so it also makes up for the capacitors' tolerance.
A meter will then disagree by up to 10-15 % on those two.

## With battery, ESC and motors: propellers off
1. Do the ESC checks in [`STACK.md`](../STACK.md) first.
2. `propsoff`, then `motor 1 1100` up to `motor 4 1100`. Each spins for 2 seconds. It must match this, seen from above:

| 1 | 2 | 3 | 4 |
|---|---|---|---|
| rear right, clockwise | front right, counterclockwise | rear left, counterclockwise | front left, clockwise |

Wrong position: swap M1-M4 in the ESC cable. Wrong direction: swap two of that motor's three wires.

3. `live rx` shows the radio. Expected order: roll, pitch, throttle, yaw, arm switch on channel 5. Right, forward and up must raise the numbers.
4. `usbarm`, arm with the switch, give a little throttle and tilt the board by hand. **The side you push down must speed up.**

## Arming
Flick the channel 5 switch from off to on with the throttle down. LED: on = armed, slow blink = ready, fast blink = something blocks it (`status` says what).

The motors stop when the switch goes off, the radio is silent for 0.25 s, the motion sensor or a DAC fails, or the quad is tilted past 80 degrees.
**There is no low-battery warning in flight.** Use a timer or a LiPo alarm.

## Settings
All in [`lib/flight/config.h`](lib/flight/config.h). Look at these first:
- `BATTERY_CELLS` is 4. Change it if your pack isn't 4S.
- `THROTTLE_LIMIT` is 75 %, because full power is above the ESC's continuous rating.
- Full stick is 30 degrees of tilt and 150 degrees per second of yaw.

Rebuild with [PlatformIO](https://platformio.org): `pio run`. The result lands in `.pio/build/mini/`.

## Layout
| | |
|---|---|
| `lib/flight/` | the flight logic, no hardware access |
| `src/hw.cpp` | pins, sensor, DACs, ADC, ESC pulses |
| `src/main.cpp` | control loop and USB console |
| `test/run.sh` | flight logic against a model of the analog PID and the quad |
| `test/emulator/run.py` | the compiled firmware in a CPU emulator, against models of the sensor, DACs and radio |

Those models were written from the datasheets, so they can't catch a misread datasheet. The USB test above is what settles that.
