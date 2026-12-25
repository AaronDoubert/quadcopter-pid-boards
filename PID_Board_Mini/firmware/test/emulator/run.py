"""python run.py path/to/firmware.elf      Needs: pip install unicorn pyelftools. Takes about a minute."""
import sys, subprocess
from emu import *

BASE = [992] * 16; BASE[2] = 172; BASE[4] = 172                 # sticks centred, throttle and arm switch down
def sticks(**k): c = list(BASE); c[2] = k.get('thr', 172); c[4] = 1811 if k.get('arm') else 172; return c
def fly(e, sec, ch):
    for _ in range(round(sec / 0.02)): e.uart += list(frame(ch)); e.run(0.02)
def near(a, b, tol): return all(abs(x - y) <= tol for x, y in zip(a, b))
def volts(e, b): return [x - 2.5 for x in e.dacs[b].volts(5.0)]
def check(ok, text): print('ok   ' if ok else 'FAIL ', text); check.bad |= not ok
check.bad = False

def boot():
    e = Emu(); e.run(0.3)
    want = {'A0': (2, 0, 0, 1), 'A1': (2, 0, 0, 1), 'B10': (2, 0, 0, 1), 'B11': (2, 0, 0, 1),                    # ESC: TIM2
            'A8': (2, 1, 0, 2), 'B5': (2, 1, 0, 8), 'A9': (2, 1, 0, 4), 'F0': (2, 1, 0, 4), 'B12': (1, 1, 0, 0),  # 5 V lines: open drain, no pull
            'A4': (1, 0, 0, 0), 'A5': (2, 0, 0, 5), 'A6': (2, 0, 0, 5), 'A7': (2, 0, 0, 5), 'B2': (0, 0, 0, 0),   # IMU
            'A2': (3, 0, 0, 0), 'A3': (3, 0, 0, 0), 'B0': (3, 0, 0, 0), 'B1': (3, 0, 0, 0), 'B14': (3, 0, 0, 0), 'B15': (3, 0, 0, 0),
            'B6': (2, 0, 1, 7), 'B7': (2, 0, 1, 7), 'C13': (1, 0, 0, 0)}
    for p, w in want.items():                                    # mode, open drain, pull, alternate function
        g, n = GP[p[0]], int(p[1:]); got = (e.r(g) >> 2 * n & 3, e.r(g + 4) >> n & 1, e.r(g + 12) >> 2 * n & 3, e.r(g + (0x24 if n > 7 else 0x20)) >> 4 * (n % 8) & 15)
        if got != w: check(False, f'pin {p} is {got}, should be {w}')
    check(e.r(TIM2 + 0x2C) == 424999 and near(e.us(), [1000] * 4, .01) and e.r(TIM2 + 0x20) == 0x1111, 'ESC pulses 400 Hz, 1000 us')
    check([e.ireg[r] for r in (0x0B, 0x0D, 0x10, 0x11, 0x12, 0x13, 0x15)] == [0x80, 2, 0x8C, 0x8C, 0x44, 6, 2], 'motion sensor registers')
    for b in (I2C2, I2C3): check(e.dacs[b].ee == e.dacs[b].reg == [(0, 0, 0, 2048)] * 4 and e.dacs[b].ee_writes == 1, 'new DAC: VDD reference and mid-scale, stored once')
    check(e.hold() == 'held' and e.kicks > 200 and e.wdg[0][1] == 0xCCCC, 'integrators held, watchdog running')
    check(abs(170e6 / e.r(US1 + 12) - 420000) < 2000, 'radio baud rate')
    check('write errors: 0' in e.cmd('status'), 'no DAC write errors')
def flight():
    e = Emu(virgin=False); fly(e, 1.6, sticks()); check('arming: nothing' in e.cmd('status'), 'ready to arm'); check(e.dacs[I2C3].ee_writes == 0, "DAC memory isn't rewritten")
    fly(e, .06, sticks(arm=1)); check(near(e.us(), [1050] * 4, .5) and e.hold() == 'held', 'arms, idles')
    e.volt[(1, 3)] = 2.7 * .6; e.gyro = (20, 0, 0); fly(e, .1, sticks(arm=1, thr=992)); check(near(e.us(), [1376, 1376, 1436, 1436], 2) and e.hold() == 'run', 'roll output up: left motors speed up')
    check(near(volts(e, I2C2)[2:], [-.12, .05], .012), 'nose going up: pitch rate and angle signals')
    e.gyro = (0, 0, -20); fly(e, .06, sticks(arm=1, thr=992)); check(near(volts(e, I2C3), [0, 0, 0, .12], .012), 'nose going right: yaw rate signal')
    e.gyro = (0, 20, 0); fly(e, .06, sticks(arm=1, thr=992)); check(near(volts(e, I2C3), [-.03, .12, 0, 0], .012), 'right side going down: roll signals')
    check('write errors: 0' in e.cmd('status'), 'no DAC write errors')
    e.uart = []; e.run(.28); check(near(e.us(), [1000] * 4, .01) and e.hold() == 'held', 'radio lost: stops')
def sensor():
    e = Emu(virgin=False); fly(e, 1.6, sticks()); fly(e, .06, sticks(arm=1)); fly(e, .1, sticks(arm=1, thr=600)); up = e.us()
    e.imu = False; e.run(.013); check(min(up) > 1200 and near(e.us(), [1000] * 4, .01), 'sensor dies in flight: stops within 13 ms')
    e = Emu(imu=False, dac=(1, 0)); e.run(.3); t = e.cmd('status'); check('sensor: NOT OK' in t and 'U3: ok   DAC U4: NOT FOUND' in t and e.kicks > 100, 'dead sensor and DAC: still boots and says so')
def bench():
    e = Emu(virgin=False); e.run(.5); check('propellers off' in e.cmd('motor 2 1150') and near(e.us(), [1000] * 4, .01), 'motor test is locked at first')
    e.cmd('propsoff'); e.cmd('motor 2 1150'); e.run(.05); check(near(e.us(), [1000, 1150, 1000, 1000], .01), 'motor test: motor 2 only')
    e.cmd('dac 1 0.5'); e.run(.01); check(near(volts(e, I2C3), [0, .5, 0, 0], .002) and near(e.us(), [1000] * 4, .01), 'dac command: U3 channel B, motor off')
    e.cmd('dac 7 -1'); e.run(.01); check(near(volts(e, I2C2), [0, 0, 0, -1], .002), 'dac command: U4 channel D')
    e.cmd('dac off'); e.run(.01); check(near(volts(e, I2C2), [0, 0, 0, 0], .01), 'dac off')
def dfu():
    e = Emu(virgin=False); e.run(.2); e.call(sym['_ZN2hw6rebootEb'], 1); check(e.reset and e.r(TAMP + 0x100) == 0xD5F0B007, 'dfu command resets')
    e = Emu(bkp=0xD5F0B007); e.run(.01); check(getattr(e, 'rom', False) and e.r(TAMP + 0x100) == 0 and not e.r(RCC) >> 24 & 1, 'and lands in the USB loader, once')

if len(sys.argv) > 2: globals()[sys.argv[2]](); sys.exit(check.bad)
jobs = [(n, subprocess.Popen([sys.executable, __file__, sys.argv[1], n], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)) for n in ('boot', 'flight', 'sensor', 'bench', 'dfu')]
bad = 0
for n, p in jobs: print(f'-- {n}\n{p.communicate()[0]}', end=''); bad |= p.returncode
print('\nFAILED' if bad else '\nAll passed'); sys.exit(bad != 0)
