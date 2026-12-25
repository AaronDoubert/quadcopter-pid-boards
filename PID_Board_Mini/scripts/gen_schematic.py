"""Generate the PID_Board_Mini schematic.

Usage: python3 gen_schematic.py <project_dir> [expected_nets.json]

Architecture (see ../DESIGN.md): one STM32G431 replaces the two ATtinys; it reads the IMU over SPI,
writes two MCP4728 quad DACs, reads back the PID outputs and drives the ESC. The PID itself is all
op-amps and trimpots. Every summing stage is an inverting summer around one quiet half-supply
reference (VG), so the whole PID fits in four quad op-amps and VG needs no buffer.
"""
import json, os, sys
import sheetlib as sl
from sheetlib import Sheet, stage, U, OPA, OPA_VAL, SW_VAL, UNIT_PINS, fmt

sl.PROJ_DIR = os.path.abspath(sys.argv[1])
EXPECT_OUT = sys.argv[2] if len(sys.argv) > 2 else None

sl.FP.update({
    "R": "Resistor_SMD:R_0402_1005Metric",
    "C0402": "Capacitor_SMD:C_0402_1005Metric",
    "C0603": "Capacitor_SMD:C_0603_1608Metric",
    "C0805": "Capacitor_SMD:C_0805_2012Metric",
    "C1206": "Capacitor_SMD:C_1206_3216Metric",
    "FB": "Inductor_SMD:L_0603_1608Metric",
    "L": "Inductor_SMD:L_Changjiang_FNR3015S",
    "TSSOP14": "Package_SO:TSSOP-14_4.4x5mm_P0.65mm",
    "MSOP10": "Package_SO:MSOP-10_3x3mm_P0.5mm",
    "LQFP48": "Package_QFP:LQFP-48_7x7mm_P0.5mm",
    "LGA14": "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y",
    "TSOT6": "Package_TO_SOT_SMD:TSOT-23-6",
    "SOT5": "Package_TO_SOT_SMD:SOT-23-5",
    "SOT6": "Package_TO_SOT_SMD:SOT-23-6",
    "SOT363": "Package_TO_SOT_SMD:SOT-363_SC-70-6",
    "SOD123": "Diode_SMD:D_SOD-123",
    "SMF": "Diode_SMD:D_SMF",
    "LED": "LED_SMD:LED_0603_1608Metric",
    "TP": "TestPoint:TestPoint_Pad_D1.0mm",
    "RV": "Potentiometer_THT:Potentiometer_Bourns_3266W_Vertical",
    "JST4": "Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal",
    "JST8": "Connector_JST:JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal",
    "USB": "Connector_USB:USB_Micro-B_Molex_47346-0001",
    "SW": "Button_Switch_SMD:SW_SPST_PTS810",
    "HOLE": "MountingHole:MountingHole_3.2mm_M3",
})
FP = sl.FP
R0402 = FP["R"]
# JLCPCB / LCSC numbers, each checked in the JLCPCB catalogue on 2026-12-25
sl.LCSC.update({(v, R0402): c for v, c in {
    "100": "C25076", "1k": "C11702", "4.7k": "C25900", "10k": "C25744", "15k": "C25756", "22k": "C25768",
    "27k": "C25771", "33k": "C25779", "47k": "C25792", "100k": "C25741", "1M": "C26083", "10k 0.1%": "C190095"}.items()})
sl.LCSC.update({
    ("100nF", FP["C0402"]): "C1525", ("100nF 50V", FP["C0603"]): "C14663", ("100nF X7R", FP["C0603"]): "C14663",
    ("1uF", FP["C0402"]): "C52923", ("1nF", FP["C0402"]): "C1523", ("220nF", FP["C0402"]): "C16772",
    ("10nF X7R", FP["C0603"]): "C57112", ("10uF", FP["C0603"]): "C19702", ("1uF X7R", FP["C0805"]): "C28323",
    ("22uF", FP["C0805"]): "C45783", ("10uF 50V", FP["C1206"]): "C13585",
    "600R": "C1002", "4.7uH": "C167753", "TLV9004IPWR": "C2058050", "74HC4066PW": "C2651899", "MCP4728-E/UN": "C108207",
    "STM32G431CBT6": "C529355", "LSM6DS3TR-C": "C967633", "AP63205WU-7": "C2071056", "AP2112K-3.3": "C51118",
    "USBLC6-2SC6": "C7519", "BAV99S": "C68987", "B5819W": "C8598", "SMF18A": "C19077512", "red": "C2286",
    "ELRS_RX": "C160404", "ESC_4in1": "C160407", "USB_Micro": "C132560", "BOOT": "C843674", "100k": "C118925", "50k": "C124984",
})
sl.GLOBAL.update({"VG", "I_HOLD", "U_ROLL", "U_PITCH", "U_YAW", "ROLL_RATE", "PITCH_RATE", "YAW_RATE", "ROLL_ANGLE_N",
                  "PITCH_ANGLE_N", "ROLL_CMD", "PITCH_CMD", "YAW_CMD_N", "VBAT", "VBAT_SENSE", "ROLL_RATE_SP_N",
                  "PITCH_RATE_SP_N", "VBUS"})


class Refs:
    def __init__(self, n):
        self.n, self.c = n, {}

    def __call__(self, p):
        self.c[p] = self.c.get(p, 0) + 1
        return f"{p}{self.n}{self.c[p]:02d}"


def cap(sh, x, y, ref, val, fp, top, bot="GND"):
    a, b, _ = sh.two("C", ref, val, fp, x, y, horizontal=False)
    sh.pwr(top, *a) if top in sl.POWER else (sh.wire(a, (a[0], a[1] - 2.54)), sh.label(top, a[0], a[1] - 2.54, 90))
    sh.pwr(bot, *b)
    sh.expect(top, f"{ref}.1"); sh.expect(bot, f"{ref}.2")


def series(sh, kind, ref, val, fp, x, y, n1, n2, stub=2.54, **kw):
    """Horizontal 2-pin part with a label or power symbol on each end."""
    a, b, nums = sh.two(kind, ref, val, fp, x, y, **kw)
    for (px, py), num, net, d in ((a, nums[0], n1, -1), (b, nums[1], n2, 1)):
        ex = px + d * stub
        sh.wire((px, py), (ex, py))
        if net in sl.POWER:
            up = net != "GND"
            sh.pwr(net, ex, py, (90 if d < 0 else 270) if up else (270 if d < 0 else 90))
        else:
            sh.label(net, ex, py, 0 if d > 0 else 180)
        sh.expect(net, f"{ref}.{num}")


def tp(sh, ref, net, x, y):
    t = sh.place("Connector", "TestPoint", ref, net, FP["TP"], x, y, 270, ref_xy=(x + 5.08, y - 1.27), hide_val=True)
    if net in sl.POWER:
        sh.wire(t["1"][:2], (x - 2.54, y))
        sh.pwr(net, x - 2.54, y, 270 if net == "GND" else 90)
        sh.expect(net, f"{ref}.1")
    else:
        sh.pin_net(t, ref, "1", net)


def flag_on(sh, net, x, y):
    if net in sl.POWER:
        sh.pwr(net, x, y)
    else:
        sh.label(net, x, y, 180)
    sh.wire((x, y), (x + 5.08, y))
    sh.flag(x + 5.08, y, 0 if net != "GND" else 180)


def quad_power(sh, x, y, ref, cref):
    t = sh.place(*OPA, ref, OPA_VAL, FP["TSSOP14"], x, y, 0, 5, ref_xy=(x + 2.54, y - 1.27), val_xy=(x + 5.08, y + 1.27))
    sh.pwr("+5VA", *t["4"][:2]); sh.pwr("GND", *t["11"][:2])
    sh.expect("+5VA", f"{ref}.4"); sh.expect("GND", f"{ref}.11")
    cap(sh, x + 20.32, y, cref, "100nF", FP["C0402"], "+5VA")


# ------------------------------------------------------------------ analog PID
def rate_cell(sh, n, ax, sp_net, i_res, with_d, sum_ref, sum_unit, rv):
    """Rate error, P, I, (D) and the output summer. All stages are inverting summers around VG."""
    nx = Refs(n)
    R = lambda v: ("R", nx("R"), v, FP["R"])
    C = lambda v, k: ("C", nx("C"), v, FP[k])
    u = f"U{n}01"
    out, e = f"U_{ax}", "ERR"
    r1, r2 = 71.12, 195.58
    stage(sh, 73.66, r1, u, 1, "", "VG",
          inputs=[(sp_net, [R("10k")]), (f"{ax}_RATE", [R("10k")]), ("INJ", [R("10k")])],
          fb=[[R("10k")]], out_net=e, tp=nx("TP"), title=f"1  Rate error = SP - 0.909 gyro ({u}A)")
    stage(sh, 165.1, r1, u, 2, "", "VG", inputs=[(e, [R("47k")])],
          fb=[[R("4.7k"), ("RV", f"RV{n}01", "100k", rv[0])]], out_net="P_OUT", tp=nx("TP"), title=f"2  P ({u}B)")
    d = nx("D")
    stage(sh, 261.62, r1, u, 3, "", "VG", inputs=[(e, [R(i_res), ("RV", f"RV{n}02", "100k", rv[1])])],
          fb=[[C("1uF X7R", "C0805")], [R("1M")], [("DD", d, 1, True)], [("DD", d, 2, False)],
              {"sw": ("U5", {2: 1, 3: 2, 4: 3}[n], "I_HOLD")}],
          out_net="I_OUT", tp=nx("TP"), title=f"3  Leaky I + clamp + reset ({u}C)")
    terms = [("P_OUT", [R("10k")]), ("I_OUT", [R("10k")])]
    if with_d:
        stage(sh, 353.06, r1, u, 4, "", "VG", inputs=[(e, [R("27k"), C("100nF X7R", "C0603")])],
              fb=[[R("47k"), ("RV", f"RV{n}03", "100k", rv[2])], [C("10nF X7R", "C0603")]],
              out_net="D_OUT", tp=nx("TP"), title=f"4  Filtered D ({u}D)")
        terms.append(("D_OUT", [R("10k")]))
    stage(sh, 73.66, r2, sum_ref, sum_unit, "", "VG", inputs=terms, fb=[[R("10k")]], out_net=out, tp=nx("TP"),
          title=f"{5 if with_d else 4}  Output summer -> {out} ({sum_ref}{'ABCD'[sum_unit - 1]})")
    tp(sh, nx("TP"), "INJ", 38.1, 274.32)
    sh.text("INJ: loop-gain test input. Drive it with the AD3 (AC coupled or centred on VG); it adds -1 x INJ to ERR. Leave open to fly.",
            60.96, 275.59, 1.5, False)
    return nx, R, r2


def angle_axis(sh, ax, n, ang_unit, sum_unit):
    rv = ["Kp = (4.7k + R) / 47k", "Ki = 1 / ((33k + R) x 1 uF)", "Kd = (47k + R) x 100 nF", "Go = (10k + R) / 20k (rev B scale)"]
    sh.text(f"{ax} AXIS: angle loop + rate PID", 20.32, 22.86, 2.5)
    sh.text("All voltages are relative to VG (2.5 V). The firmware sends minus the measured angle, so the angle stage gives minus the rate "
            "setpoint and ERR, P, I, D and U keep the rev B signs.", 20.32, 29.21, 1.5, False)
    nx, R, r2 = rate_cell(sh, n, ax, f"{ax}_RATE_SP_N", "33k", True, "U202", sum_unit, rv)
    stage(sh, 190.5, r2, "U202", ang_unit, "", "VG",
          inputs=[(f"{ax}_CMD", [R("22k")]), (f"{ax}_ANGLE_N", [R("22k")])],
          fb=[[R("10k"), ("RV", f"RV{n}04", "50k", rv[3])]], out_net=f"{ax}_RATE_SP_N", tp=nx("TP"),
          title=f"6  Angle P -> minus rate setpoint (U202{'ABCD'[ang_unit - 1]})")
    sh.text("Power + decoupling", 279.4, 180.34, 1.8)
    quad_power(sh, 292.1, 200.66, f"U{n}01", nx("C"))
    if n == 2:
        quad_power(sh, 342.9, 200.66, "U202", nx("C"))
    sh.text("Gains match PID_Board rev B, so its trimpot settings carry over (sim/gains/first_flight_gains.md).\\n"
            "22k + 1k DAC filter into 10k + RV  =  rev B's 0.909 x 0.955 / 20k angle path to 0.2 %.", 279.4, 236.22, 1.5, False)


def yaw_axis(sh):
    sh.text("YAW AXIS: rate PI", 20.32, 22.86, 2.5)
    sh.text("The firmware sends minus the yaw rate command. No D term: rev B left it out of the summer (R413 DNP), so the stage is gone.",
            20.32, 29.21, 1.5, False)
    nx, R, r2 = rate_cell(sh, 4, "YAW", "YAW_CMD_N", "15k", False, "U401", 4,
                          ["Kp = (4.7k + R) / 47k", "Ki = 1 / ((15k + R) x 1 uF)"])
    sh.text("Power + decoupling", 210.82, 180.34, 1.8)
    quad_power(sh, 223.52, 200.66, "U401", nx("C"))
    sh.text("Integrator reset switch (3 of 4 used; I_HOLD high = integrators shorted)", 210.82, 226.06, 1.8)
    t = sh.place("4xxx", "4016", "U5", SW_VAL, FP["TSSOP14"], 231.14, 248.92, 0, 4, ref_xy=(227.33, 251.46), val_xy=(238.76, 254))
    sh.nc(*t["11"][:2]); sh.nc(*t["10"][:2])
    sh.pin_net(t, "U5", "12", "GND")
    t = sh.place("4xxx", "4016", "U5", SW_VAL, FP["TSSOP14"], 269.24, 248.92, 0, 5, ref_xy=(271.78, 247.65), val_xy=(275.59, 250.19))
    sh.pwr("+5VA", *t["14"][:2]); sh.pwr("GND", *t["7"][:2])
    sh.expect("+5VA", "U5.14"); sh.expect("GND", "U5.7")
    cap(sh, 292.1, 248.92, nx("C"), "100nF", FP["C0402"], "+5VA")


# ------------------------------------------------------------------ power
def power_sheet(sh):
    sh.text("POWER: VBAT (2S-4S, from the ESC harness) or USB -> +5V -> +3V3 / +5VA, and the VG reference", 20.32, 22.86, 2.5)
    sh.text("Reverse protection, clamp and buck (AP63205: 3.8-32 V in, fixed 5 V, 1.1 MHz)", 20.32, 43.18, 1.8)
    y = 60.96
    a, k, _ = sh.two("DS", "D1", "B5819W", FP["SOD123"], 45.72, y, flip=True)
    sh.wire((a[0] - 5.08, y), a); sh.label("VBAT", a[0] - 5.08, y, 180)
    sh.expect("VBAT", "D1.2"); sh.expect("VIN", "D1.1")
    U6x, U6y = 121.92, y + 2.54
    t = sh.place("Regulator_Switching", "AP63205WU", "U6", "AP63205WU-7", FP["TSOT6"], U6x, U6y, 0,
                 ref_xy=(U6x - 5.08, U6y - 7.62), val_xy=(U6x + 7.62, U6y - 7.62))
    xs = (60.96, 76.2, 91.44)
    sh.wire(k, (xs[0], y), (xs[1], y), (xs[2], y), (104.14, y), t["3"][:2])
    sh.wire((104.14, y), (104.14, t["2"][1]), t["2"][:2]); sh.junc(104.14, y)
    sh.expect("VIN", "U6.3", "U6.2")
    tv = sh.place("Device", "D_Zener", "D3", "SMF18A", FP["SMF"], xs[0], y + 3.81, 270, ref_xy=(xs[0] - 1.905, y + 7.62), val_xy=(xs[0] - 1.905, y + 10.16), just="right")
    assert tv["1"][:2] == (xs[0], y)      # cathode on VIN (SMF18A is unidirectional)
    sh.pwr("GND", *tv["2"][:2]); sh.junc(xs[0], y)
    sh.expect("VIN", "D3.1"); sh.expect("GND", "D3.2")
    for x, ref, v, f in ((xs[1], "C1", "10uF 50V", FP["C1206"]), (xs[2], "C2", "100nF 50V", FP["C0603"])):
        p, q, _ = sh.two("C", ref, v, f, x, y + 3.81, horizontal=False)
        sh.pwr("GND", *q); sh.junc(x, y); sh.expect("VIN", f"{ref}.1"); sh.expect("GND", f"{ref}.2")
    sh.wire((xs[1], y), (xs[1], y - 5.08)); sh.label("VIN", xs[1], y - 5.08, 90); sh.flag(xs[2], y)
    sh.pwr("GND", *t["4"][:2]); sh.expect("GND", "U6.4")
    sh.pin_net(t, "U6", "5", "SW_NODE", stub=5.08)
    sh.pin_net(t, "U6", "6", "BST", stub=5.08)
    fb = t["1"][:2]
    sh.wire(fb, (fb[0] + 5.08, fb[1])); sh.pwr("+5V", fb[0] + 5.08, fb[1], 270); sh.expect("+5V", "U6.1")
    series(sh, "C", "C3", "100nF", FP["C0402"], 170.18, 60.96, "BST", "SW_NODE")
    l = sh.place("Device", "L", "L1", "4.7uH", FP["L"], 170.18, 76.2, 90, ref_xy=(170.18, 73.66), val_xy=(170.18, 78.74))
    sh.wire(l["1"][:2], (l["1"][0] - 2.54, 76.2)); sh.label("SW_NODE", l["1"][0] - 2.54, 76.2, 180)
    x5 = 187.96
    sh.wire(l["2"][:2], (x5, 76.2), (203.2, 76.2)); sh.pwr("+5V", x5, 76.2); sh.junc(x5, 76.2)
    sh.expect("SW_NODE", "L1.1"); sh.expect("+5V", "L1.2")
    for x, ref in ((x5, "C4"), (203.2, "C5")):
        p, q, _ = sh.two("C", ref, "22uF", FP["C0805"], x, 80.01, horizontal=False)
        sh.pwr("GND", *q); sh.expect("+5V", f"{ref}.1"); sh.expect("GND", f"{ref}.2")

    sh.text("USB power for the bench", 236.22, 43.18, 1.8)
    a, k, _ = sh.two("DS", "D2", "B5819W", FP["SOD123"], 256.54, y, flip=True)
    sh.wire((a[0] - 5.08, y), a); sh.label("VBUS", a[0] - 5.08, y, 180)
    sh.wire(k, (k[0] + 5.08, y)); sh.pwr("+5V", k[0] + 5.08, y, 270)
    sh.expect("VBUS", "D2.2"); sh.expect("+5V", "D2.1")
    sh.text("Runs the MCU, IMU and analog section without a battery.\\nD1 keeps USB power out of the ESC harness.", 236.22, 73.66, 1.5, False)

    sh.text("3.3 V for the MCU, IMU", 20.32, 111.76, 1.8)
    X, Y = 76.2, 132.08
    t = sh.place("Regulator_Linear", "AP2112K-3.3", "U7", "AP2112K-3.3", FP["SOT5"], X, Y, 0, ref_xy=(X - 5.08, Y - 6.35), val_xy=(X + 5.08, Y - 6.35))
    vin, en, vo = t["1"][:2], t["3"][:2], t["5"][:2]
    n5 = (vin[0] - 5.08, vin[1])
    sh.wire(vin, n5, (45.72, vin[1])); sh.wire(en, (n5[0], en[1]), n5); sh.junc(*n5)
    p, q, _ = sh.two("C", "C6", "1uF", FP["C0402"], 45.72, vin[1] + 3.81, horizontal=False)
    sh.pwr("+5V", 45.72, vin[1]); sh.pwr("GND", *q)
    sh.wire(vo, (99.06, vo[1])); sh.pwr("+3V3", 99.06, vo[1])
    p, q, _ = sh.two("C", "C7", "1uF", FP["C0402"], 99.06, vo[1] + 3.81, horizontal=False); sh.pwr("GND", *q)
    sh.pwr("GND", *t["2"][:2])
    sh.expect("+5V", "U7.1", "U7.3", "C6.1"); sh.expect("GND", "U7.2", "C6.2", "C7.2"); sh.expect("+3V3", "U7.5", "C7.1")

    sh.text("Analog 5 V (ferrite filtered)", 139.7, 111.76, 1.8)
    f = sh.place("Device", "FerriteBead", "FB1", "600R", FP["FB"], 160.02, 129.54, 90, ref_xy=(160.02, 125.73), val_xy=(160.02, 133.35))
    a, b = sorted((f["1"], f["2"])); na = "1" if a == f["1"] else "2"; nb = "2" if na == "1" else "1"
    sh.wire(a[:2], (a[0] - 5.08, 129.54)); sh.pwr("+5V", a[0] - 5.08, 129.54)
    sh.wire(b[:2], (180.34, 129.54)); sh.pwr("+5VA", 180.34, 129.54)
    sh.expect("+5V", f"FB1.{na}"); sh.expect("+5VA", f"FB1.{nb}")
    p, q, _ = sh.two("C", "C8", "10uF", FP["C0603"], 180.34, 133.35, horizontal=False); sh.pwr("GND", *q)
    sh.expect("+5VA", "C8.1"); sh.expect("GND", "C8.2")

    sh.text("VG: half-supply reference", 220.98, 111.76, 1.8)
    x = 236.22
    p, m1, _ = sh.two("R", "R1", "10k 0.1%", FP["R"], x, 125.73, horizontal=False)
    m2, g, _ = sh.two("R", "R2", "10k 0.1%", FP["R"], x, 138.43, horizontal=False)
    mid = (x, 132.08)
    sh.pwr("+5VA", *p); sh.wire(m1, mid, m2); sh.pwr("GND", *g)
    sh.wire(mid, (248.92, 132.08), (264.16, 132.08)); sh.junc(*mid); sh.junc(248.92, 132.08)
    p, q, _ = sh.two("C", "C9", "220nF", FP["C0402"], 248.92, 135.89, horizontal=False); sh.pwr("GND", *q)
    sh.label("VG", 264.16, 132.08, 0)
    sh.expect("+5VA", "R1.1"); sh.expect("VG", "R1.2", "R2.1", "C9.1"); sh.expect("GND", "R2.2", "C9.2")
    sh.text("The DACs use VDD (+5VA) as their reference, so code 2048 is also half of +5VA and tracks VG:\\n"
            "no TL431, no VSET trim. VG drives only op-amp + inputs, so it needs no buffer. 5k x 220 nF = 1.1 ms\\n"
            "matches the 1k x 1 uF DAC filters, so supply ripple reaches both sides of each stage alike.", 220.98, 154.94, 1.5, False)

    sh.text("Battery voltage sense (x 1/11)", 20.32, 172.72, 1.8)
    x = 45.72
    p, m1, _ = sh.two("R", "R3", "100k", FP["R"], x, 187.96, horizontal=False)
    m2, g, _ = sh.two("R", "R4", "10k", FP["R"], x, 200.66, horizontal=False)
    mid = (x, 194.31)
    sh.wire(p, (x, p[1] - 2.54)); sh.label("VBAT", x, p[1] - 2.54, 90); sh.wire(m1, mid, m2); sh.pwr("GND", *g)
    sh.wire(mid, (60.96, mid[1]), (76.2, mid[1])); sh.junc(*mid); sh.junc(60.96, mid[1])
    p, q, _ = sh.two("C", "C10", "100nF", FP["C0402"], 60.96, mid[1] + 3.81, horizontal=False); sh.pwr("GND", *q)
    sh.label("VBAT_SENSE", 76.2, mid[1], 0)
    sh.expect("VBAT", "R3.1"); sh.expect("VBAT_SENSE", "R3.2", "R4.1", "C10.1"); sh.expect("GND", "R4.2", "C10.2")

    sh.text("Supply test points", 139.7, 172.72, 1.8)
    for i, (ref, net) in enumerate((("TP1", "GND"), ("TP2", "+5VA"), ("TP3", "+3V3"), ("TP4", "VG"), ("TP5", "GND"))):
        tp(sh, ref, net, 160.02, 182.88 + 10.16 * i)
    sh.text("ERC flags", 220.98, 172.72, 1.8)
    for i, net in enumerate(("+5V", "+5VA", "VBAT")):
        flag_on(sh, net, 231.14 + 25.4 * i, 190.5)


# ------------------------------------------------------------------ root: digital
SHEETS = [("Power", "power.kicad_sch", 2), ("PID_Roll", "pid_roll.kicad_sch", 3),
          ("PID_Pitch", "pid_pitch.kicad_sch", 4), ("PID_Yaw", "pid_yaw.kicad_sch", 5)]


def root_sheet(sh, root_uuid):
    sh.text("DIGITAL I/O: the STM32 feeds the analog PID (IMU + radio -> DACs) and turns its outputs into ESC signals", 20.32, 22.86, 2.5)
    X, Y = 121.92, 91.44
    sh.text("MCU: STM32G431CBT6 (170 MHz, FPU, USB DFU)", 86.36, 40.64, 1.8)
    t = sh.place("MCU_ST_STM32G4", "STM32G431CBTx", "U1", "STM32G431CBT6", FP["LQFP48"], X, Y, 0, ref_xy=(X - 12.7, Y - 43.18), val_xy=(X + 15.24, Y - 43.18))
    pins = {"6": None, "3": None, "4": None, "27": None, "32": None, "39": None, "40": None, "41": None, "46": None,
            "2": "LED", "7": "NRST", "8": "M1", "9": "M2", "22": "M3", "25": "M4",
            "10": "ADC_ROLL", "11": "VG", "28": "ADC_PITCH", "29": "ADC_YAW", "17": "VBAT_SENSE", "16": "ADC_CUR",
            "12": "IMU_CS", "13": "IMU_SCK", "14": "IMU_MISO", "15": "IMU_MOSI", "18": "IMU_INT", "26": "I_HOLD",
            "5": "SDA_B", "31": "SCL_B", "30": "SCL_A", "42": "SDA_A", "43": "CRSF_TX", "44": "CRSF_RX", "45": "BOOT0",
            "33": "USB_DM", "34": "USB_DP", "37": "SWDIO", "38": "SWCLK", "20": "+3V3"}
    for num, net in pins.items():
        sh.pin_net(t, "U1", num, net, stub=0 if net is None else 5.08)
    # supply pins: one bus on top, one below
    for nums, net, yy in ((("1", "24", "36", "48", "21"), "+3V3", -5.08), (("19", "23"), "GND", 5.08)):
        pts = sorted(t[n][:2] for n in nums)
        yb = pts[0][1] + yy
        for p in pts:
            sh.wire(p, (p[0], yb))
        sh.wire(*[(p[0], yb) for p in pts])
        for p in pts[1:-1]:
            sh.junc(p[0], yb)
        sh.pwr(net, pts[0][0], yb)
        sh.expect(net, *(f"U1.{n}" for n in nums))
    sh.expect("GND", "U1.35", "U1.47")   # stacked on pin 23
    sh.text("MCU decoupling", 20.32, 40.64, 1.8)
    for i, (ref, v, f) in enumerate((("C11", "100nF", "C0402"), ("C12", "100nF", "C0402"), ("C13", "100nF", "C0402"),
                                     ("C14", "1uF", "C0402"), ("C15", "10uF", "C0603"))):
        cap(sh, 27.94 + 11.43 * i, 54.61, ref, v, FP[f], "+3V3")
    sh.text("Reset, BOOT0 (hold BOOT while plugging in USB = DFU)", 20.32, 73.66, 1.5)
    cap(sh, 27.94, 88.9, "C16", "100nF", FP["C0402"], "NRST")
    s = sh.place("Switch", "SW_Push", "SW1", "BOOT", FP["SW"], 53.34, 88.9, 0, ref_xy=(53.34, 83.82), val_xy=(53.34, 91.44))
    sh.pin_net(s, "SW1", "1", "+3V3"); sh.pin_net(s, "SW1", "2", "BOOT0")
    series(sh, "R", "R5", "10k", FP["R"], 53.34, 99.06, "BOOT0", "GND")
    sh.text("Status LED", 20.32, 111.76, 1.5)
    series(sh, "R", "R6", "1k", FP["R"], 35.56, 121.92, "+3V3", "LED_A")
    l = sh.place("Device", "LED", "D4", "red", FP["LED"], 58.42, 121.92, 180, ref_xy=(58.42, 118.11), val_xy=(58.42, 126.365))
    sh.pin_net(l, "D4", "2", "LED_A"); sh.pin_net(l, "D4", "1", "LED")

    sh.text("IMU: SPI, +-2000 dps", 180.34, 40.64, 1.8)
    X, Y = 210.82, 66.04
    t = sh.place("Sensor_Motion", "LSM6DS3", "U2", "LSM6DS3TR-C", FP["LGA14"], X, Y, 0, ref_xy=(X - 10.16, Y - 13.97), val_xy=(X + 12.7, Y - 13.97))
    for num, net in {"12": "IMU_CS", "13": "IMU_SCK", "14": "IMU_MOSI", "1": "IMU_MISO", "4": "IMU_INT", "9": None}.items():
        sh.pin_net(t, "U2", num, net, stub=0 if net is None else 2.54)
    a, b = t["2"][:2], t["3"][:2]
    sh.wire(a, (a[0] - 15.24, a[1]), (a[0] - 15.24, b[1]), b); sh.pwr("GND", a[0] - 15.24, b[1]); sh.junc(a[0] - 15.24, b[1])
    sh.expect("GND", "U2.2", "U2.3", "U2.6", "U2.7")
    sh.pwr("+3V3", *t["5"][:2]); sh.wire(t["5"][:2], t["8"][:2]); sh.pwr("GND", *t["6"][:2])
    sh.expect("+3V3", "U2.5", "U2.8")
    cap(sh, 241.3, 54.61, "C17", "100nF", FP["C0402"], "+3V3"); cap(sh, 252.73, 54.61, "C18", "100nF", FP["C0402"], "+3V3")
    sh.text("LSM6DSV16X (C5267406) is a lower-noise drop-in", 180.34, 88.9, 1.3, False)

    sh.text("DACs: 12-bit, VDD reference, one I2C bus each (both parts answer at 0x60)", 279.4, 40.64, 1.8)
    for i, (u, sfx, chans, c0, r0) in enumerate((("U3", "A", ("ROLL_ANGLE_N", "ROLL_RATE", "ROLL_CMD", "YAW_RATE"), 19, 7),
                                                 ("U4", "B", ("YAW_CMD_N", "PITCH_CMD", "PITCH_RATE", "PITCH_ANGLE_N"), 24, 13))):
        X, Y = 307.34, 73.66 + 76.2 * i
        t = sh.place("Analog_DAC", "MCP4728", u, "MCP4728-E/UN", FP["MSOP10"], X, Y, 0, ref_xy=(X - 7.62, Y - 8.89), val_xy=(X + 10.16, Y - 8.89))
        sh.pwr("+5VA", *t["1"][:2]); sh.pwr("GND", *t["10"][:2]); sh.expect("+5VA", f"{u}.1"); sh.expect("GND", f"{u}.10")
        sh.pin_net(t, u, "2", f"SCL_{sfx}"); sh.pin_net(t, u, "3", f"SDA_{sfx}"); sh.pin_net(t, u, "4", "GND"); sh.nc(*t["5"][:2])
        cap(sh, X - 5.08, Y - 20.32, f"C{c0}", "100nF", FP["C0402"], "+5VA")
        for k, net in enumerate((f"SCL_{sfx}", f"SDA_{sfx}")):
            series(sh, "R", f"R{r0 + k}", "4.7k", FP["R"], X - 5.08, Y + 20.32 + 8.89 * k, "+5VA", net)
        for k, (num, net) in enumerate(zip("6789", chans)):
            yy = Y - 20.32 + 15.24 * k
            px, py = t[num][:2]
            xr = px + 5.08 + 2.54 * (k if k < 2 else 3 - k)
            sh.wire((px, py), (xr, py), (xr, yy), (344.17, yy))
            rr, cc = f"R{r0 + 2 + k}", f"C{c0 + 1 + k}"
            a, b, _ = sh.two("R", rr, "1k", FP["R"], 347.98, yy)
            sh.wire((344.17, yy), a); nd = (356.87, yy); sh.wire(b, nd, (361.95, yy)); sh.junc(*nd)
            p, q, _ = sh.two("C", cc, "1uF", FP["C0402"], nd[0], yy + 3.81, horizontal=False); sh.pwr("GND", *q)
            sh.label(net, 361.95, yy, 0)
            sh.expect(f"~{u}.{num}", f"{u}.{num}", f"{rr}.1"); sh.expect(net, f"{rr}.2", f"{cc}.1"); sh.expect("GND", f"{cc}.2")

    sh.text("PID outputs to the ADC (0-5 V x 0.6)", 20.32, 149.86, 1.8)
    for i, ax in enumerate(("ROLL", "PITCH", "YAW")):
        yy = 162.56 + 20.32 * i
        a, b, _ = sh.two("R", f"R{20 + 2 * i}", "10k", FP["R"], 48.26, yy)
        sh.wire((a[0] - 5.08, yy), a); sh.label(f"U_{ax}", a[0] - 5.08, yy, 180)
        n1, n2 = (59.69, yy), (72.39, yy)
        sh.wire(b, n1, n2, (77.47, yy)); sh.junc(*n1); sh.junc(*n2); sh.label(f"ADC_{ax}", 77.47, yy, 0)
        p, q, _ = sh.two("R", f"R{21 + 2 * i}", "15k", FP["R"], n1[0], yy + 3.81, horizontal=False); sh.pwr("GND", *q)
        p, q, _ = sh.two("C", f"C{30 + i}", "1nF", FP["C0402"], n2[0], yy + 3.81, horizontal=False); sh.pwr("GND", *q)
        sh.expect(f"U_{ax}", f"R{20 + 2 * i}.1"); sh.expect(f"ADC_{ax}", f"R{20 + 2 * i}.2", f"R{21 + 2 * i}.1", f"C{30 + i}.1")
        sh.expect("GND", f"R{21 + 2 * i}.2", f"C{30 + i}.2")
    sh.text("Integrator hold: released only when the MCU pulls it low", 20.32, 226.06, 1.5)
    series(sh, "R", "R19", "10k", FP["R"], 48.26, 234.95, "+5VA", "I_HOLD")

    sh.text("ESC harness: Aero Selfie 4in1, 8-pin JST-SH", 111.76, 149.86, 1.8)
    t = sh.place("Connector_Generic", "Conn_01x08", "J1", "ESC_4in1", FP["JST8"], 137.16, 170.18, 0, ref_xy=(139.7, 160.02), val_xy=(139.7, 184.15))
    for num, net in {"1": "GND", "2": "VBAT", "3": "M1_ESC", "4": "M2_ESC", "5": "M3_ESC", "6": "M4_ESC", "7": None, "8": "ESC_CUR"}.items():
        sh.pin_net(t, "J1", num, net, stub=0 if net is None else (2.54 if num != "2" else 5.08))
    sh.text("1 BAT-, 2 BAT+, 3-6 motors 1-4, 7 nc, 8 current", 111.76, 189.23, 1.3, False)
    for i in range(4):
        series(sh, "R", f"R{26 + i}", "100", FP["R"], 180.34, 162.56 + 8.89 * i, f"M{i + 1}", f"M{i + 1}_ESC")
    for i in range(4):      # keep the motor lines low while the MCU is in reset or DFU
        series(sh, "R", f"R{31 + i}", "10k", FP["R"], 137.16, 196.85 + 8.89 * i, f"M{i + 1}_ESC", "GND")
    series(sh, "R", "R30", "1k", FP["R"], 180.34, 198.12, "ESC_CUR", "ADC_CUR")
    cap(sh, 203.2, 201.93, "C33", "100nF", FP["C0402"], "ADC_CUR")

    sh.text("Radio: ELRS receiver, CRSF", 220.98, 111.76, 1.8)
    t = sh.place("Connector_Generic", "Conn_01x04", "J2", "ELRS_RX", FP["JST4"], 254, 127, 0, ref_xy=(256.54, 119.38), val_xy=(256.54, 135.89))
    for num, net in {"1": "+5V", "2": "GND", "3": "CRSF_RX", "4": "CRSF_TX"}.items():
        sh.pin_net(t, "J2", num, net, stub=7.62 if num == "1" else 2.54)
    sh.text("1 5V, 2 GND, 3 receiver TX, 4 receiver RX", 220.98, 140.97, 1.3, False)

    sh.text("USB: flashing, tuning log, bench power", 220.98, 152.4, 1.8)
    X, Y = 231.14, 175.26
    t = sh.place("Connector", "USB_B_Micro", "J3", "USB_Micro", FP["USB"], X, Y, 0, ref_xy=(X, Y - 11.43), val_xy=(X + 8.89, Y - 11.43))
    sh.pin_net(t, "J3", "1", "VBUS"); sh.pin_net(t, "J3", "2", "USB_DM"); sh.pin_net(t, "J3", "3", "USB_DP"); sh.nc(*t["4"][:2])
    g, s_ = t["5"][:2], t["SH"][:2]
    sh.wire(s_, g); sh.pwr("GND", *g); sh.expect("GND", "J3.5", "J3.SH")
    X = 266.7
    t = sh.place("Power_Protection", "USBLC6-2SC6", "U8", "USBLC6-2SC6", FP["SOT6"], X, Y, 0, ref_xy=(X + 5.08, Y - 6.35), val_xy=(X + 10.16, Y + 7.62))
    for num, net in {"1": "USB_DP", "6": "USB_DP", "3": "USB_DM", "4": "USB_DM", "2": "GND", "5": "VBUS"}.items():
        sh.pin_net(t, "U8", num, net)

    sh.text("SWD pads", 220.98, 203.2, 1.8)
    for i, (ref, net) in enumerate((("TP6", "SWDIO"), ("TP7", "SWCLK"), ("TP8", "NRST"))):
        tp(sh, ref, net, 241.3, 212.09 + 7.62 * i)
    sh.text("M3 holes, 30.5 x 30.5", 279.4, 203.2, 1.8)
    for i in range(4):
        hx = 284.48 + 12.7 * i
        sh.place("Mechanical", "MountingHole", f"H{i + 1}", "MountingHole", FP["HOLE"], hx, 215.9, ref_xy=(hx, 212.09), val_xy=(hx, 220.98), hide_val=True)
    for i, (name, fname, page) in enumerate(SHEETS):
        x, y = 96.52 + 40.64 * i, 246.38
        sh.items.append(
            f'\t(sheet\n\t\t(at {fmt(x)} {fmt(y)})\n\t\t(size 33.02 15.24)\n\t\t(exclude_from_sim no)\n\t\t(in_bom yes)\n'
            f'\t\t(on_board yes)\n\t\t(dnp no)\n\t\t(stroke\n\t\t\t(width 0.1)\n\t\t\t(type solid)\n\t\t)\n'
            f'\t\t(fill\n\t\t\t(color 0 0 0 0)\n\t\t)\n\t\t(uuid "{U("sheet" + name)}")\n'
            f'\t\t(property "Sheetname" "{name}"\n\t\t\t(at {fmt(x)} {fmt(y - 0.77)} 0)\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t\t(justify left bottom)\n\t\t\t)\n\t\t)\n'
            f'\t\t(property "Sheetfile" "{fname}"\n\t\t\t(at {fmt(x)} {fmt(y + 15.85)} 0)\n\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n\t\t\t\t(justify left top)\n\t\t\t)\n\t\t)\n'
            f'\t\t(instances\n\t\t\t(project "{sl.PROJECT}"\n\t\t\t\t(path "/{root_uuid}"\n\t\t\t\t\t(page "{page}")\n\t\t\t\t)\n\t\t\t)\n\t\t)\n\t)\n')


def main():
    root_uuid = U("root")
    expected = {}

    def collect(sh, name):
        for net, nodes in sh.nets.items():
            key = f"{name}{net}" if net.startswith("~") else net if net in sl.GLOBAL | sl.POWER else f"/{name}/{net}" if name else f"/{net}"
            expected.setdefault(key, set()).update(nodes)

    root = Sheet(f"{sl.PROJECT}.kicad_sch", "PID_Board_Mini: STM32 front end + analog PID", f"/{root_uuid}", "0")
    root_sheet(root, root_uuid)
    root.write(root_uuid, extra_tail='\t(sheet_instances\n\t\t(path "/"\n\t\t\t(page "1")\n\t\t)\n\t)\n')
    collect(root, "")
    fns = {"Power": power_sheet, "PID_Roll": lambda s: angle_axis(s, "ROLL", 2, 1, 2),
           "PID_Pitch": lambda s: angle_axis(s, "PITCH", 3, 4, 3), "PID_Yaw": yaw_axis}
    for i, (name, fname, _) in enumerate(SHEETS):
        sh = Sheet(fname, name.replace("_", " "), f"/{root_uuid}/{U('sheet' + name)}", str(i + 1))
        fns[name](sh)
        sh.write(U("file" + name))
        collect(sh, name)
    pro_path = os.path.join(sl.PROJ_DIR, f"{sl.PROJECT}.kicad_pro")
    if os.path.exists(pro_path):
        pro = json.load(open(pro_path, encoding="utf-8"))
        pro["sheets"] = [[root_uuid, "Root"]] + [[U("sheet" + n), n] for n, _, _ in SHEETS]
        json.dump(pro, open(pro_path, "w", encoding="utf-8"), indent=2)
    if EXPECT_OUT:
        json.dump({k: sorted(v) for k, v in expected.items()}, open(EXPECT_OUT, "w"), indent=1)
    print("generated; expected nets:", len(expected))


main()
