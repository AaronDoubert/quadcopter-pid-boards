"""Check in ngspice that PID_Board_Mini's analog PID matches PID_Board rev B.

Both netlists come straight from the KiCad schematics (kicad-cli), so this tests the drawn circuit,
not a hand-copied model. Usage: python3 compare_revb.py [work dir]
"""
import cmath, math, os, re, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__)); REPO = os.path.join(HERE, "..", "..")
W = sys.argv[1] if len(sys.argv) > 1 else "/tmp"
POTS = {  # ohms between pins 1 and 2+3
    "nominal": dict(P=50e3, I=67e3, D=50e3, A=25e3, YP=50e3, YI=50e3),
    "first flight": dict(P=20e3, I=80e3, D=90e3, A=23.8e3, YP=70e3, YI=20e3),
}


def netlist(sch):
    out = os.path.join(W, os.path.basename(sch) + ".net")
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadsexpr", "-o", out, sch], check=True, capture_output=True)
    s = open(out).read()
    comps = {}
    for b in re.split(r'\n\t\t\(comp\b', s[:s.index("(libparts")])[1:]:
        ref = re.search(r'\(ref "([^"]+)"', b).group(1)
        comps[ref] = (re.search(r'\(value "([^"]*)"', b).group(1), "(name \"dnp\")" in b or "DNP" in b.split("\n")[2])
    pins, names = {}, {}
    for i, b in enumerate(re.split(r'\n\t\t\(net\b', s)[1:]):
        n = re.search(r'\(name "([^"]*)"', b).group(1)
        node = "0" if n == "GND" else f"n{i}"
        names[n] = node
        for r, p in re.findall(r'\(ref "([^"]+)"\)\s*\(pin "([^"]+)"', b):
            pins[r, p] = node
    return comps, pins, names


def num(v):
    m = re.match(r'([\d.]+)\s*(M|k|u|n|)', v)
    return float(m.group(1)) * {"M": 1e6, "k": 1e3, "u": 1e-6, "n": 1e-9, "": 1}[m.group(2)]


def pot(ref, P):
    return {"1": P["YP"] if ref[2] == "4" else P["P"], "2": P["YI"] if ref[2] == "4" else P["I"], "3": P["D"], "4": P["A"]}[ref[-1]]


def deck(comps, pins, names, P, supply, dacs, hold=0):
    """dacs: {(ref, pin): (dc, ac, transient spec)} ideal DAC outputs."""
    L = ["* generated", f"VCC {names[supply]} 0 5",
         ".model dsig D(IS=2.52n RS=0.568 N=1.752 CJO=4p TT=20n BV=100)",
         ".subckt oa p m o vp", "* 1 MHz op-amp with rail-to-rail output (25 mV from each rail)",
         "G1 0 x p m 6.2832m", "R1 x 0 1e8", "C1 x 0 1n", "Dh x hi dclip", "Dl lo x dclip", "Bh hi 0 V=V(vp)-0.025", "Bl lo 0 V=0.025",
         "B1 b 0 V=max(0.025, min(V(vp)-0.025, V(x)))", "R2 b o 50", ".model dclip D(IS=1e-12 N=0.05)", ".ends"]
    shorts = 0
    for ref, (val, dnp) in comps.items():
        k = re.match(r"[A-Z]+", ref).group(0)
        g = lambda p: pins[ref, p]
        if dnp:
            continue
        if k == "R" and (ref, "1") in pins:
            L.append(f"{ref} {g('1')} {g('2')} {num(val)}")
        elif k == "C":
            L.append(f"{ref} {g('1')} {g('2')} {num(val)}")
        elif k == "RV" and ref != "RV101":
            L.append(f"R{ref} {g('1')} {g('3')} {pot(ref, P)}")
        elif k == "D" and "4148" in val:
            L.append(f"{ref} {g('2')} {g('1')} dsig")
        elif val == "BAV99S":
            for i, (a, b) in enumerate((("1", "6"), ("6", "2"), ("4", "3"), ("3", "5"))):
                L.append(f"{ref}_{i} {g(a)} {g(b)} dsig")
        elif val.startswith("MCP6004") or val.startswith("TLV9004"):
            for i, (p, m, o) in enumerate((("3", "2", "1"), ("5", "6", "7"), ("10", "9", "8"), ("12", "13", "14"))):
                L.append(f"X{ref}{i} {g(p)} {g(m)} {g(o)} {g('4')} oa")
        elif "4066" in val:
            for i, (a, b) in enumerate((("1", "2"), ("3", "4"), ("8", "9"))):
                L.append(f"R{ref}{i} {g(a)} {g(b)} {100 if hold else 1e10}")
        elif k == "JP":
            L.append(f"R{ref} {g('1')} {g('2')} 1m"); shorts += 1
    for i, ((r, p), (dc, ac, tr)) in enumerate(dacs.items()):
        L.append(f"VD{i} {pins[r, p]} 0 DC {dc} AC {ac} {tr}")
    for n in sorted({x for l in L[13:] for x in l.split()[1:3] if re.fullmatch(r"n\d+", x)}):
        L.append(f"Rg{n} {n} 0 1e12")
    return L


REVB = {"ROLL_ANGLE": ("U4", "8"), "ROLL_RATE": ("U4", "6"), "PITCH_ANGLE": ("U5", "8"), "PITCH_RATE": ("U5", "6"),
        "YAW_RATE": ("U6", "8"), "YAW_CMD": ("U6", "6"), "ROLL_CMD": ("U7", "8"), "PITCH_CMD": ("U7", "6")}


def mini_dacs(names, pins):
    """Find each DAC output pin through its 1k filter resistor; the firmware negates *_N channels."""
    m = {}
    for sig, net in {"ROLL_ANGLE": "ROLL_ANGLE_N", "ROLL_RATE": "ROLL_RATE", "PITCH_ANGLE": "PITCH_ANGLE_N", "PITCH_RATE": "PITCH_RATE",
                     "YAW_RATE": "YAW_RATE", "YAW_CMD": "YAW_CMD_N", "ROLL_CMD": "ROLL_CMD", "PITCH_CMD": "PITCH_CMD"}.items():
        r = next(r for (r, p), n in pins.items() if n == names[net] and r[0] == "R" and any(q[0] in ("U3", "U4") for q, nn in pins.items() if nn == pins[r, "1"]))
        d = next(q for q, nn in pins.items() if nn == pins[r, "1"] and q[0] in ("U3", "U4"))
        m[sig] = (d, -1 if net.endswith("_N") else 1)
    return m


def run(L, ctl):
    f = os.path.join(W, "t.cir"); o = os.path.join(W, "t.out")
    if os.path.exists(o): os.remove(o)
    open(f, "w").write("\n".join(L + [".options reltol=1e-4 gmin=1e-13", ".control", "set wr_singlescale", ctl.replace("OUT", o), "quit", ".endc", ".end"]) + "\n")
    r = subprocess.run(["ngspice", "-b", f], capture_output=True, text=True, timeout=120)
    if not os.path.exists(o):
        sys.exit("ngspice failed:\n" + (r.stdout + r.stderr)[-3000:])
    return [[float(x) for x in l.split()] for l in open(o)]


A = netlist(os.path.join(REPO, "revisions", "04_tht_rev_b", "PID_Board.kicad_sch")); B = netlist(os.path.join(HERE, "..", "PID_Board_Mini.kicad_sch"))
MB = mini_dacs(B[2], B[1]); print("mini DAC map:", {k: f"{v[0][0]}.{v[0][1]}{'  (negated)' if v[1] < 0 else ''}" for k, v in MB.items()})


def build(which, P, stim, vg, tr=None, hold=0):
    d = {}
    for sig in REVB:
        key, sg = (REVB[sig], 1) if which == "A" else MB[sig]
        amp = 1 if sig == stim else 0
        d[key] = (vg, sg * amp, f"PULSE({vg} {vg + sg * tr} 5m 1u 1u 1 2)" if tr and amp else "")
    c = A if which == "A" else B
    L = deck(*c, P, "+5V" if which == "A" else "+5VA", d, hold)
    if which == "A":
        L.append(f"VSET {c[2]['VSET'] if 'VSET' in c[2] else c[2]['/PID_Reference/VSET']} 0 {vg}")
    return L


worst = (0, 0)
fails = 0
for pname, P in POTS.items():
    for out, stims in (("U_ROLL", ("ROLL_RATE", "ROLL_CMD", "ROLL_ANGLE")), ("U_PITCH", ("PITCH_RATE", "PITCH_CMD", "PITCH_ANGLE")), ("U_YAW", ("YAW_RATE", "YAW_CMD"))):
        for st in stims:
            H = []
            for w, c, vg in (("A", A, 2.048), ("B", B, 2.5)):
                H.append(run(build(w, P, st, vg), f"ac dec 20 0.05 200\nwrdata OUT v({c[2][out]})"))
            diff = [(a[0], abs(20 * math.log10(abs(complex(*a[1:3])) / abs(complex(*b[1:3])))),
                     abs(math.degrees(cmath.phase(complex(*a[1:3]) / complex(*b[1:3]))))) for a, b in zip(*H)]
            # The angle loop crosses over near 1 Hz, so its command/angle paths are judged to 20 Hz; the rate paths to 200 Hz.
            fmax = 20 if ("ANGLE" in st or st in ("ROLL_CMD", "PITCH_CMD")) else 200
            band = [d for d in diff if d[0] <= fmax * 1.001]
            dmag, dph = max(d[1] for d in band), max(d[2] for d in band)
            full = max(d[1] for d in diff)
            worst = (max(worst[0], dmag), max(worst[1], dph)); fails += dmag > 0.1 or dph > 1
            print(f"{pname:13s} {st:12s} -> {out:8s} to {fmax:3d} Hz: {dmag:5.3f} dB, {dph:5.2f} deg   (to 200 Hz: {full:5.3f} dB)")
print(f"Worst case in band: {worst[0]:.3f} dB, {worst[1]:.2f} deg")
print("\nLarge steps (U relative to VG after 5 / 100 / 900 ms):")
for st, amp, out in (("ROLL_CMD", 0.375, "U_ROLL"), ("ROLL_CMD", 1.2, "U_ROLL"), ("ROLL_RATE", 0.6, "U_ROLL"), ("YAW_CMD", 0.6, "U_YAW")):
    row = []
    for w, c, vg in (("A", A, 2.048), ("B", B, 2.5)):
        iout = c[2][f"/PID_{out[2:].title()}/I_OUT"]
        T = run(build(w, POTS["first flight"], st, vg, tr=amp), f"tran 100u 1\nlinearize\nwrdata OUT v({c[2][out]}) v({iout})")
        at = lambda ms: min(T, key=lambda r: abs(r[0] - (5 + ms) * 1e-3))
        row.append(" ".join(f"{at(t)[1] - vg:+.3f}" for t in (5, 100, 900)) + f"  I_OUT {at(900)[2] - vg:+.3f}")
    print(f"  {st:10s} {amp:+.3f} V   rev B: {row[0]}   Mini: {row[1]}")
print("PASS" if not fails else f"{fails} FAILED"); sys.exit(bool(fails))
