"""Floorplan + annealed placement for PID_Board_Mini. Writes placement.json (mm from the board centre, y down, front = up).

Usage: python3 place.py <geometry.json> <work dir> [million steps per run] [seeds] [--refine]
"""
import json, os, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))
G = json.load(open(sys.argv[1])); W = sys.argv[2]
STEPS = float(sys.argv[3]) if len(sys.argv) > 3 else 60; SEEDS = int(sys.argv[4]) if len(sys.argv) > 4 else 4
REFINE = "--refine" in sys.argv
HALF = 25.0; OUT = os.path.join(HERE, "placement.json")

FIX = {}   # ref: (x, y, rotation) of the footprint origin
for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
    FIX[f"H{i + 1}"] = (15.25 * sx, 15.25 * sy, 0)


def by_box(ref, cx, cy, rot):
    """Fix a part by the centre of its courtyard."""
    x0, y0, x1, y1 = G[ref]["box"]; mx, my = (x0 + x1) / 2, (y0 + y1) / 2
    c, s = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[rot]
    FIX[ref] = (round(cx - (mx * c + my * s), 3), round(cy - (-mx * s + my * c), 3), rot)


# trimpot columns: roll on the left edge, pitch on the right (Go, Kp, Ki, Kd from the front), yaw on the rear edge
for k, n in enumerate(("04", "01", "02", "03")):
    by_box(f"RV2{n}", -21.2, -10.1 + 6.0 * k, 0)
    by_box(f"RV3{n}", 21.2, -10.1 + 6.0 * k, 180)
by_box("RV401", 3.75, 21.2, 90); by_box("RV402", 9.95, 21.2, 90)
# test-point columns beside the pots, in signal order: SP, ERR, P, I, D, U, INJ
for k, n in enumerate(("07", "01", "02", "03", "04", "05", "06")):
    FIX[f"TP2{n}"] = (-16.1, -8.7 + 3.0 * k, 0); FIX[f"TP3{n}"] = (16.1, -8.7 + 3.0 * k, 0)
for k, n in enumerate(("01", "02", "03", "04", "05")):
    FIX[f"TP4{n}"] = (1.0 + 2.35 * k, 15.95, 0)
for k in range(5):
    FIX[f"TP{k + 1}"] = (23.7, 12.6 + 2.7 * k, 0)
for k in range(3):
    FIX[f"TP{k + 6}"] = (23.7, -23.0 + 2.7 * k, 0)
FIX["J1"] = (-5.75, HALF - 3.15, 0); FIX["J2"] = (-(HALF - 3.15), -20.7, 270); FIX["J3"] = (0, -(HALF - 2.67), 180)
FIX["SW1"] = (15.6, -22.9, 0); FIX["D4"] = (20.6, -23.9, 0); FIX["U2"] = (0, 0, 0)
START = {"U1": (0, -10, 0), "U3": (-10, -13, 0), "U4": (10, -13, 180), "U201": (-9, 0, 0), "U301": (9, 0, 180), "U202": (0, 7, 0), "U401": (5, 11, 0),
         "U5": (-6, 11, 0), "U6": (-21, 17, 0), "L1": (-20, 21, 0), "U7": (19, 21, 0), "U8": (5, -17, 0)}
# keepouts: label strips of the test points, pots and connectors
KEEP = [(-17.2, -10.6, -14.9, 10.4), (14.9, -10.6, 17.2, 10.4), (-0.2, 13.6, 11.5, 17.0), (20.0, 11.0, 25, 25), (20.9, -25, 25, -16.4),
        (-6, 24.6, 6, 25),
        (-25, -13.9, -17.6, -12.6), (17.6, -13.9, 25, -12.6), (0.2, 17.5, 1.3, 25), (6.3, 17.5, 7.5, 25), (-10.0, 17.3, -1.4, 18.9), (-19.0, -23.2, -17.0, -18.2)]
NEAR = [("C11", 1, "U1", 24, 3), ("C11", 2, "U1", 23, 2), ("C12", 1, "U1", 36, 3), ("C12", 2, "U1", 35, 2), ("C13", 1, "U1", 48, 3), ("C13", 2, "U1", 47, 2),
        ("C14", 1, "U1", 21, 3), ("C14", 2, "U1", 19, 2), ("C15", 1, "U1", 1, 1), ("C17", 1, "U2", 5, 3), ("C18", 1, "U2", 8, 3),
        ("C19", 1, "U3", 1, 3), ("C19", 2, "U3", 10, 1), ("C24", 1, "U4", 1, 3), ("C24", 2, "U4", 10, 1),
        ("C204", 1, "U201", 4, 3), ("C205", 1, "U202", 4, 3), ("C304", 1, "U301", 4, 3), ("C402", 1, "U401", 4, 3), ("C403", 1, "U5", 14, 3),
        ("C2", 1, "U6", 3, 6), ("C2", 2, "U6", 4, 6), ("C1", 1, "U6", 3, 4), ("C1", 2, "U6", 4, 4), ("C4", 1, "L1", 2, 3), ("C5", 1, "L1", 2, 2), ("C4", 2, "U6", 4, 2),
        ("C6", 1, "U7", 1, 3), ("C7", 1, "U7", 5, 3), ("C8", 1, "FB1", 2, 3), ("R1", 2, "C9", 1, 2), ("U6", 1, "C4", 1, 1),
        ("D3", 1, "D1", 1, 2), ("U7", 1, "C5", 1, 0.3), ("FB1", 1, "C5", 1, 0.3)]
E = HALF - 0.25
ZONES = [(("U6", "L1", "C1", "C2", "C3", "C4", "C5", "D1", "D3"), (-E, 10.6, -11.4, E)),          # buck: rear-left corner, by the battery pin
         (("U7", "C6", "C7", "FB1", "C8", "R1", "R2", "C9"), (12.5, 10.6, E, E))]                  # 3.3 V, +5VA filter, VG: rear-right corner
ZONE = {r: z for rs, z in ZONES for r in rs}
PLANES = {"GND", "+5VA", "+3V3", "+5V"}


def weight(net):
    pins = [(r, p[0]) for r, g in G.items() for p in g["pads"] if p[1] == net]
    if not net or net in PLANES or net.startswith("unconnected"): return 0
    if net == "VG": return 0.25
    if net == "/Power/SW_NODE": return 6
    if net == "/Power/BST": return 3
    if net in ("VBAT", "/Power/VIN", "VBUS"): return 1.2
    if net.startswith("/USB"): return 1.5
    # op-amp inverting nodes: high impedance, keep them tiny
    if any(r[:2] in ("U2", "U3", "U4") and len(r) == 4 and p in ("2", "6", "9", "13") for r, p in pins): return 2.5
    if net == "I_HOLD": return 0.5
    return 1.0


refs = sorted(G); nets = sorted({p[1] for g in G.values() for p in g["pads"] if p[1]}); ni = {n: i for i, n in enumerate(nets)}
prev = json.load(open(OUT)) if REFINE else {}
L = [f"{len(refs)} {len(nets)} {len(NEAR)} {len(KEEP)} {HALF - 0.25} {HALF - 0.25}", " ".join(str(weight(n)) for n in nets)]
for r in refs:
    x0, y0, x1, y1 = G[r]["box"]
    m = 0.0 if r[0] in "HT" or r.startswith(("RV", "J")) else 0.3 if G[r]["fp"].startswith(("TSSOP", "MSOP", "LQFP")) else 0.08
    x, y, a = FIX.get(r) or prev.get(r) or START.get(r) or (sum(map(ord, r)) % 17 - 8, sum(map(ord, r)) * 7 % 17 - 8, 0)
    L.append(f"{x0 - m} {y0 - m} {x1 + m} {y1 + m} {" ".join(map(str, ZONE.get(r, (-E, -E, E, E))))} {int(r in FIX)} {x} {y} {int(a) // 90 % 4} {len(G[r]['pads'])}")
    L += [f"{ni.get(p[1], -1)} {p[2]} {p[3]}" for p in G[r]["pads"]]
pi = lambda r, n: next(i for i, p in enumerate(G[r]["pads"]) if p[0] == str(n))
L += [f"{refs.index(a)} {pi(a, pa)} {refs.index(b)} {pi(b, pb)} {w}" for a, pa, b, pb, w in NEAR]
L += [" ".join(map(str, k)) for k in KEEP]
inp = os.path.join(W, "place.in"); open(inp, "w").write("\n".join(L) + "\n")
exe = os.path.join(W, "place"); subprocess.run(["g++", "-O3", "-march=native", "-o", exe, os.path.join(HERE, "place.cpp")], check=True)


def one(s):
    o = os.path.join(W, f"place{s}.out")
    print(subprocess.run([exe, inp, o, str(s), str(STEPS), "0.6" if REFINE else "12"], capture_output=True, text=True, check=True).stdout.strip(), flush=True)
    rows = open(o).read().split("\n"); wl, nc, ov = map(float, rows[0].split())
    return wl + nc + 50 * ov, [list(map(float, q.split())) for q in rows[1:] if q]


with ThreadPoolExecutor(4) as ex:
    best = min(ex.map(one, range(1, SEEDS + 1)), key=lambda t: t[0])
json.dump({r: [round(x, 3), round(y, 3), int(a) * 90] for r, (x, y, a) in zip(refs, best[1])}, open(OUT, "w"), indent=0)
print("best", round(best[0], 1))
