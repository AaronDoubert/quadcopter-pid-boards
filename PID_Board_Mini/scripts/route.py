"""Route the placed board with route.cpp. Usage: /usr/bin/python3 route.py <placed.kicad_pcb> <out.kicad_pcb> <work dir> [iterations] [seed]"""
import os, subprocess, sys
import pcbnew
from pcbnew import VECTOR2I, FromMM as mm
HERE = os.path.dirname(os.path.abspath(__file__))
src, out, W = sys.argv[1:4]; IT = sys.argv[4] if len(sys.argv) > 4 else "150"; SEED = sys.argv[5] if len(sys.argv) > 5 else "1"
b = pcbnew.LoadBoard(src)
WIDE = {"+5V", "+3V3", "VBAT", "VBUS", "/Power/VIN", "/Power/SW_NODE"}; PLANE = {"GND", "+5VA"}
codes = sorted(n for n in b.GetNetInfo().NetsByNetcode() if n > 0); ix = {c: i for i, c in enumerate(codes)}
names = [b.GetNetInfo().GetNetItem(c).GetNetname() for c in codes]
pads, holes = [], []
for f in b.GetFootprints():
    for p in f.Pads():
        c, bb = p.GetPosition(), p.GetBoundingBox(); d = p.GetDrillSize().x / 1e6
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
            holes.append((c.x / 1e6, c.y / 1e6, 3.2)); continue     # 3.05 mm ring + margin
        n = ix.get(p.GetNetCode(), -1)
        if n >= 0 and names[n].startswith("unconnected"): n = -1
        q = bb.GetCenter()
        pads.append(f"{n} {q.x / 1e6} {q.y / 1e6} {bb.GetWidth() / 1e6} {bb.GetHeight() / 1e6} {int(p.GetShape() == pcbnew.PAD_SHAPE_CIRCLE)} {int(d > 0)} {d}")
r = [f"75 75 125 125 {len(pads)} {len(names)} {len(holes)}"] + [f"{int(n in WIDE)} {int(n in PLANE)}" for n in names] + pads + ["%f %f %f" % h for h in holes]
inp, res, exe = (os.path.join(W, x + SEED) for x in ("route.in", "route.out", "router"))
open(inp, "w").write("\n".join(r) + "\n")
subprocess.run(["g++", "-O3", "-march=native", "-o", exe, os.path.join(HERE, "route.cpp")], check=True)
subprocess.run([exe, inp, res, IT, SEED], check=True)
v = lambda x, y: VECTOR2I(mm(float(x)), mm(float(y)))
for line in open(res):
    q = line.split(); net = codes[int(q[1])]
    if q[0] == "V":
        t = pcbnew.PCB_VIA(b); t.SetPosition(v(*q[2:4])); t.SetWidth(mm(0.5)); t.SetDrill(mm(0.3)); t.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    else:
        t = pcbnew.PCB_TRACK(b); t.SetLayer(pcbnew.B_Cu if q[2] == "1" else pcbnew.F_Cu); t.SetWidth(mm(float(q[3]))); t.SetStart(v(*q[4:6])); t.SetEnd(v(*q[6:8]))
    t.SetNetCode(net); b.Add(t)
pcbnew.SaveBoard(out, b); sys.stdout.flush(); os._exit(0)
