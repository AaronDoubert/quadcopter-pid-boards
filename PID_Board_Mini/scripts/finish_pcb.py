"""Copper pours, stitching vias and silkscreen on the routed board. Usage: /usr/bin/python3 finish_pcb.py <routed.kicad_pcb> <out.kicad_pcb>"""
import math, os, sys
import pcbnew
from pcbnew import VECTOR2I, FromMM as mm, F_Cu, B_Cu, F_SilkS, B_SilkS
b = pcbnew.LoadBoard(sys.argv[1]); H = 25.0
v = lambda x, y: VECTOR2I(mm(100 + x), mm(100 + y))
xy = lambda p: (p.x / 1e6 - 100, p.y / 1e6 - 100)
fp = {f.GetReference(): f for f in b.GetFootprints()}
pads = [p for f in fp.values() for p in f.Pads()]
cu = [p for p in pads if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH]
pad = lambda r, n: next(p for p in fp[r].Pads() if p.GetNumber() == n)
net = lambda n: b.FindNet(n)


# ---------------------------------------------------------------- pours
def zone(pts, layer, n, name, prio, clear, solid):
    z = pcbnew.ZONE(b); o = z.Outline(); o.NewOutline()
    for x, y in pts: o.Append(v(x, y))
    z.SetLayer(layer); z.SetNet(net(n)); z.SetZoneName(name); z.SetAssignedPriority(prio)
    z.SetLocalClearance(mm(clear)); z.SetMinThickness(mm(0.15)); z.SetThermalReliefGap(mm(0.15)); z.SetThermalReliefSpokeWidth(mm(0.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL if solid else pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS); b.Add(z)


def hull(ps):
    ps = sorted(set(ps))
    def half(q):
        h = []
        for p in q:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0: h.pop()
            h.append(p)
        return h[:-1]
    return half(ps) + half(ps[::-1])


def power(n, name, prio, items, grow=0.25):
    q = []
    for r, k in items:
        bb = pad(r, k).GetBoundingBox(); (x0, y0), (x1, y1) = xy(bb.GetOrigin()), xy(bb.GetEnd())
        q += [(max(-24.6, min(24.6, x)), max(-24.6, min(24.6, y))) for x in (x0 - grow, x1 + grow) for y in (y0 - grow, y1 + grow)]
    zone(hull(q), F_Cu, n, name, prio, 0.2, True)


power("/Power/SW_NODE", "SW", 6, [("U6", "5"), ("C3", "2"), ("L1", "1")], 0.05)
power("/Power/VIN", "VIN", 5, [("U6", "3"), ("U6", "2"), ("C2", "1"), ("C1", "1"), ("D3", "1"), ("D1", "1")])
power("+5V", "5V_BUCK", 4, [("L1", "2"), ("C4", "1"), ("C5", "1")])
power("VBAT", "VBAT", 3, [("D1", "2"), ("J1", "2")])
Q = H - 0.35; sq = [(-Q, -Q), (Q, -Q), (Q, Q), (-Q, Q)]
zone(sq, F_Cu, "GND", "GND_TOP", 1, 0.15, False); zone(sq, B_Cu, "GND", "GND_BOTTOM", 1, 0.15, False)

# ---------------------------------------------------------------- stitching vias
gnd = net("GND").GetNetCode()
tracks = list(b.GetTracks())
holes = [xy(t.GetPosition()) for t in tracks if t.GetClass() == "PCB_VIA"]
rings = [xy(fp[f"H{i}"].GetPosition()) for i in range(1, 5)]


def free(x, y, src=None):
    if max(abs(x), abs(y)) > H - 0.75 or any(math.hypot(x - a, y - c) < 0.62 for a, c in holes) or any(math.hypot(x - a, y - c) < 3.35 for a, c in rings): return False
    p = v(x, y)
    for q in cu:
        for L in (F_Cu, B_Cu):
            if q.IsOnLayer(L) and q.GetEffectiveShape(L).Collide(p, mm(0.25 + (0.1 if q.GetNetCode() == gnd else 0.2))): return False
    for t in tracks:
        if t.GetNetCode() != gnd and t.GetClass() != "PCB_VIA" and t.GetEffectiveShape().Collide(p, mm(0.25 + 0.16)): return False
    if src:       # power ground: a straight track from the pad to the via must fit too
        g = pcbnew.SEG(v(*src), p); m = lambda w: mm(0.15 + w)
        return not (any(q.GetNetCode() != gnd and q.IsOnLayer(F_Cu) and q.GetEffectiveShape(F_Cu).Collide(g, m(0.15)) for q in cu)
                    or any(t.GetNetCode() != gnd and t.IsOnLayer(F_Cu) and t.GetEffectiveShape().Collide(g, m(0.15)) for t in tracks))
    for z in b.Zones():
        if z.GetNetname() in ("/Power/SW_NODE", "/Power/VIN", "+5V", "VBAT") and z.Outline().Collide(p, mm(0.45)): return False
    return True


added = []
def via(x, y, src=None):
    if src:
        t = pcbnew.PCB_TRACK(b); t.SetLayer(F_Cu); t.SetWidth(mm(0.3)); t.SetStart(v(*src)); t.SetEnd(v(x, y)); t.SetNetCode(gnd); b.Add(t)
    t = pcbnew.PCB_VIA(b); t.SetPosition(v(x, y)); t.SetWidth(mm(0.5)); t.SetDrill(mm(0.3)); t.SetLayerPair(F_Cu, B_Cu); t.SetNetCode(gnd); b.Add(t)
    holes.append((x, y)); added.append(t)


for r, k, n in (("U6", "4", 3), ("C2", "2", 3), ("C1", "2", 4), ("C4", "2", 3), ("C5", "2", 3), ("D3", "2", 3), ("J1", "1", 3), ("C8", "2", 2), ("U7", "2", 1)):
    c = xy(pad(r, k).GetPosition()); got = 0     # power grounds: several vias as close as possible
    for d in range(5, 26):
        for a in range(24):
            x, y = c[0] + d * 0.1 * math.cos(a * math.pi / 12), c[1] + d * 0.1 * math.sin(a * math.pi / 12)
            if got < n and free(x, y, c): via(x, y, c); got += 1
    print(r, "power vias", got)
N = 21; near = len(added)
for i in range(N):
    for j in range(N):
        x, y = -24 + 48 * i / (N - 1), -24 + 48 * j / (N - 1)
        if all(math.hypot(x - a, y - c) > 1.7 for a, c in holes) and free(x, y): via(x, y)
fill = pcbnew.ZONE_FILLER(b); fill.Fill(b.Zones())
keep = [z for z in b.Zones() if not z.GetIsRuleArea() and z.GetNetname() == "GND"]
drop = [t for t in added if sum(z.HitTestFilledArea(z.GetLayer(), t.GetPosition(), 0) for z in keep if z.GetLayer() in (F_Cu, B_Cu)) < 1]
for t in drop: b.Remove(t)
print("stitching vias", len(added) - len(drop), "of which power", near, "dropped", len(drop))

# ---------------------------------------------------------------- silkscreen
for f in fp.values():
    f.Reference().SetVisible(False); f.Value().SetVisible(False)
    for g in f.GraphicalItems():
        if g.GetLayer() == pcbnew.F_Fab and isinstance(g, pcbnew.PCB_TEXT): g.SetVisible(False) if hasattr(g, "SetVisible") else None
boxes = []      # what a label must stay clear of: (x0, y0, x1, y1)
for p in cu:
    if not p.IsOnLayer(F_Cu): continue
    bb = p.GetBoundingBox(); boxes.append((*xy(bb.GetOrigin()), *xy(bb.GetEnd())))
for f in fp.values():      # library outlines, and bodies: a label under a part is useless
    r = f.GetReference(); c = f.GetCourtyard(pcbnew.F_CrtYd).BBox()
    if r[0] not in "TH": boxes.append(tuple(q + e for q, e in zip((*xy(c.GetOrigin()), *xy(c.GetEnd())), (0.2, 0.2, -0.2, -0.2))))
    for g in f.GraphicalItems():
        if g.GetLayer() == F_SilkS: bb = g.GetBoundingBox(); boxes.append((*xy(bb.GetOrigin()), *xy(bb.GetEnd())))
for x, y in rings: boxes.append((x - 1.75, y - 1.75, x + 1.75, y + 1.75))


def text(s, x, y, size=0.8, rot=0, layer=F_SilkS, just=0, thick=None):
    t = pcbnew.PCB_TEXT(b); t.SetText(s); t.SetLayer(layer); t.SetTextSize(VECTOR2I(mm(size), mm(size))); t.SetTextThickness(mm(thick or max(0.12, size * 0.15)))
    t.SetPosition(v(x, y)); t.SetTextAngleDegrees(rot); t.SetMirrored(layer == B_SilkS); t.SetHorizJustify((pcbnew.GR_TEXT_H_ALIGN_CENTER, pcbnew.GR_TEXT_H_ALIGN_LEFT, pcbnew.GR_TEXT_H_ALIGN_RIGHT)[just])
    return t


def tb(t):
    c = t.GetEffectiveTextShape().BBox(); return c.GetLeft() / 1e6 - 100, c.GetTop() / 1e6 - 100, c.GetRight() / 1e6 - 100, c.GetBottom() / 1e6 - 100

hit = lambda a, m=0.08: any(a[0] - m < c[2] and a[2] + m > c[0] and a[1] - m < c[3] and a[3] + m > c[1] for c in boxes) or min(a[:2]) < -24.7 or max(a[2:]) > 24.7
def put(t, warn=True):
    if warn and hit(tb(t), -0.1): print("  label over something:", t.GetText(), [round(q, 2) for q in tb(t)])
    b.Add(t); boxes.append(tb(t))


for i, nm in enumerate(("SP", "ERR", "P", "I", "D", "U", "INJ")):
    for ax in (2, 3):
        x, y = xy(fp[f"TP{ax}{(7, 1, 2, 3, 4, 5, 6)[i]:02d}"].GetPosition()); put(text(nm, x, y - 1.25))
for i, nm in enumerate(("ERR", "P", "I", "U", "INJ")):
    x, y = xy(fp[f"TP4{i + 1:02d}"].GetPosition()); put(text(nm, x, y - 1.25))
for i, nm in enumerate(("GND", "5VA", "3V3", "VG", "GND", "DIO", "CLK", "RST")):
    x, y = xy(fp[f"TP{i + 1}"].GetPosition()); put(text(nm, x - 0.2, y - 1.25))
box = lambda r: [sum(q) / 2 for q in ((lambda c: (xy(c.GetOrigin())[k], xy(c.GetEnd())[k]))(fp[r].GetCourtyard(pcbnew.F_CrtYd).BBox()) for k in (0, 1))]
for ax, nm in ((2, "ROLL"), (3, "PITCH")):
    for k, (n, l) in enumerate((("04", f"{nm} GO"), ("01", "KP"), ("02", "KI"), ("03", "KD"))):
        x, y = box(f"RV{ax}{n}"); put(text(l, x, y - 3.0))
for n, l in (("01", "YAW KP"), ("02", "YAW KI")):
    x, y = box(f"RV4{n}"); put(text(l, x - 3.05, y, 0.8, 90))
for k, l in ((1, "-"), (2, "+"), (3, "1"), (4, "2"), (5, "3"), (6, "4"), (8, "I")):
    x, y = xy(pad("J1", str(k)).GetPosition()); put(text(l, x, y - 1.45))
for k, l in enumerate(("5V", "G", "TX", "RX")):
    x, y = xy(pad("J2", str(k + 1)).GetPosition()); put(text(l, x + 1.05, y, 0.8, 0, just=1))
hid = []
for r in sorted(fp, key=lambda r: ({"U": 0, "D": 1, "L": 1, "S": 1, "J": 1, "F": 1}.get(r[0], 2), r)):   # reference where it fits, nearest spot first
    if r[0] in "THRC": continue        # R and C are too dense to label without ambiguity
    f = fp[r]; c = f.GetCourtyard(pcbnew.F_CrtYd).BBox(); (x0, y0), (x1, y1) = xy(c.GetOrigin()), xy(c.GetEnd()); mx, my = (x0 + x1) / 2, (y0 + y1) / 2
    done = False; big = r[0] in "UJDLSF"
    for gap in ((0.45, 0.6, 0.9) if big else (0.4, 0.5)):
        for sh in ((0, -0.5, 0.5, -1, 1, -2, 2, -3, 3) if big else (0,)):
            for x, y, a in ((mx + sh, y0 - gap, 0), (mx + sh, y1 + gap, 0), (x0 - gap, my + sh, 90), (x1 + gap, my + sh, 90)):
                t = text(r, x, y, 0.8, a)
                if not done and not hit(tb(t)): b.Add(t); boxes.append(tb(t)); done = True
    if not done: hid.append(r)
print("labels that found no room:", hid)
for x, y in ((-12, -24), (-14, -24), (7.5, -24), (-8, -24), (12, -20), (17, -20)):
    if not hit(tb(text("FRONT", x, y))): put(text("FRONT", x, y)); break
else: print("  FRONT label blocked")

B = lambda s, x, y, z=1.0, j=0, th=None: b.Add(text(s, x, y, z, 0, B_SilkS, j, th))      # the bottom has no parts: use it as the crib sheet
B("PID_Board_Mini rev A", 0, -3.2, 1.6, 0, 0.25); B("analog PID flight controller, STM32G431 front end", 0, -0.9, 0.9)
for i, s in enumerate(("Trimpots: clockwise = more ohms", "KP, KD, GO: more ohms = more gain", "KI: more ohms = LESS integral",
                       "TP volts are relative to VG (half of 5VA)", "INJ: leave open to fly")): B(s, 0, 1.4 + 1.5 * i)
B("ESC (J1), pin 1 first:", 0, 10.4); B("BAT-  BAT+  M1  M2  M3  M4  nc  CURRENT", 0, 11.9); B("BATTERY 2S-4S ONLY", 0, 13.9, 1.2, 0, 0.2)
B("RADIO (J2): 5V  GND  receiver-TX  receiver-RX", 0, -12.3, 0.9); B("USB (J3): hold BOOT while plugging in = DFU", 0, -10.7, 0.9); B("^ FRONT ^", 0, -15.5, 1.4, 0, 0.2)
fill.Fill(b.Zones())
pcbnew.SaveBoard(sys.argv[2], b); sys.stdout.flush(); os._exit(0)
