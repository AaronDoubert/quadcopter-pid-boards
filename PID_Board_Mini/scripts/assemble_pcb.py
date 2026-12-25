"""Apply placement.json to the board and add outline, planes and keepouts.
Usage: /usr/bin/python3 assemble_pcb.py <in.kicad_pcb> <out.kicad_pcb>"""
import json, math, os, sys
import pcbnew
from pcbnew import VECTOR2I, FromMM as mm
HERE = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(HERE, "placement.json")))
CX = CY = 100.0; H = 25.0; RC = 1.0
b = pcbnew.LoadBoard(sys.argv[1])
v = lambda x, y: VECTOR2I(mm(CX + x), mm(CY + y))
for f in b.GetFootprints():
    x, y, a = P[f.GetReference()]
    f.SetPosition(v(x, y)); f.SetOrientationDegrees(a)
b.SetCopperLayerCount(4)
b.SetLayerType(pcbnew.In1_Cu, pcbnew.LT_POWER); b.SetLayerType(pcbnew.In2_Cu, pcbnew.LT_POWER)


def shape(kind, layer, w, **k):
    s = pcbnew.PCB_SHAPE(b, kind); s.SetLayer(layer); s.SetWidth(mm(w))
    if kind == pcbnew.SHAPE_T_SEGMENT:
        s.SetStart(v(*k["a"])); s.SetEnd(v(*k["b"]))
    else:
        s.SetArcGeometry(v(*k["a"]), v(*k["m"]), v(*k["b"]))
    b.Add(s)


I = H - RC; q = RC * math.sqrt(0.5)
for (sx, sy) in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
    shape(pcbnew.SHAPE_T_ARC, pcbnew.Edge_Cuts, 0.1, a=(sx * H, sy * I), m=(sx * (I + q), sy * (I + q)), b=(sx * I, sy * H))
for a, c in (((-I, -H), (I, -H)), ((H, -I), (H, I)), ((I, H), (-I, H)), ((-H, I), (-H, -I))):
    shape(pcbnew.SHAPE_T_SEGMENT, pcbnew.Edge_Cuts, 0.1, a=a, b=c)


def zone(pts, layer, net, name, prio=0, clear=0.2):
    z = pcbnew.ZONE(b); o = z.Outline(); o.NewOutline()
    for x, y in pts: o.Append(v(x, y))
    z.SetLayer(layer); z.SetNet(b.FindNet(net)); z.SetZoneName(name); z.SetAssignedPriority(prio)
    z.SetLocalClearance(mm(clear)); z.SetMinThickness(mm(0.15)); z.SetThermalReliefGap(mm(0.2)); z.SetThermalReliefSpokeWidth(mm(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL); z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    b.Add(z); return z


Q = H - 0.35
sq = [(-Q, -Q), (Q, -Q), (Q, Q), (-Q, Q)]
zone(sq, pcbnew.In1_Cu, "GND", "GND_PLANE")
zone(sq, pcbnew.In2_Cu, "+5VA", "5VA_PLANE")
for i in range(1, 5):     # screw-head / standoff ring: no copper on the outer layers
    x, y, _ = P[f"H{i}"]
    z = pcbnew.ZONE(b); z.SetIsRuleArea(True); o = z.Outline(); o.NewOutline()
    for k in range(32): o.Append(v(x + 3.05 * math.cos(k * math.pi / 16), y + 3.05 * math.sin(k * math.pi / 16)))
    ls = pcbnew.LSET(); ls.AddLayer(pcbnew.F_Cu); ls.AddLayer(pcbnew.B_Cu); z.SetLayerSet(ls)
    z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowZoneFills(True); z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
    z.SetZoneName(f"STANDOFF_{i}"); b.Add(z)
b.GetTitleBlock().SetTitle("PID_Board_Mini"); b.GetTitleBlock().SetDate("2026-12-25")
pcbnew.SaveBoard(sys.argv[2], b)
print("assembled"); sys.stdout.flush(); os._exit(0)
