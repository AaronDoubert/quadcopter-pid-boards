"""BOM and pick-and-place files. Usage: make_fab.py <netlist.xml> <raw KiCad .pos csv> <fab dir>"""
import csv, os, re, sys
import xml.etree.ElementTree as ET
xml, pos, out = sys.argv[1:4]
# KiCad -> JLCPCB zero-angle differences, from the JLCKicadTools rotation table; MSOP is assumed to follow SSOP/TSSOP
ROT = [("TSOT-23", 180), ("SOT-363", 180), ("SOT-23", -90), ("LQFP-", 270), ("TSSOP-", 270), ("MSOP-", 270)]
G = {}
for c in ET.parse(xml).getroot().iter("comp"):
    r = c.get("ref"); f = {p.get("name"): p.get("value") for p in c.iter("property")}
    if r.startswith(("TP", "H")): continue
    G.setdefault((c.findtext("value"), c.findtext("footprint").split(":")[1], f.get("LCSC") or ""), []).append(r)
key = lambda r: (re.sub(r"\d", "", r), int(re.sub(r"\D", "", r)))
rows = sorted(((v, ",".join(sorted(rs, key=key)), fp, l, len(rs)) for (v, fp, l), rs in G.items()), key=lambda t: key(t[1].split(",")[0]))
assert all(t[3] for t in rows), [t for t in rows if not t[3]]
for name, sel, head in (("PID_Board_Mini_BOM_JLCPCB.csv", lambda t: not t[1].startswith("RV"), ["Comment", "Designator", "Footprint", "LCSC Part #"]),
                        ("PID_Board_Mini_BOM_all.csv", lambda t: True, ["Comment", "Designator", "Footprint", "LCSC Part #", "Qty"])):
    with open(os.path.join(out, name), "w", newline="") as f:
        w = csv.writer(f); w.writerow(head); w.writerows(t[:len(head)] for t in rows if sel(t))
bom = {r for t in rows for r in t[1].split(",") if not r.startswith("RV")}; n = 0
with open(os.path.join(out, "PID_Board_Mini_CPL_JLCPCB.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
    for q in sorted(csv.DictReader(open(pos)), key=lambda q: key(q["Ref"])):
        if q["Ref"] not in bom: continue
        d = next((a for p, a in ROT if q["Package"].startswith(p)), 0); n += 1
        w.writerow([q["Ref"], f"{float(q['PosX']):.4f}mm", f"{float(q['PosY']):.4f}mm", "Top", f"{(float(q['Rot']) + d) % 360:g}"])
assert n == len(bom), (n, len(bom))
print("BOM lines", len(rows), "| SMD placements", n, "| hand-soldered trimpots", sum(t[4] for t in rows if t[1].startswith("RV")))
