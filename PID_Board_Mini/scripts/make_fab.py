"""BOM and pick-and-place files. Usage: make_fab.py <netlist.xml> <raw KiCad .pos csv> <fab dir>"""
import csv, os, re, sys
import xml.etree.ElementTree as ET
xml, pos, out = sys.argv[1:4]
# Angle to add to KiCad's rotation, found by check_rotation.py from the EasyEDA/LCSC footprint of each exact part. Everything else is 0.
# The LED (C2286) and TVS (C19077512) show up there as 180 only because their pads are numbered the other way round: matched by polarity they are 0.
ROT = {"C68987": 270, "C167753": 180, "C529355": 270, "C2651899": 270, "C2071056": 270, "C51118": 270, "C7519": 270, "C2058050": 270}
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
lcsc = {r: t[3] for t in rows for r in t[1].split(",")}
bom = {r for t in rows for r in t[1].split(",") if not r.startswith("RV")}; n = 0
with open(os.path.join(out, "PID_Board_Mini_CPL_JLCPCB.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
    for q in sorted(csv.DictReader(open(pos)), key=lambda q: key(q["Ref"])):
        if q["Ref"] not in bom: continue
        d = ROT.get(lcsc[q["Ref"]], 0); n += 1
        w.writerow([q["Ref"], f"{float(q['PosX']):.4f}mm", f"{float(q['PosY']):.4f}mm", "Top", f"{(float(q['Rot']) + d) % 360:g}"])
assert n == len(bom), (n, len(bom))
print("BOM lines", len(rows), "| SMD placements", n, "| hand-soldered trimpots", sum(t[4] for t in rows if t[1].startswith("RV")))
