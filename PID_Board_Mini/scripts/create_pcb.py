"""Build PID_Board_Mini.kicad_pcb (footprints + nets, unplaced) from the schematic netlist.

Usage: /usr/bin/python3 create_pcb.py <netlist.xml> <out.kicad_pcb> <geometry.json>
The geometry file (courtyards, pads, nets) feeds place.cpp.
"""
import glob, json, os, re, sys
import xml.etree.ElementTree as ET
import pcbnew

FPDIR = os.environ.get("KICAD10_FOOTPRINT_DIR", "/usr/share/kicad/footprints")
xml, out, geom = sys.argv[1:4]
r = ET.parse(xml).getroot()

# footprint fields must match the unit their path points at (schematic parity)
unit_fields = {}
for f in glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "*.kicad_sch")):
    t = open(f, encoding="utf-8").read()
    for m in re.finditer(r'\n\t\(symbol\n\t\t\(lib_id "[^"]+"\)(.*?)\n\t\)(?=\n)', t, re.S):
        blk = m.group(1)
        ref = re.search(r'\(reference "([^"]+)"\)', blk).group(1)
        unit = int(re.search(r'\(unit (\d+)\)', blk).group(1))
        if ref not in unit_fields or unit < unit_fields[ref][0]:
            unit_fields[ref] = (unit, dict(re.findall(r'\(property "(Function)" "([^"]*)"', blk)))

b = pcbnew.CreateEmptyBoard()
b.SetCopperLayerCount(4)
def esc(n):   # KiCad stores a slash inside a pin name escaped
    return n.replace("RDY/", "RDY{slash}")


nets, pin_net = {}, {}
for n in r.iter("net"):
    ni = pcbnew.NETINFO_ITEM(b, esc(n.get("name")))
    b.Add(ni)
    nets[n.get("name")] = ni
    for node in n.iter("node"):
        pin_net[node.get("ref"), node.get("pin")] = n.get("name")

G = {}
for c in r.iter("comp"):
    ref, val, fpid = c.get("ref"), c.findtext("value"), c.findtext("footprint")
    lib, name = fpid.split(":")
    fp = pcbnew.FootprintLoad(os.path.join(FPDIR, lib + ".pretty"), name)
    assert fp, fpid
    fp.SetReference(ref); fp.SetValue(val); fp.SetFPIDAsString(fpid)
    props = {p.get("name"): p.get("value") for p in c.iter("property")}
    fields = {"LCSC": props.get("LCSC"), **unit_fields.get(ref, (0, {}))[1]}
    for k, v in fields.items():
        if v:
            fp.SetField(k, v)
            fp.GetField(k).SetVisible(False)
    fp.SetPath(pcbnew.KIID_PATH(c.find("sheetpath").get("tstamps") + c.findtext("tstamps").split()[0]))
    fp.SetSheetname(props.get("Sheetname", "")); fp.SetSheetfile(props.get("Sheetfile", ""))
    fp.SetExcludedFromBOM(False)
    pads = []
    for pad in fp.Pads():
        n = pin_net.get((ref, pad.GetNumber()))
        if n:
            pad.SetNet(nets[n])
        p, s = pad.GetPosition(), pad.GetBoundingBox()
        pads.append([pad.GetNumber(), n or "", p.x / 1e6, p.y / 1e6, s.GetWidth() / 1e6, s.GetHeight() / 1e6])
    cy = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
    G[ref] = {"fp": name, "value": val, "box": [v / 1e6 for v in (cy.GetLeft(), cy.GetTop(), cy.GetRight(), cy.GetBottom())], "pads": pads}
    b.Add(fp)
pcbnew.SaveBoard(out, b)
json.dump(G, open(geom, "w"), indent=0)
print("footprints", len(G), "nets", len(nets))
sys.stdout.flush(); os._exit(0)   # pcbnew's teardown can crash after a successful save
