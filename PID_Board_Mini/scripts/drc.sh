#!/bin/sh
# DRC summary. Usage: drc.sh <board> [work dir] [max lines]
W=${2:-/tmp}
kicad-cli pcb drc --refill-zones --severity-all --schematic-parity --format json -o "$W/drc.json" "$1" >/dev/null 2>&1
python3 - "$W/drc.json" "${3:-25}" <<'P'
import json, sys, collections
d = json.load(open(sys.argv[1])); C = collections.Counter
print("violations", len(d["violations"]), dict(C(x["type"] + "/" + x["severity"][0] for x in d["violations"])))
print("unconnected", len(d["unconnected_items"]), "| parity", len(d["schematic_parity"]), dict(C(x["type"] for x in d["schematic_parity"])))
for x in (d["violations"] + d["schematic_parity"] + d["unconnected_items"])[:int(sys.argv[2])]:
    print("  ", x["type"], "|", " ; ".join(f"{i['description']} @({i['pos']['x'] - 100:.2f},{i['pos']['y'] - 100:.2f})" for i in x["items"])[:220])
P
