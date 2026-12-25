#!/bin/sh
# Regenerate the schematic, run ERC and compare the netlist with the intent. Usage: check_sch.sh <work dir>
set -e
D=$(cd "$(dirname "$0")" && pwd); W=${1:-/tmp}
python3 "$D/gen_schematic.py" "$D/.." "$W/exp.json"
kicad-cli sch erc --severity-all --format json -o "$W/erc.json" "$D/../PID_Board_Mini.kicad_sch" >/dev/null
python3 - "$W/erc.json" <<'P'
import json, sys, collections
d = json.load(open(sys.argv[1])); v = [(s["path"], x) for s in d["sheets"] for x in s["violations"]]
print("ERC", len(v), dict(collections.Counter(x["type"] for _, x in v)))
for p, x in v[:25]: print("  ", p, x["type"], "|", "; ".join(i["description"] + " @%.2f,%.2f" % (i["pos"]["x"]*100, i["pos"]["y"]*100) for i in x["items"])[:200])
P
kicad-cli sch export netlist --format kicadsexpr -o "$W/mini.net" "$D/../PID_Board_Mini.kicad_sch" >/dev/null
python3 "$D/check_netlist.py" "$W/mini.net" "$W/exp.json"
