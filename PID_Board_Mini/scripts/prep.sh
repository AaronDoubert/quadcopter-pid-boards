#!/bin/sh
# schematic -> netlist -> placed, unrouted board. Usage: prep.sh <work dir>
set -e
D=$(cd "$(dirname "$0")" && pwd); W=$1
kicad-cli sch export netlist --format kicadxml -o "$W/mini.xml" "$D/../PID_Board_Mini.kicad_sch" >/dev/null
/usr/bin/python3 "$D/create_pcb.py" "$W/mini.xml" "$W/unplaced.kicad_pcb" "$W/geom.json"
[ -n "$2" ] && python3 "$D/place.py" "$W/geom.json" "$W" $2 $3 $4
/usr/bin/python3 "$D/assemble_pcb.py" "$W/unplaced.kicad_pcb" "$W/placed.kicad_pcb"
cp "$W/placed.kicad_pcb" "$D/../PID_Board_Mini.kicad_pcb"
