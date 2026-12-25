#!/bin/sh
# routed board -> pours, vias, silkscreen -> project -> DRC. Usage: finish.sh <work dir> <routed.kicad_pcb>
set -e
D=$(cd "$(dirname "$0")" && pwd)
/usr/bin/python3 "$D/finish_pcb.py" "$2" "$1/final.kicad_pcb"
cp "$1/final.kicad_pcb" "$D/../PID_Board_Mini.kicad_pcb"
sh "$D/drc.sh" "$D/../PID_Board_Mini.kicad_pcb" "$1" 40
