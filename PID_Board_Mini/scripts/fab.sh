#!/bin/sh
# All manufacturing outputs from the project. Usage: fab.sh <work dir>
set -e
D=$(cd "$(dirname "$0")/.." && pwd); W=$1; B="$D/PID_Board_Mini.kicad_pcb"; N=PID_Board_Mini
rm -rf "$W/fab"; mkdir -p "$W/fab" "$D/fab" "$D/cad"
kicad-cli pcb export gerbers --check-zones --subtract-soldermask --no-protel-ext -l F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts -o "$W/fab/" "$B" >/dev/null
kicad-cli pcb export drill --format excellon --excellon-separate-th --generate-map --map-format gerberx2 -o "$W/fab/" "$B" >/dev/null
rm -f "$D/fab/${N}_gerbers_JLCPCB.zip"; (cd "$W/fab" && zip -qX "$D/fab/${N}_gerbers_JLCPCB.zip" *)
kicad-cli pcb export pos --format csv --units mm --side front -o "$W/pos.csv" "$B" >/dev/null
kicad-cli sch export netlist --format kicadxml -o "$W/mini.xml" "$D/$N.kicad_sch" >/dev/null
python3 "$D/scripts/make_fab.py" "$W/mini.xml" "$W/pos.csv" "$D/fab"
kicad-cli pcb drc --refill-zones --severity-all --schematic-parity -o "$D/fab/drc_report.txt" "$B" | tail -4 &
kicad-cli sch export pdf -o "$D/${N}_schematic.pdf" "$D/$N.kicad_sch" >/dev/null &
kicad-cli pcb export step --subst-models --no-dnp -f -o "$D/cad/$N.step" "$B" >"$W/step.log" 2>&1 &
kicad-cli pcb render --side top -w 1600 --height 1600 --quality high -o "$D/pcb_top_render.png" "$B" >/dev/null &
kicad-cli pcb render --side bottom -w 1200 --height 1200 --quality high -o "$D/pcb_bottom_render.png" "$B" >/dev/null &
kicad-cli pcb render --perspective --rotate "-40,0,25" -w 1600 --height 1200 --zoom 0.72 --quality high -o "$D/pcb_3d_render.png" "$B" >/dev/null &
wait
