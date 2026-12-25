"""Write PID_Board_Mini.kicad_pro: ERC/DRC settings and net classes for a JLCPCB 4-layer board (no extra-cost features).

pcbnew's SaveBoard() rewrites the project file with defaults, so the other scripts save elsewhere and copy the board in.
"""
import json, os
H = os.path.dirname(os.path.abspath(__file__)); R = os.path.join(H, "..", "..")
d = json.load(open(os.path.join(R, "revisions", "02_smt_digipot", "PID_Board_SMT.kicad_pro")))
e = json.load(open(os.path.join(R, "revisions", "04_tht_rev_b", "PID_Board.kicad_pro")))["erc"]
d["erc"] = {"erc_exclusions": [], **{k: e[k] for k in ("meta", "pin_map", "rule_severities")}}
d["erc"]["pin_map"][2][8] = d["erc"]["pin_map"][8][2] = 0    # IMU SDx strapped to GND, which the USB symbol marks as an output
d["meta"]["filename"] = "PID_Board_Mini.kicad_pro"
d["schematic"].pop("top_level_sheets", None)
d["sheets"] = []
d["board"]["design_settings"]["rules"].update(
    min_clearance=0.1, min_track_width=0.15, min_via_diameter=0.5, min_through_hole_diameter=0.3, min_copper_edge_clearance=0.3,
    min_hole_clearance=0.2, min_hole_to_hole=0.25, min_via_annular_width=0.1, min_resolved_spokes=1)
base = dict(d["net_settings"]["classes"][0], name="Default", clearance=0.1, track_width=0.15, via_diameter=0.5, via_drill=0.3)
d["net_settings"]["classes"] = [base, dict(base, name="Power", track_width=0.3, priority=0)]
d["net_settings"]["netclass_patterns"] = [{"netclass": "Power", "pattern": n} for n in ("+5V", "+3V3", "VBAT", "VBUS", "/Power/VIN", "/Power/SW_NODE")]
json.dump(d, open(os.path.join(H, "..", "PID_Board_Mini.kicad_pro"), "w"), indent=2)
